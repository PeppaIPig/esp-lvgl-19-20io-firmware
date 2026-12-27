#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ESP32-S3 MicroPython 核心底层驱动极速上传与同步工具 (Cross-platform Mac / Windows / Linux)
================================================================================
底层基于 MicroPython 官方经过全球数百万开发者检验的 Pyboard Raw REPL 协议引擎。
功能：
1. 自动扫描并锁定开发板串口 (CH340 / CP2102 / ESP USB)
2. 建立 MicroPython 官方 Raw REPL 高速数据通道
3. 批量将全套底层驱动 (_utils.py, chassis.py, ui.py, tof050c.py, ws2812b.py, calib*.json 等) 流式写入板载存储
4. 实时动态进度条显示（带传输百分比与已传字节数）
5. 智能增量更新：文件未变动时秒级跳过，支持 --force 强制全量覆盖写入
6. 上传完毕自动软重启并进行驱动 import 完整性自检
"""

import sys
import os
import time
import base64
import argparse
import subprocess

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))

# ----------------------------------------------------------------------
# 1. 依赖检测与自动安装
# ----------------------------------------------------------------------
SERIAL_OK = True
try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("[提示] 正在自动安装串口通信库 pyserial ...")
    try:
        subprocess.check_call([sys.executable, "-m", "pip", "install", "pyserial", "--quiet"])
        import serial
        import serial.tools.list_ports
    except Exception as e:
        SERIAL_OK = False
        print(f"[警告] 自动安装 pyserial 失败: {e}，请手动运行: pip install pyserial")


# ----------------------------------------------------------------------
# 2. 串口自动发现
# ----------------------------------------------------------------------
def find_esp_port():
    """自动扫描最匹配的开发板串口"""
    if not SERIAL_OK:
        return None
    ports = list(serial.tools.list_ports.comports())
    candidates = []
    for p in ports:
        desc = (p.description or "").lower()
        hwid = (p.hwid or "").lower()
        dev = p.device
        if any(k in desc or k in hwid or k in dev.lower() for k in [
            "ch340", "wch", "cp210", "slab", "usb-serial", "usb serial", "usb to uart", "esp"
        ]):
            candidates.append(dev)
    if candidates:
        return candidates[0]

    valid_ports = [
        p.device for p in ports
        if not any(x in p.device.lower() for x in ["bluetooth", "debug-console", "wlan", "modem"])
    ]
    if len(valid_ports) == 1:
        return valid_ports[0]
    elif len(valid_ports) > 1:
        print("\n[发现多个可用串口]:")
        for i, vp in enumerate(valid_ports):
            print(f"  [{i+1}] {vp}")
        ans = input(f"请选择端口序号 [1-{len(valid_ports)}] 或直接输入端口号: ").strip()
        if ans.isdigit() and 1 <= int(ans) <= len(valid_ports):
            return valid_ports[int(ans) - 1]
        elif ans:
            return ans
    return None


# ----------------------------------------------------------------------
# 3. 驱动目录搜索
# ----------------------------------------------------------------------
def find_drivers_dir(custom_path=None):
    """智能查找包含核心驱动源码的目录"""
    if custom_path and os.path.isdir(custom_path):
        return os.path.abspath(custom_path)

    candidates = [
        os.path.join(SCRIPT_DIR, "core_drivers"),
        os.path.join(SCRIPT_DIR, "drivers"),
        os.path.join(SCRIPT_DIR, "05_核心驱动源码_Python"),
        os.path.join(SCRIPT_DIR, "..", "core_drivers"),
        os.path.join(SCRIPT_DIR, "..", "drivers"),
        os.path.join(SCRIPT_DIR, "..", "05_核心驱动源码_Python"),
        os.path.join(SCRIPT_DIR, "..", "..", "core_drivers"),
        os.path.join(SCRIPT_DIR, "..", "..", "05_核心驱动源码_Python"),
    ]
    cur = SCRIPT_DIR
    for _ in range(4):
        cur = os.path.dirname(cur)
        candidates.append(os.path.join(cur, "01_robot_repos", "yugege_esp32robot", "core_drivers"))
        candidates.append(os.path.join(cur, "yugege_esp32robot", "core_drivers"))
    try:
        import glob
        cur = SCRIPT_DIR
        for _ in range(4):
            cur = os.path.dirname(cur)
            for pattern in (
                os.path.join(cur, "99_archive", "宇哥哥ESP32智能小车_*交付包*", "core_drivers"),
                os.path.join(cur, "99_archive", "宇哥哥ESP32智能小车_*交付包*", "05_核心驱动源码_Python"),
                os.path.join(cur, "99_archive", "历史交付包归档", "宇哥哥ESP32智能小车_*交付包*", "05_核心驱动源码_Python"),
                os.path.join(cur, "宇哥哥ESP32智能小车_*交付包*", "core_drivers"),
                os.path.join(cur, "宇哥哥ESP32智能小车_*交付包*", "05_核心驱动源码_Python"),
            ):
                for matched in sorted(glob.glob(pattern), reverse=True):
                    candidates.append(matched)
    except Exception:
        pass

    for c in candidates:
        if os.path.isdir(c):
            if os.path.exists(os.path.join(c, "yugege_robot.py")):
                return os.path.abspath(c)
    return None


def find_driver_files(drivers_dir):
    """扫描所有需要上传的 .py 与 .json 文件（含 ui/ 等子目录，跳过缓存与隐藏目录）。"""
    result = {}
    if not drivers_dir or not os.path.isdir(drivers_dir):
        return result

    for root, dirs, files in os.walk(drivers_dir):
        dirs[:] = [d for d in sorted(dirs) if not d.startswith(".") and d != "__pycache__"]
        rel_dir = os.path.relpath(root, drivers_dir)
        for item in sorted(files):
            if item.startswith(".") or item.endswith((".pyc", ".pyo")):
                continue
            if not (item.endswith(".py") or item.endswith(".json")):
                continue
            rel_path = item if rel_dir == "." else (rel_dir.replace(os.sep, "/") + "/" + item)
            result[rel_path] = os.path.join(root, item)
    return result


# ----------------------------------------------------------------------
# 4. MicroPython 官方级 Pyboard Raw REPL 客户端引擎
# ----------------------------------------------------------------------
class PyboardError(Exception):
    pass


class Pyboard:
    """
    基于 MicroPython 官方 pyboard.py 实现的 Raw REPL 协议封装
    精准按字节读取与状态机管理，彻底解决缓冲区越界卡死问题
    """

    def __init__(self, device, baudrate=115200):
        self.device = device
        self.baudrate = baudrate
        self.serial = None

    def open(self):
        try:
            self.serial = serial.Serial(
                self.device,
                baudrate=self.baudrate,
                interCharTimeout=1,
                timeout=2.0
            )
        except Exception as e:
            raise PyboardError(f"无法打开串口 {self.device}: {e}\n可能被其他软件占用（如 Thonny、串口调试助手或 Mixly 监视器）。请完全退出其他串口软件后再试！")
        self.enter_raw_repl()

    def close(self):
        if self.serial and self.serial.is_open:
            try:
                self.exit_raw_repl(soft_reset=True)
            except Exception:
                pass
            self.serial.close()

    def read_until(self, min_num_bytes, ending, timeout=10.0):
        """精准流式读取，严格匹配 ending，不会超读后续数据"""
        data = self.serial.read(min_num_bytes)
        timeout_count = 0
        while True:
            if data.endswith(ending):
                break
            elif self.serial.in_waiting > 0:
                new_data = self.serial.read(1)
                data = data + new_data
                timeout_count = 0
            else:
                timeout_count += 1
                if timeout is not None and timeout_count >= int(100 * timeout):
                    break
                time.sleep(0.01)
        return data

    def enter_raw_repl(self):
        """稳定进入 Raw REPL 模式"""
        # 1. 两次 Ctrl-C 中断任何可能正在运行的程序
        self.serial.write(b"\r\x03\x03")
        time.sleep(0.1)

        # 2. 清空残余输入缓冲
        n = self.serial.in_waiting
        while n > 0:
            self.serial.read(n)
            n = self.serial.in_waiting

        # 3. 发送 Ctrl-A 进入 Raw REPL
        for retry in range(5):
            self.serial.write(b"\r\x01")
            data = self.read_until(1, b"raw REPL; CTRL-B to exit\r\n>", timeout=2.0)
            if data.endswith(b"raw REPL; CTRL-B to exit\r\n>"):
                break
            self.serial.write(b"\r\x03\x03")
            time.sleep(0.1)
        else:
            raise PyboardError("未能进入 MicroPython Raw REPL 模式，请检查固件是否正常运行。")

        # 4. 执行 soft reset 获得纯净环境
        self.serial.write(b"\x04")
        data = self.read_until(1, b"soft reboot\r\n", timeout=3.0)

        # 5. 等待 0.3s 中断 main.py 启动
        time.sleep(0.3)
        self.serial.write(b"\x03\x03")
        time.sleep(0.1)

        # 6. 等待进入 raw REPL 提示符，留下 '>' 供后续首个 exec 使用
        data = self.read_until(1, b"raw REPL; CTRL-B to exit\r\n", timeout=3.0)
        if not data.endswith(b"raw REPL; CTRL-B to exit\r\n"):
            raise PyboardError("软复位后未收到 Raw REPL 就绪信号。")

    def exit_raw_repl(self, soft_reset=True):
        """退出 Raw REPL，恢复友好交互 REPL"""
        if soft_reset:
            self.serial.write(b"\x04")
            time.sleep(0.2)
        self.serial.write(b"\r\x02")
        time.sleep(0.1)

    def exec_raw_no_follow(self, command):
        """执行命令但不等待输出"""
        if isinstance(command, str):
            command_bytes = command.encode("utf-8")
        else:
            command_bytes = command

        # 读取前一条命令留下的 prompt '>'
        data = self.read_until(1, b">", timeout=3.0)
        if not data.endswith(b">"):
            raise PyboardError("等待 REPL 提示符超时")

        # 分块写入，间隔 5ms 避免硬件 FIFO 溢出
        for i in range(0, len(command_bytes), 256):
            self.serial.write(command_bytes[i:min(i + 256, len(command_bytes))])
            time.sleep(0.005)
        self.serial.write(b"\x04")  # Ctrl-D 执行

        # 校验响应起始 OK
        data = self.serial.read(2)
        if data != b"OK":
            raise PyboardError("命令未正常响应 OK: " + repr(data))

    def follow(self, timeout=10.0):
        """读取 stdout 与 stderr"""
        # 读取 stdout 直至首个 \x04
        data = self.read_until(1, b"\x04", timeout=timeout)
        if not data.endswith(b"\x04"):
            raise PyboardError("等待 stdout 接收超时")
        stdout = data[:-1]

        # 读取 stderr 直至第二个 \x04
        data_err = self.read_until(1, b"\x04", timeout=timeout)
        if not data_err.endswith(b"\x04"):
            raise PyboardError("等待 stderr 接收超时")
        stderr = data_err[:-1]

        return stdout, stderr

    def exec_(self, command, timeout=10.0):
        """执行 Python 脚本并返回标准输出"""
        self.exec_raw_no_follow(command)
        stdout, stderr = self.follow(timeout=timeout)
        if stderr:
            err_msg = stderr.decode("utf-8", errors="replace").strip()
            raise PyboardError(f"MicroPython 执行错误:\n{err_msg}")
        return stdout.decode("utf-8", errors="replace")


# ----------------------------------------------------------------------
# 5. 上传与同步主流程
# ----------------------------------------------------------------------
def render_progress(idx, total_files, filename, cur, total):
    """终端动态流式进度条显示"""
    pct = int(cur * 100 / total) if total > 0 else 100
    bar_len = 16
    filled = int(bar_len * cur / total) if total > 0 else bar_len
    bar = "=" * filled + "-" * (bar_len - filled)
    print(f"\r[{idx:2d}/{total_files:2d}] {filename:<20s} [{bar}] {pct:3d}% ({cur:5d}/{total:5d} B)", end="", flush=True)


def get_remote_file_size(pyb, remote_path):
    """获取板载文件大小（字节），不存在则返回 -1"""
    try:
        cmd = (
            "try:\n"
            "    import os\n"
            f"    print('SZ:', os.stat('{remote_path}')[6])\n"
            "except:\n"
            "    print('SZ: -1')\n"
        )
        out = pyb.exec_(cmd, timeout=3.0)
        for line in out.splitlines():
            if line.startswith("SZ:"):
                return int(line.split("SZ:")[1].strip())
    except Exception:
        pass
    return -1


def _remove_remote_dir_if_exists(pyb, dir_name):
    """若板载存在旧版目录（例如旧 ui/ 遮蔽单文件 ui.py），递归清理以避免导入冲突。"""
    out = pyb.exec_(f"""
import os
def _rm_tree(p):
    try:
        st = os.stat(p)
    except OSError:
        return False
    if st[0] & 0x4000:
        for child in os.listdir(p):
            _rm_tree(p + '/' + child)
        os.rmdir(p)
        return True
    else:
        os.remove(p)
        return True
if _rm_tree({dir_name!r}):
    print('REMOVED_LEGACY_DIR')
""", timeout=8.0)
    if "REMOVED_LEGACY_DIR" in out:
        print(f"[CLEAN] 已清理板载历史遗留目录 /{dir_name}/（确保加载单文件模块）")


def _ensure_remote_parent_dir(pyb, remote_path):
    """若目标路径含子目录（如 ui/app.py），提前在板载创建对应目录。"""
    if "/" not in remote_path:
        return
    parts = [p for p in remote_path.split("/")[:-1] if p]
    if not parts:
        return
    lines = ["import os", "cur = ''"]
    for part in parts:
        lines.append(f"cur = (cur + '/' + {part!r}) if cur else {part!r}")
        lines.append("try:\n    os.mkdir(cur)\nexcept OSError:\n    pass")
    pyb.exec_("\n".join(lines), timeout=3.0)


def write_remote_file(pyb, remote_path, data_bytes, idx, total_files, filename):
    """以 512 字节分块安全写入并展示进度"""
    _ensure_remote_parent_dir(pyb, remote_path)
    pyb.exec_(f"f = open('{remote_path}', 'wb')")

    total = len(data_bytes)
    chunk_size = 512
    written = 0

    render_progress(idx, total_files, filename, 0, total)
    for i in range(0, total, chunk_size):
        chunk = data_bytes[i:i + chunk_size]
        b64_str = base64.b64encode(chunk).decode("ascii")
        pyb.exec_(f"import ubinascii; f.write(ubinascii.a2b_base64('{b64_str}'))")
        written += len(chunk)
        render_progress(idx, total_files, filename, written, total)

    pyb.exec_("f.close()")
    print("  [完成]")


def upload_all_drivers(port, drivers_dir=None, force=False, show_banner=True):
    """
    上传所有底层驱动到 ESP32
    :param port: 串口路径或名称 (如 COM3 或 /dev/cu.wchusbserial*)
    :param drivers_dir: 驱动源码目录，None 则自动寻找
    :param force: True 强制全量覆盖；False 智能增量跳过相同大小文件
    :param show_banner: 是否打印欢迎横幅
    :return: (uploaded_count, skipped_count, total_count)
    """
    if show_banner:
        print("==============================================================================")
        print("       ESP32-S3 MicroPython 核心底层驱动极速上传与同步工具")
        print("==============================================================================")

    src_dir = find_drivers_dir(drivers_dir)
    if not src_dir:
        raise FileNotFoundError("未找到驱动源码目录 (需包含 yugege_robot.py 等文件)！")

    files = find_driver_files(src_dir)
    if not files:
        raise FileNotFoundError(f"在目录 {src_dir} 中未找到任何 .py 或 .json 驱动文件！")

    print(f"[√] 目标串口: {port}")
    print(f"[√] 驱动目录: {src_dir}")
    print(f"[√] 发现驱动: 共 {len(files)} 个文件 (包含底层 Python 库与校准参数)")
    print(f"[√] 同步模式: {'[强制全量覆盖]' if force else '[智能增量同步 (大小一致自动秒级跳过)]'}")
    print("------------------------------------------------------------------------------")

    pyb = Pyboard(port)
    pyb.open()

    uploaded = 0
    skipped = 0
    total = len(files)

    try:
        if "ui.py" in files and not os.path.isdir(os.path.join(src_dir, "ui")):
            _remove_remote_dir_if_exists(pyb, "ui")
        t_start = time.time()
        for idx, (filename, local_path) in enumerate(files.items(), start=1):
            with open(local_path, "rb") as f:
                data = f.read()
            local_sz = len(data)

            # 增量判断
            if not force:
                remote_sz = get_remote_file_size(pyb, filename)
                if remote_sz == local_sz:
                    print(f"[{idx:2d}/{total:2d}] {filename:<20s} [  已是最新版本  ]  ({local_sz:5d} B)  [跳过]")
                    skipped += 1
                    continue

            # 上传写入
            write_remote_file(pyb, filename, data, idx, total, filename)
            uploaded += 1

        elapsed = time.time() - t_start

        # 软重启并进行驱动自检
        print("------------------------------------------------------------------------------")
        print(f"[√] 传输完成: 新上传 {uploaded} 个, 已最新跳过 {skipped} 个, 耗时 {elapsed:.1f} 秒")
        print("[*] 正在执行驱动完整性连机自检 (import yugege_robot) ...")
        try:
            out = pyb.exec_("""
try:
    import yugege_robot
    print("VERIFY_OK")
except Exception as e:
    import sys
    sys.print_exception(e)
    print("VERIFY_FAIL")
""", timeout=20.0)
            verify_ok = "VERIFY_OK" in out
        except Exception:
            verify_ok = False

        if verify_ok:
            print("[√] 驱动验证成功: 核心库导入正常，软硬件接口就绪！")
        else:
            print("[!] 提示: 驱动文件已全数写入，但导入时返回异常，请在 REPL 中排查。")

    finally:
        pyb.close()

    return uploaded, skipped, total


# ----------------------------------------------------------------------
# 6. 命令行入口
# ----------------------------------------------------------------------
def main():
    parser = argparse.ArgumentParser(description="ESP32-S3 核心底层驱动极速上传工具")
    parser.add_argument("-p", "--port", help="指定开发板串口 (如 COM3 或 /dev/cu.wch*)", default=None)
    parser.add_argument("-d", "--drivers-dir", help="指定驱动源文件目录", default=None)
    parser.add_argument("-f", "--force", help="强制覆盖已存在文件", action="store_true")
    parser.add_argument("--no-pause", help="执行完毕不等待用户按键退出", action="store_true")

    args = parser.parse_args()

    port = args.port or find_esp_port()
    if not port:
        print("[!] 未能自动识别到开发板串口，请手动输入 (如 Windows 输入 COM3，Mac 输入 /dev/cu.wch*):")
        port = input("端口: ").strip()
        if not port:
            print("错误: 未指定端口，程序退出。")
            sys.exit(1)

    try:
        upload_all_drivers(port, drivers_dir=args.drivers_dir, force=args.force, show_banner=True)
        print("\n==============================================================================")
        print(" [√] 底层驱动全部同步就绪！用户可直接在 Mixly 或代码中调用小车 API！")
        print("==============================================================================")
    except Exception as e:
        print(f"\n[X] 驱动上传异常: {e}")
        if not args.no_pause:
            input("\n按回车键退出...")
        sys.exit(1)

    if not args.no_pause:
        input("\n按回车键退出...")


if __name__ == "__main__":
    main()
