#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ESP32-S3 MicroPython 核心底层驱动极速上传与同步工具 (Cross-platform Mac / Windows / Linux)
================================================================================
功能：
1. 自动扫描连接 ESP32-S3 串口 (CH340 / CP2102 / ESP USB)
2. 建立 MicroPython Raw REPL 高速数据通道
3. 批量将 20 项底层驱动 (_utils.py, chassis.py, ui.py, calib.json 等) 上传至板载根目录 /
4. 智能增量更新：文件未变动时秒级跳过，支持 --force 强制全量覆盖写入
5. 上传完毕自动软重启并进行驱动 import 完整性自检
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
        os.path.join(SCRIPT_DIR, "drivers"),
        os.path.join(SCRIPT_DIR, "core_drivers"),
        os.path.join(SCRIPT_DIR, "05_核心驱动源码_Python"),
        os.path.join(SCRIPT_DIR, "..", "drivers"),
        os.path.join(SCRIPT_DIR, "..", "05_核心驱动源码_Python"),
        os.path.join(SCRIPT_DIR, "..", "core_drivers"),
        os.path.join(SCRIPT_DIR, "..", "..", "05_核心驱动源码_Python"),
        os.path.join(SCRIPT_DIR, "..", "..", "core_drivers"),
        "/Users/a3500/Desktop/MIX/yugege_esp32robot/core_drivers",
        "/Users/a3500/Desktop/MIX/宇哥哥ESP32智能小车_完整交付包20261124/05_核心驱动源码_Python",
    ]
    try:
        import glob
        for matched in sorted(glob.glob("/Users/a3500/Desktop/MIX/宇哥哥ESP32智能小车_完整交付包*/05_核心驱动源码_Python"), reverse=True):
            candidates.append(matched)
    except Exception:
        pass
    for c in candidates:
        if os.path.isdir(c):
            if os.path.exists(os.path.join(c, "yugege_robot.py")):
                return os.path.abspath(c)
    return None


def find_driver_files(drivers_dir):
    """扫描所有需要上传的 .py 与 .json 文件"""
    result = {}
    if not drivers_dir or not os.path.isdir(drivers_dir):
        return result

    for item in sorted(os.listdir(drivers_dir)):
        if item.startswith(".") or item == "__pycache__":
            continue
        p = os.path.join(drivers_dir, item)
        if os.path.isfile(p):
            if item.endswith(".py") or item.endswith(".json"):
                result[item] = p
    return result


# ----------------------------------------------------------------------
# 4. MicroPython Raw REPL 客户端
# ----------------------------------------------------------------------
class RawREPL:
    """MicroPython Raw REPL 协议封装"""

    def __init__(self, port, baudrate=115200, timeout=3.0):
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.ser = None

    def open(self):
        self.ser = serial.Serial(self.port, baudrate=self.baudrate, timeout=self.timeout)
        self.enter_raw_repl()

    def close(self):
        if self.ser and self.ser.is_open:
            try:
                self.exit_raw_repl()
            except Exception:
                pass
            self.ser.close()

    def read_until(self, ending, timeout=3.0):
        deadline = time.time() + timeout
        buf = bytearray()
        while time.time() < deadline:
            n = self.ser.in_waiting
            if n > 0:
                chunk = self.ser.read(n)
                buf.extend(chunk)
                if buf.endswith(ending):
                    return bytes(buf)
            else:
                time.sleep(0.01)
        return bytes(buf)

    def enter_raw_repl(self):
        # 1. 两次 Ctrl-C 中断任何可能正在运行的程序
        for _ in range(2):
            self.ser.write(b"\r\x03")
            time.sleep(0.1)
        self.ser.reset_input_buffer()

        # 2. 发送 Ctrl-A 进入 raw REPL
        for _ in range(5):
            self.ser.write(b"\r\x01")
            data = self.read_until(b"raw REPL; CTRL-B to exit\r\n>", timeout=1.5)
            if data.endswith(b"raw REPL; CTRL-B to exit\r\n>"):
                return
            self.ser.write(b"\r\x03")
            time.sleep(0.1)

        raise RuntimeError("无法进入 MicroPython Raw REPL 模式，请检查串口是否被其他软件占用（如 Mixly 或 Thonny）！")

    def exit_raw_repl(self, soft_reset=True):
        if soft_reset:
            self.ser.write(b"\x04")  # soft reset
            time.sleep(0.3)
        self.ser.write(b"\r\x02")   # Ctrl-B friendly REPL
        time.sleep(0.1)

    def exec(self, code, timeout=15.0):
        # 确保处于提示符状态
        data = self.read_until(b">", timeout=1.0)
        if not data.endswith(b">"):
            self.enter_raw_repl()

        cmd_bytes = code.encode("utf-8") if isinstance(code, str) else code
        # 分块写入，避免硬件 FIFO 溢出
        chunk_size = 256
        for i in range(0, len(cmd_bytes), chunk_size):
            self.ser.write(cmd_bytes[i:i + chunk_size])
            time.sleep(0.002)
        self.ser.write(b"\x04")  # Ctrl-D 执行

        # 校验响应起始 OK
        header = self.ser.read(2)
        if header != b"OK":
            rest = self.read_until(b"\x04", timeout=2.0)
            raise RuntimeError(f"Raw REPL 未正常响应 OK: header={header!r}, rest={rest!r}")

        # 读取 stdout 直至首个 \x04
        stdout = self.read_until(b"\x04", timeout=timeout)
        if stdout.endswith(b"\x04"):
            stdout = stdout[:-1]

        # 读取 stderr 直至第二个 \x04
        stderr = self.read_until(b"\x04", timeout=timeout)
        if stderr.endswith(b"\x04"):
            stderr = stderr[:-1]

        # 读取随后的 prompt '>'
        self.read_until(b">", timeout=1.0)

        if stderr:
            err_msg = stderr.decode("utf-8", errors="replace").strip()
            raise RuntimeError(f"MicroPython 执行异常:\n{err_msg}")

        return stdout.decode("utf-8", errors="replace")

    def get_file_size(self, remote_path):
        """获取板载文件大小（字节），不存在则返回 -1"""
        try:
            code = (
                "try:\n"
                "    import os\n"
                f"    print('SZ:', os.stat('{remote_path}')[6])\n"
                "except Exception:\n"
                "    print('SZ: -1')\n"
            )
            out = self.exec(code, timeout=5.0)
            for line in out.splitlines():
                if line.startswith("SZ:"):
                    return int(line.split("SZ:")[1].strip())
        except Exception:
            pass
        return -1

    def write_file(self, remote_path, data_bytes, progress_cb=None):
        """以 Base64 分块流式写入板载文件并校验"""
        self.exec("import ubinascii")
        self.exec(f"f = open('{remote_path}', 'wb')")

        total = len(data_bytes)
        chunk_size = 1024
        written = 0

        for i in range(0, total, chunk_size):
            chunk = data_bytes[i:i + chunk_size]
            b64_str = base64.b64encode(chunk).decode("ascii")
            self.exec(f"f.write(ubinascii.a2b_base64('{b64_str}'))")
            written += len(chunk)
            if progress_cb:
                progress_cb(written, total)

        self.exec("f.close()")

        # 校验写入大小
        remote_size = self.get_file_size(remote_path)
        if remote_size != total:
            raise RuntimeError(f"文件大小校验不一致: 本地 {total} 字节, 板载实际 {remote_size} 字节")

    def verify_drivers(self):
        """在开发板上运行 import 自检"""
        code = (
            "try:\n"
            "    import yugege_robot\n"
            "    print('VERIFY_OK')\n"
            "except Exception as e:\n"
            "    import sys\n"
            "    sys.print_exception(e)\n"
            "    print('VERIFY_FAIL')\n"
        )
        try:
            out = self.exec(code, timeout=8.0)
            return "VERIFY_OK" in out
        except Exception:
            return False


# ----------------------------------------------------------------------
# 5. 上传与同步主流程
# ----------------------------------------------------------------------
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
    print(f"[√] 同步模式: {'[强制全量覆盖]' if force else '[智能增量同步 (大小相同自动秒级跳过)]'}")
    print("------------------------------------------------------------------------------")

    repl = RawREPL(port)
    repl.open()

    uploaded = 0
    skipped = 0
    total = len(files)

    try:
        t_start = time.time()
        for idx, (filename, local_path) in enumerate(files.items(), start=1):
            with open(local_path, "rb") as f:
                data = f.read()
            local_sz = len(data)

            # 增量判断
            if not force:
                remote_sz = repl.get_file_size(filename)
                if remote_sz == local_sz:
                    print(f"[{idx:2d}/{total:2d}] [√ 已最新] {filename:<20s} ({local_sz:6d} 字节)")
                    skipped += 1
                    continue

            # 上传写入
            print(f"[{idx:2d}/{total:2d}] [↑ 上传中] {filename:<20s} ({local_sz:6d} 字节) ...", end="", flush=True)
            repl.write_file(filename, data)
            print(" [完成]")
            uploaded += 1

        elapsed = time.time() - t_start

        # 软重启并进行驱动自检
        print("------------------------------------------------------------------------------")
        print(f"[√] 传输完成: 新上传 {uploaded} 个, 已最新跳过 {skipped} 个, 耗时 {elapsed:.1f} 秒")
        print("[*] 正在执行驱动完整性连机自检 (import yugege_robot) ...")
        verify_ok = repl.verify_drivers()

        if verify_ok:
            print("[√] 驱动验证成功: 核心库导入正常，软硬件接口就绪！")
        else:
            print("[!] 提示: 驱动文件已全数写入，但导入时返回异常，请在 REPL 中排查。")

        repl.exit_raw_repl(soft_reset=True)

    finally:
        repl.close()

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
