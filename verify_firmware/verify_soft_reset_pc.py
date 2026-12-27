#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ESP32-S3 固件 PC 端串口全自动验收脚本（含 Ctrl+D 软复位与 BLE+PCNT 组合压测）
================================================================================
特点：
  1. 不往板载 VFS 写入或覆盖 boot.py / main.py，全部通过 raw REPL 内存执行
  2. 严格区分 raw REPL 执行符 \x04 与 friendly REPL 软复位符 \x04
  3. 软复位后主动发送 \x03 打断板载可能存在的 boot.py / main.py，再重新进入 raw REPL
  4. 至少 3 轮连续 Ctrl+D 软复位压测；若固件支持蓝牙，自动包含「BLE active(True) + 4路 Encoder
     同时开启 -> 不 deinit 直接 Ctrl+D 软复位 -> 全部重建」组合测试
  5. 可选硬复位冷启动抓开机横幅、--allow-no-ble、--expected-psram、--json-out

用法示例：
  python3 verify_firmware/verify_soft_reset_pc.py
  python3 verify_firmware/verify_soft_reset_pc.py --port /dev/cu.usbserial-xxx --expected-psram N8R8 --allow-no-ble
"""

import argparse
from datetime import datetime
import json
import os
import sys
import time

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("[错误] 缺少 pyserial，请先运行: pip install pyserial", file=sys.stderr)
    sys.exit(2)

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
DEFAULT_DEVICE_SCRIPT = os.path.join(SCRIPT_DIR, "verify_firmware.py")
DEFAULT_LOG_DIR = os.path.join(SCRIPT_DIR, "logs")


class _TeeLogger(object):
    """同时输出到终端与内存缓冲，结束时按板子 MAC 自动落盘保存完整日志。"""

    def __init__(self):
        self.lines = []

    def log(self, msg=""):
        text = str(msg)
        print(text)
        self.lines.append(text)

    def dump_text(self):
        return "\n".join(self.lines) + "\n"


def _mac_slug(mac_str):
    if not mac_str:
        return "UNKNOWN_MAC"
    cleaned = "".join(ch for ch in str(mac_str).upper() if ch in "0123456789ABCDEF")
    return cleaned if len(cleaned) == 12 else "UNKNOWN_MAC"


def save_bound_logs(log_dir, logger, report, json_out=None):
    os.makedirs(log_dir, exist_ok=True)
    mac_str = report.get("mac") or "UNKNOWN"
    slug = _mac_slug(mac_str)
    ts = report.get("timestamp_file") or datetime.now().strftime("%Y%m%d_%H%M%S")
    status = "PASS" if report.get("ok") else "FAIL"
    base = "%s_%s_%s" % (slug, ts, status)
    log_path = os.path.join(log_dir, base + ".log")
    json_path = os.path.join(log_dir, base + ".json")

    report["log_file"] = log_path
    report["json_file"] = json_path

    header = (
        "MAC: %s\n"
        "Timestamp: %s\n"
        "Port: %s\n"
        "Result: %s\n"
        "================================================================\n"
    ) % (mac_str, report.get("timestamp", ""), report.get("port", ""), status)
    with open(log_path, "w", encoding="utf-8") as lf:
        lf.write(header + logger.dump_text())

    with open(json_path, "w", encoding="utf-8") as jf:
        json.dump(report, jf, ensure_ascii=False, indent=2)

    if json_out and os.path.abspath(json_out) != os.path.abspath(json_path):
        parent = os.path.dirname(os.path.abspath(json_out))
        if parent:
            os.makedirs(parent, exist_ok=True)
        with open(json_out, "w", encoding="utf-8") as jf:
            json.dump(report, jf, ensure_ascii=False, indent=2)

    return log_path, json_path


def query_board_mac(ser):
    try:
        out, err = exec_raw(
            ser,
            "import machine; print('BOARD_MAC:' + ':'.join('%02X' % b for b in machine.unique_id()))",
            timeout=6.0,
        )
        if not err:
            for line in out.splitlines():
                if line.startswith("BOARD_MAC:"):
                    return line.split(":", 1)[1].strip()
    except Exception:
        pass
    return None


def find_uart_port():
    ports = list(serial.tools.list_ports.comports())
    preferred = []
    fallback = []
    for p in ports:
        dev = p.device or ""
        desc = (p.description or "").lower()
        hwid = (p.hwid or "").lower()
        if any(x in dev.lower() for x in ("bluetooth", "debug-console", "wlan", "modem")):
            continue
        if any(k in desc or k in hwid or k in dev.lower() for k in (
            "ch340", "ch341", "wch", "cp210", "slab", "ftdi", "usb-serial", "usb serial", "usb to uart"
        )):
            preferred.append(p)
        else:
            fallback.append(p)
    if preferred:
        return preferred[0]
    if len(fallback) == 1:
        return fallback[0]
    return None


def describe_port(port_info):
    if port_info is None:
        return "unknown"
    vid = getattr(port_info, "vid", None)
    pid = getattr(port_info, "pid", None)
    vp = ("%04X:%04X" % (vid, pid)) if (vid is not None and pid is not None) else "N/A"
    return "%s | desc=%s | vid:pid=%s" % (port_info.device, port_info.description, vp)


def _read_until(ser, markers, timeout):
    buf = bytearray()
    deadline = time.time() + timeout
    while time.time() < deadline:
        n = ser.in_waiting
        chunk = ser.read(n if n else 1)
        if chunk:
            buf.extend(chunk)
            for m in markers:
                if m in buf:
                    return bytes(buf), m
        else:
            time.sleep(0.01)
    return bytes(buf), None


def interrupt_to_friendly(ser, timeout=6.0):
    """反复发送 Ctrl+C (\\x03) 打断可能正在运行的 boot.py / main.py，直到出现 >>> 提示符。"""
    deadline = time.time() + timeout
    buf = bytearray()
    while time.time() < deadline:
        ser.write(b"\x03\x03")
        ser.flush()
        chunk, matched = _read_until(ser, (b">>> ", b"\r\n>>>"), 0.45)
        buf.extend(chunk)
        if matched is not None:
            return bytes(buf)
        # 若卡在 raw REPL，尝试 Ctrl+B 退回 friendly REPL
        ser.write(b"\x02")
        ser.flush()
        chunk2, matched2 = _read_until(ser, (b">>> ", b"\r\n>>>"), 0.25)
        buf.extend(chunk2)
        if matched2 is not None:
            return bytes(buf)
    raise TimeoutError("未能在 %.1fs 内回到 friendly REPL (>>> )，最后输出: %r" % (timeout, bytes(buf[-240:])))


def enter_raw_repl(ser, timeout=5.0):
    """先确保在 friendly REPL，再发 Ctrl+A (\\x01) 进入 raw REPL。"""
    interrupt_to_friendly(ser, timeout=timeout)
    ser.reset_input_buffer()
    ser.write(b"\x01")
    ser.flush()
    data, matched = _read_until(ser, (b"raw REPL; CTRL-B to exit\r\n>", b"raw REPL; CTRL-B to exit"), 3.0)
    if matched is None:
        raise TimeoutError("进入 raw REPL 失败，输出: %r" % (data[-240:],))
    # 排空紧随其后的 '>'
    if not data.endswith(b">"):
        _read_until(ser, (b">",), 0.5)


def exit_raw_repl(ser, timeout=4.0):
    """发 Ctrl+B (\\x02) 明确退出 raw REPL 回到 friendly REPL（此后 \\x04 才是真正的软复位！）。"""
    ser.write(b"\x02")
    ser.flush()
    data, matched = _read_until(ser, (b">>> ", b"\r\n>>>"), timeout)
    if matched is None:
        # 兜底再用 Ctrl+C 打断
        return interrupt_to_friendly(ser, timeout=timeout)
    return data


def exec_raw(ser, code, timeout=45.0):
    """在 raw REPL 中执行代码（此处的 \\x04 是 raw REPL 执行触发符，不是软复位）。"""
    payload = code.encode("utf-8")
    # 分块写入防止 CH340/CP2102 或 ESP32 UART0 RX 缓冲区溢出
    chunk_size = 256
    for i in range(0, len(payload), chunk_size):
        ser.write(payload[i:i + chunk_size])
        ser.flush()
        time.sleep(0.01)
    ser.write(b"\x04")
    ser.flush()

    ok_buf, matched = _read_until(ser, (b"OK",), 8.0)
    if matched is None:
        raise RuntimeError("raw REPL 未返回 OK，收到: %r" % (ok_buf[-240:],))

    # 保留 b"OK" 之后已读进同一批缓冲区的字节，避免丢弃短输出或结束符 \x04
    ok_idx = ok_buf.index(b"OK") + 2
    pending = bytes(ok_buf[ok_idx:])

    # 读取 stdout 直到第一个 \x04，再读 stderr 直到第二个 \x04，最后读 '>'
    out = bytearray()
    err = bytearray()
    stage = 0  # 0=stdout, 1=stderr, 2=prompt
    deadline = time.time() + timeout
    while stage < 3:
        if pending:
            chunk = pending
            pending = b""
        else:
            if time.time() >= deadline:
                break
            n = ser.in_waiting
            chunk = ser.read(n if n else 1)
            if not chunk:
                time.sleep(0.01)
                continue
        for b in chunk:
            if stage == 0:
                if b == 0x04:
                    stage = 1
                else:
                    out.append(b)
            elif stage == 1:
                if b == 0x04:
                    stage = 2
                else:
                    err.append(b)
            else:
                if b == ord(">"):
                    stage = 3
                    break
    if stage < 3:
        raise TimeoutError("raw REPL 执行超时 (stage=%d)，stdout 尾部: %r | stderr: %r" % (
            stage, bytes(out[-300:]), bytes(err[-300:])
        ))
    return bytes(out).decode("utf-8", errors="replace"), bytes(err).decode("utf-8", errors="replace")


def soft_reset_from_friendly(ser, timeout=10.0):
    """
    严格从 friendly REPL 发送 Ctrl+D (\\x04) 执行真正的软复位，
    检测 'MPY: soft reboot'，并立即反复发送 \\x03 打断板载 boot.py / main.py。
    """
    exit_raw_repl(ser)
    ser.reset_input_buffer()
    ser.write(b"\x04")
    ser.flush()

    # 阶段 1: 确认确实触发了 MicroPython 软复位（而非 raw REPL 执行）
    reboot_buf, matched = _read_until(ser, (b"MPY: soft reboot",), 4.0)
    saw_reboot = (matched is not None)

    # 阶段 2: 立即打断 boot.py / main.py，防止长时间阻塞或占用 PCNT/UART
    deadline = time.time() + timeout
    tail_buf = bytearray(reboot_buf)
    got_prompt = False
    while time.time() < deadline:
        ser.write(b"\x03\x03")
        ser.flush()
        chunk, m = _read_until(ser, (b">>> ", b"\r\n>>>"), 0.35)
        tail_buf.extend(chunk)
        if m is not None:
            got_prompt = True
            break

    text = bytes(tail_buf).decode("utf-8", errors="replace")
    if not got_prompt:
        raise TimeoutError("软复位后未能打断回 >>> 提示符，输出: %r" % (text[-300:],))

    # 重新进入 raw REPL 供后续测试使用
    ser.reset_input_buffer()
    ser.write(b"\x01")
    ser.flush()
    _, raw_m = _read_until(ser, (b"raw REPL; CTRL-B to exit\r\n>", b"raw REPL; CTRL-B to exit"), 3.0)
    if raw_m is None:
        raise TimeoutError("软复位后重新进入 raw REPL 失败")
    return saw_reboot, text


def hard_reset_capture_banner(ser, timeout=8.0):
    """触发硬件复位并抓取冷启动横幅（包含被 main.py 阻塞时主动 Ctrl+C 抢出的 MicroPython 横幅）。"""
    # 保持 DTR=False (IO0=HIGH)，避免误入 DOWNLOAD 模式；用 RTS 脉冲拉低 EN 触发硬件复位
    ser.dtr = False
    ser.rts = False
    time.sleep(0.05)
    ser.reset_input_buffer()
    ser.rts = True
    ser.dtr = False
    time.sleep(0.12)
    ser.rts = False
    ser.dtr = False

    # 先等 1.0s 收集 ROM/bootloader 日志；若板卡 CH340 未接 RTS 自动复位，则改用软件触发 machine.reset() 兜底
    buf = bytearray()
    t0 = time.time()
    while time.time() - t0 < 1.0:
        n = ser.in_waiting
        chunk = ser.read(n if n else 1)
        if chunk:
            buf.extend(chunk)
        else:
            time.sleep(0.02)

    if b"rst:" not in buf and b"ESP-ROM" not in buf:
        try:
            interrupt_to_friendly(ser, timeout=3.0)
            ser.reset_input_buffer()
            ser.write(b"import machine; machine.reset()\r\n")
            ser.flush()
            t1 = time.time()
            while time.time() - t1 < 1.2:
                n = ser.in_waiting
                chunk = ser.read(n if n else 1)
                if chunk:
                    buf.extend(chunk)
                else:
                    time.sleep(0.02)
        except Exception:
            pass

    # 若板载存在长时间运行的 main.py，主动发 Ctrl+C 抢回 REPL 并抓出 MicroPython/YugegeRobot 横幅
    deadline = time.time() + max(2.5, timeout - 2.0)
    got_prompt = (b">>> " in buf and b"MicroPython" in buf)
    while not got_prompt and time.time() < deadline:
        ser.write(b"\x03\x03")
        ser.flush()
        chunk, m = _read_until(ser, (b">>> ", b"\r\n>>>"), 0.4)
        buf.extend(chunk)
        if m is not None and (b"MicroPython" in buf or b"YugegeRobot" in buf or time.time() - t0 > 3.0):
            got_prompt = True
    return bytes(buf).decode("utf-8", errors="replace")


_SETUP_4ENC_CODE = """
from machine import Encoder
_e0 = Encoder(0, 12, 13, phases=4, filter_ns=1000)
_e1 = Encoder(1, 46, 9, phases=4, filter_ns=1000)
_e2 = Encoder(2, 17, 18, phases=4, filter_ns=1000)
_e3 = Encoder(3, 6, 7, phases=4, filter_ns=1000)
_e0.value(11); _e1.value(22); _e2.value(33); _e3.value(44)
assert (_e0.id(), _e1.id(), _e2.id(), _e3.id()) == (0, 1, 2, 3)
assert (_e0.value(), _e1.value(), _e2.value(), _e3.value()) == (11, 22, 33, 44)
print("PCNT_ARMED_OK")
"""

_SETUP_4ENC_AND_BLE_CODE = """
import bluetooth
from machine import Encoder
_e0 = Encoder(0, 12, 13, phases=4, filter_ns=1000)
_e1 = Encoder(1, 46, 9, phases=4, filter_ns=1000)
_e2 = Encoder(2, 17, 18, phases=4, filter_ns=1000)
_e3 = Encoder(3, 6, 7, phases=4, filter_ns=1000)
assert (_e0.id(), _e1.id(), _e2.id(), _e3.id()) == (0, 1, 2, 3)
_ble = bluetooth.BLE()
_ble.active(True)
assert _ble.active()
_mac = _ble.config('mac')
assert isinstance(_mac, tuple) and len(_mac[1]) == 6
print("PCNT_BLE_ARMED_OK")
"""

_CLEANUP_4ENC_CODE = """
for _n in ('_e0', '_e1', '_e2', '_e3'):
    _o = globals().get(_n)
    if _o is not None:
        try:
            _o.deinit()
        except Exception:
            pass
_b = globals().get('_ble')
if _b is not None:
    try:
        _b.active(False)
    except Exception:
        pass
print("CLEAN_OK")
"""


def run_soft_reset_stress(ser, rounds, ble_supported, logger):
    logger.log("\n" + "=" * 64)
    logger.log("[PC 专项] 连续 %d 轮 friendly REPL Ctrl+D 软复位压测" % rounds)
    if ble_supported:
        logger.log("  -> 已检测到支持 BLE，将在第 2 轮执行「BLE active(True) + 4路 Encoder」组合软复位压测！")
    else:
        logger.log("  -> 当前固件不支持 BLE，仅执行 4路 Encoder 软复位压测")
    logger.log("=" * 64)

    round_results = []
    all_ok = True
    try:
        for r in range(1, rounds + 1):
            use_ble_combo = (ble_supported and r == 2)
            label = "第 %d/%d 轮 (%s)" % (r, rounds, "BLE+4路PCNT 组合" if use_ble_combo else "4路PCNT 不 deinit")
            code_arm = _SETUP_4ENC_AND_BLE_CODE if use_ble_combo else _SETUP_4ENC_CODE
            expect_tag = "PCNT_BLE_ARMED_OK" if use_ble_combo else "PCNT_ARMED_OK"

            # 1) 占用硬件（故意不调用 deinit / ble.active(False)）
            out, err = exec_raw(ser, code_arm, timeout=15.0)
            if err or expect_tag not in out:
                logger.log("[FAIL] %s 初始化失败: out=%r err=%r" % (label, out, err))
                round_results.append({"round": r, "combo_ble": use_ble_combo, "ok": False, "stage": "arm", "err": err or out})
                all_ok = False
                continue

            # 2) 退回 friendly REPL 并执行真正的 Ctrl+D 软复位 + 打断 boot.py/main.py
            saw_reboot, reboot_text = soft_reset_from_friendly(ser, timeout=10.0)
            if not saw_reboot:
                logger.log("[FAIL] %s 未检测到 'MPY: soft reboot'（可能未真正软复位）！" % label)
                round_results.append({"round": r, "combo_ble": use_ble_combo, "ok": False, "stage": "reboot", "err": reboot_text[-200:]})
                all_ok = False
                continue

            # 3) 软复位后立即重建 4 路 PCNT（及 BLE 若为组合轮）
            out2, err2 = exec_raw(ser, code_arm, timeout=15.0)
            if err2 or expect_tag not in out2:
                logger.log("[FAIL] %s 软复位后重建失败: out=%r err=%r" % (label, out2, err2))
                round_results.append({"round": r, "combo_ble": use_ble_combo, "ok": False, "stage": "rearm", "err": err2 or out2})
                all_ok = False
            else:
                logger.log("[PASS] %s: 看到 MPY: soft reboot 且重建全部成功" % label)
                round_results.append({"round": r, "combo_ble": use_ble_combo, "ok": True, "saw_reboot": True})
    finally:
        try:
            exec_raw(ser, _CLEANUP_4ENC_CODE, timeout=10.0)
        except Exception:
            pass

    return all_ok, round_results


def main():
    parser = argparse.ArgumentParser(description="ESP32-S3 定制固件 PC 端全自动串口验收")
    parser.add_argument("--port", help="串口路径（不传则自动探测 CH340/CP2102 等 UART0 口）")
    parser.add_argument("--baud", type=int, default=115200, help="波特率（默认 115200）")
    parser.add_argument("--expected-psram", choices=["N8R2", "N8R8", "N8R16"], help="严格校验目标 PSRAM 档位")
    parser.add_argument("--allow-no-ble", action="store_true", help="将缺失/失败的 bluetooth 降级为 WARN（用于旧固件基线测试）")
    parser.add_argument("--rounds", type=int, default=3, help="连续 Ctrl+D 软复位轮数（默认 3）")
    parser.add_argument("--skip-hard-reset", action="store_true", help="跳过开头 DTR/RTS 硬复位抓冷启动横幅")
    parser.add_argument("--script", default=DEFAULT_DEVICE_SCRIPT, help="板端 verify_firmware.py 路径")
    parser.add_argument("--log-dir", default=DEFAULT_LOG_DIR, help="按板子 MAC 自动保存 .log/.json 的目录（默认 verify_firmware/logs）")
    parser.add_argument("--no-log", action="store_true", help="禁用自动保存按 MAC 绑定的 .log/.json")
    parser.add_argument("--json-out", help="额外将汇总报告保存为指定 JSON 文件")
    args = parser.parse_args()

    logger = _TeeLogger()
    now = datetime.now()
    ts_display = now.strftime("%Y-%m-%d %H:%M:%S")
    ts_file = now.strftime("%Y%m%d_%H%M%S")

    if args.rounds < 3:
        logger.log("[提示] 软复位轮数已自动提升至至少 3 轮")
        args.rounds = 3

    if not os.path.isfile(args.script):
        print("[错误] 找不到板端验收脚本: %s" % args.script, file=sys.stderr)
        return 2

    port_info = None
    port_name = args.port
    if not port_name:
        port_info = find_uart_port()
        if port_info is None:
            print("[错误] 未能自动识别唯一 UART0 串口，请通过 --port 指定", file=sys.stderr)
            return 2
        port_name = port_info.device
    else:
        for p in serial.tools.list_ports.comports():
            if p.device == port_name:
                port_info = p
                break

    logger.log("=" * 64)
    logger.log("ESP32-S3 PC 端全自动串口验收")
    logger.log("时间: %s" % ts_display)
    logger.log("串口: %s @ %d" % (describe_port(port_info) if port_info else port_name, args.baud))
    logger.log("配置: expected_psram=%s | allow_no_ble=%s | rounds=%d" % (
        args.expected_psram, args.allow_no_ble, args.rounds
    ))
    logger.log("=" * 64)

    # 提示检查是否为原生 Espressif USB-JTAG (VID 0x303A)
    if port_info is not None and getattr(port_info, "vid", None) == 0x303A:
        logger.log("[WARN] 当前串口 VID=0x303A（原生 ESP USB-JTAG/OTG），疑似未将控制台切至 UART0 (GPIO43/44) 或插错了接口！")

    with open(args.script, "r", encoding="utf-8") as f:
        device_src = f.read()

    ser = None
    final_ok = False
    report = {
        "ok": False,
        "mac": None,
        "timestamp": ts_display,
        "timestamp_file": ts_file,
        "port": port_name,
        "port_desc": describe_port(port_info) if port_info else port_name,
        "config": {
            "expected_psram": args.expected_psram,
            "allow_no_ble": args.allow_no_ble,
            "rounds": args.rounds,
        },
        "boot_banner": "",
        "fw_verify": None,
        "soft_reset": None,
        "error": None,
    }

    try:
        ser = serial.Serial(port_name, args.baud, timeout=0.1)
        time.sleep(0.2)

        if not args.skip_hard_reset:
            logger.log("\n>>> [1/3] 硬复位并抓取冷启动横幅...")
            banner = hard_reset_capture_banner(ser)
            report["boot_banner"] = banner
            lines = [ln.strip() for ln in banner.splitlines() if ln.strip()]
            for ln in lines[:12]:
                logger.log("  | " + ln)
            if not any(("MicroPython" in ln or "YugegeRobot" in ln or "rst:" in ln) for ln in lines):
                logger.log("  | (提示: 本次 DTR/RTS 未抓到冷启动横幅，后续将从 os.uname() 读取板型标识)")
        else:
            logger.log("\n>>> [1/3] 跳过硬复位，直接中断至 REPL...")

        enter_raw_repl(ser)

        # 提前读取板子 MAC，确保后续即使中途异常也能绑定 MAC 保存日志
        board_mac = query_board_mac(ser)
        if board_mac:
            report["mac"] = board_mac
            logger.log("板子 MAC: %s" % board_mac)

        # 在内存里加载 verify_firmware.py（不写 VFS、不覆盖 boot.py/main.py）
        logger.log("\n>>> [2/3] 在 raw REPL 中内存执行 verify_firmware.py ...")
        runner = (
            "_FW_DISABLE_AUTO_RUN = True\n"
            + device_src
            + "\n_fw_res = run_tests(expected_psram=%r, allow_no_ble=%r, verbose=True, emit_json=True)\n"
            % (args.expected_psram, args.allow_no_ble)
        )
        out, err = exec_raw(ser, runner, timeout=60.0)
        fw_summary = None
        for line in out.splitlines():
            if line.startswith("__FW_VERIFY_JSON__:"):
                fw_summary = json.loads(line[len("__FW_VERIFY_JSON__:"):])
            else:
                logger.log(line)
        if err:
            logger.log("[STDERR]\n" + err)

        if fw_summary is None:
            report["error"] = "未收到 verify_firmware.py 的结构化汇总结果"
            logger.log("[FAIL] " + report["error"])
            return 1

        report["fw_verify"] = fw_summary
        sys_mac = (fw_summary.get("sys_info") or {}).get("unique_id")
        if sys_mac and not report["mac"]:
            report["mac"] = sys_mac

        # 第 3 步：连续 Ctrl+D 软复位压测（支持 BLE 时自动含组合轮）
        logger.log("\n>>> [3/3] 执行连续 Ctrl+D 软复位压测...")
        ble_supported = bool(fw_summary.get("ble_ok"))
        sr_ok, sr_rounds = run_soft_reset_stress(ser, args.rounds, ble_supported, logger)
        report["soft_reset"] = {"ok": sr_ok, "ble_combo_tested": ble_supported, "rounds": sr_rounds}

        # 软复位后再确认一次 UART0 交互正常
        out_ping, err_ping = exec_raw(ser, "import gc; gc.collect(); print('FINAL_FREE', gc.mem_free())", timeout=10.0)
        ping_ok = (not err_ping and "FINAL_FREE" in out_ping)
        logger.log("[收尾复测] UART0 响应与可用内存: %s" % (out_ping.strip() if ping_ok else ("FAIL " + err_ping)))

        final_ok = bool(fw_summary.get("ok")) and sr_ok and ping_ok
        report["ok"] = final_ok

        logger.log("\n" + "=" * 64)
        logger.log("PC 端总验收结论: %s" % ("通过 (OK)" if final_ok else "未通过 (FAIL)"))
        logger.log("  - 板子 MAC: %s" % (report.get("mac") or "UNKNOWN"))
        logger.log("  - 板端基线 (verify_firmware.py): %s | %s" % (
            "PASS" if fw_summary.get("ok") else "FAIL", fw_summary.get("counts")
        ))
        logger.log("  - 连续软复位 (%d 轮, BLE组合=%s): %s" % (
            args.rounds, ble_supported, "PASS" if sr_ok else "FAIL"
        ))
        logger.log("  - UART0 收尾复测: %s" % ("PASS" if ping_ok else "FAIL"))
        logger.log("=" * 64)

        return 0 if final_ok else 1
    except Exception as e:
        report["error"] = str(e)
        logger.log("[ERROR] PC 验收执行异常: %s" % e)
        return 1
    finally:
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass
        if not args.no_log:
            try:
                log_path, json_path = save_bound_logs(args.log_dir, logger, report, json_out=args.json_out)
                print("已保存绑定 MAC 的验收日志:\n  - LOG : %s\n  - JSON: %s" % (log_path, json_path))
            except Exception as le:
                print("[WARN] 保存验收日志失败: %s" % le, file=sys.stderr)
        elif args.json_out:
            try:
                parent = os.path.dirname(os.path.abspath(args.json_out))
                if parent:
                    os.makedirs(parent, exist_ok=True)
                with open(args.json_out, "w", encoding="utf-8") as jf:
                    json.dump(report, jf, ensure_ascii=False, indent=2)
                print("已保存 JSON 报告至: %s" % args.json_out)
            except Exception as je:
                print("[WARN] 保存 JSON 报告失败: %s" % je, file=sys.stderr)


if __name__ == "__main__":
    sys.exit(main())
