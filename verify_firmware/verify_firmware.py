# -*- coding: utf-8 -*-
"""
ESP32-S3 定制固件基线验收脚本（板端主脚本，零 drivers/ 依赖）
================================================================
适用范围：裸板 / 已装车均安全运行（默认不做 GPIO19/20 推挽输出、不挂 PWM、不驱电机/蜂鸣器）。
涵盖校验：
  1. 系统信息、esp.flash_size()（兼容 8MB / 16MB+）
  2. PSRAM 堆容量（未指定档位自动识别且 PSRAM=0 直接 FAIL；大块分配写入/回读/GC 回收校验）
  3. 分区表（esp32.Partition）与 VFS 动态容量校验 + 读写删测试
  4. GPIO19/20 释放安全检查（USB_SERIAL_JTAG_CONF0_REG + 输入上下拉 + 只读 I2C0 scan）
  5. GPIO45/46/47/48 仅输入态 Pin.irq() 注册/注销 + RAM/VFS 双哨兵防内存踩踏
  6. 4路硬件 PCNT (machine.Encoder / Counter，含 GPIO46) 与生命周期（GC 回收、接管、失效保护、参数预校验）
  7. 核心运行时模块（PWM API、I2C、network、neopixel、framebuf、_thread、ujson/uselect/ure/ustruct/utime/math）
  8. bluetooth 深度校验（BLE() -> active(True) -> mac/irq/GAP -> active(False)，默认 FAIL，可通过开关降为 WARN）
  9. LVGL 8.3 + 32 位色离线 flush_cb 契约校验（WARN，不阻塞；兼容重复执行）与 ili9XXX/espnow 等探测

用法：
  - Thonny / REPL 直接运行本文件（默认严格模式，要求 bluetooth 可用）
  - 测试当前旧固件（未编入 bluetooth）时，可把 ALLOW_NO_BLE 改为 True
  - 或导入调用：run_tests(expected_psram='N8R8', allow_no_ble=True)
"""

import gc
import os
import sys

try:
    import ujson as json
except ImportError:
    import json

try:
    import utime as time
except ImportError:
    import time

# ==============================================================================
# 顶部可调配置（Thonny 直接运行时生效）
# ==============================================================================
EXPECTED_PSRAM = None     # None=自动识别(PSRAM=0直接FAIL)；或 'N8R2' / 'N8R8' / 'N8R16'
ALLOW_NO_BLE = False      # False=蓝牙缺失/失败判 FAIL（默认必过）；True=降级为 WARN
RUN_ON_LOAD = True        # True=作为主脚本直接运行时自动执行验收
EMIT_JSON_LINE = False    # True=额外打印 __FW_VERIFY_JSON__:{...} 供 PC 脚本解析

# ==============================================================================
# ESP32-S3 寄存器与安全默认引脚（与 drivers/config.py 对齐）
# ==============================================================================
USB_SERIAL_JTAG_CONF0_REG = 0x60038018     # DR_REG_USB_DEVICE_BASE(0x60038000) + 0x18
USB_SERIAL_JTAG_USB_PAD_ENABLE = 1 << 14   # BIT(14)
USB_WRAP_OTG_CONF_REG = 0x60039000         # DR_REG_USB_WRAP_BASE(0x60039000) + 0x0
USB_WRAP_USB_PAD_ENABLE = 1 << 18          # BIT(18)

I2C_TEST_ID = 0
I2C_SDA_PIN = 20
I2C_SCL_PIN = 19
I2C_FREQ = 400000

IRQ_TEST_PINS = (45, 46, 47, 48)           # 仅输入态注册/注销中断，严禁配置为输出或触碰 43/44
PCNT_TEST_UNITS = (
    (0, 12, 13),
    (1, 46, 9),                            # 重点验证 GPIO46 (Input-only strapping pin)
    (2, 17, 18),
    (3, 6, 7),
)

MIN_FLASH_BYTES = 8 * 1024 * 1024          # 仓库三板型 (N8R2/N8R8/N8R16) 均为 8MB Flash
MIN_VFS_FLOOR_BYTES = int(4.5 * 1024 * 1024)  # 8MB Flash 下最小 VFS 容量下限 (partitions-8MiB.csv 为 5MB)
EXPECTED_FACTORY_BYTES = 0x2F0000          # partitions-8MiB.csv 中 factory 分区标准大小 (3008KB)

TMP_VFS_PATH = "/_fw_verify_tmp.bin"
SENTINEL_VFS_PATH = "/_fw_verify_sentinel.bin"

PSRAM_TIERS = {
    "N8R2":  (1500000,  6500000,   256 * 1024),
    "N8R8":  (6500000,  14000000, 1024 * 1024),
    "N8R16": (14000000, 64000000, 2048 * 1024),
}


def _now_ms():
    if hasattr(time, "ticks_ms"):
        return time.ticks_ms()
    return int(time.time() * 1000)


def _elapsed_ms(start):
    if hasattr(time, "ticks_diff"):
        return time.ticks_diff(_now_ms(), start)
    return _now_ms() - start


def _fmt_bytes(n):
    if n is None:
        return "N/A"
    if n >= 1024 * 1024:
        return "%.2f MB (%d B)" % (n / (1024.0 * 1024.0), n)
    if n >= 1024:
        return "%.1f KB (%d B)" % (n / 1024.0, n)
    return "%d B" % n


def _safe_remove(path):
    try:
        os.remove(path)
    except Exception:
        pass


def _make_pattern(length, seed=0x5A, mult=73):
    return bytes(((i * mult) ^ seed) & 0xFF for i in range(length))


class _Reporter(object):
    def __init__(self, verbose=True):
        self.verbose = verbose
        self.results = []
        self.counts = {"PASS": 0, "FAIL": 0, "WARN": 0, "INFO": 0, "SKIP": 0}

    def add(self, status, name, detail=""):
        if status not in self.counts:
            status = "INFO"
        self.counts[status] += 1
        self.results.append({"status": status, "name": name, "detail": str(detail)})
        if self.verbose:
            tag = "[%-4s]" % status
            if detail:
                print("%s %s: %s" % (tag, name, detail))
            else:
                print("%s %s" % (tag, name))


def _section(title, verbose):
    if verbose:
        print("\n--- %s ---" % title)


def _check_system(rep):
    info = {}
    try:
        u = os.uname()
        info["sysname"] = getattr(u, "sysname", "")
        info["release"] = getattr(u, "release", "")
        info["version"] = getattr(u, "version", "")
        info["machine"] = getattr(u, "machine", "")
        rep.add("INFO", "系统横幅", "%s | %s" % (info["machine"], info["version"]))
    except Exception as e:
        rep.add("WARN", "系统横幅", "os.uname() 失败: %s" % e)

    try:
        impl = sys.implementation
        info["implementation"] = str(impl)
        rep.add("INFO", "运行时", str(impl))
    except Exception as e:
        rep.add("INFO", "运行时", "获取失败: %s" % e)

    try:
        import machine
        info["freq_hz"] = machine.freq()
        uid = machine.unique_id()
        mac_str = ":".join("%02X" % b for b in uid)
        info["unique_id"] = mac_str
        info["mac"] = mac_str
        rep.add("INFO", "CPU/UID", "%d MHz | %s" % (info["freq_hz"] // 1000000, mac_str))
        if sys.platform == "esp32":
            rep.add("PASS", "目标平台", "sys.platform == 'esp32'")
        else:
            rep.add("FAIL", "目标平台", "期望 'esp32'，实际 '%s'" % sys.platform)
    except Exception as e:
        rep.add("FAIL", "目标平台", "machine 基础信息读取失败: %s" % e)

    return info


def _check_flash(rep):
    flash_size = None
    try:
        import esp
        if hasattr(esp, "flash_size"):
            flash_size = esp.flash_size()
            if flash_size >= MIN_FLASH_BYTES:
                note = "（8MB 档）" if flash_size == MIN_FLASH_BYTES else "（>=8MB，兼容更大 Flash）"
                rep.add("PASS", "Flash 容量", "%s %s" % (_fmt_bytes(flash_size), note))
            else:
                rep.add("FAIL", "Flash 容量", "%s < 最低要求 %s" % (_fmt_bytes(flash_size), _fmt_bytes(MIN_FLASH_BYTES)))
        else:
            rep.add("FAIL", "Flash 容量", "esp.flash_size() 不可用")
    except Exception as e:
        rep.add("FAIL", "Flash 容量", "读取失败: %s" % e)
    return flash_size


def _classify_psram(total_bytes):
    if total_bytes < 1000000:
        return "NONE"
    for tier, (lo, hi, _) in PSRAM_TIERS.items():
        if lo <= total_bytes < hi:
            return tier
    return "UNKNOWN"


def _check_psram(rep, expected_psram):
    gc.collect()
    mem_free = gc.mem_free()
    mem_alloc = gc.mem_alloc()
    total = mem_free + mem_alloc
    tier = _classify_psram(total)
    exp = expected_psram.strip().upper() if expected_psram else None

    if exp is not None and exp not in PSRAM_TIERS:
        rep.add("FAIL", "PSRAM 参数", "不支持的 expected_psram='%s'（可选: N8R2/N8R8/N8R16）" % expected_psram)
        return tier, total

    if tier == "NONE":
        rep.add("FAIL", "PSRAM 堆容量", "未检测到 PSRAM 堆！总堆仅 %s（期望至少 2MB 档）" % _fmt_bytes(total))
        return tier, total

    if exp is not None:
        lo, hi, _ = PSRAM_TIERS[exp]
        stress_size = PSRAM_TIERS[tier][2] if tier in PSRAM_TIERS else 128 * 1024
        if lo <= total < hi:
            rep.add("PASS", "PSRAM 堆容量", "实测档位 %s 匹配目标 %s | 总堆 %s (可用 %s)" % (
                tier, exp, _fmt_bytes(total), _fmt_bytes(mem_free)
            ))
        else:
            rep.add("FAIL", "PSRAM 堆容量", "实测档位 %s 不匹配目标 %s | 总堆 %s (期望 %s ~ %s)" % (
                tier, exp, _fmt_bytes(total), _fmt_bytes(lo), _fmt_bytes(hi)
            ))
    else:
        if tier in PSRAM_TIERS:
            stress_size = PSRAM_TIERS[tier][2]
            rep.add("PASS", "PSRAM 堆容量", "自动识别档位=%s | 总堆 %s (可用 %s)" % (
                tier, _fmt_bytes(total), _fmt_bytes(mem_free)
            ))
        else:
            stress_size = 128 * 1024
            rep.add("WARN", "PSRAM 堆容量", "检测到非常规堆容量 | 总堆 %s (可用 %s)" % (
                _fmt_bytes(total), _fmt_bytes(mem_free)
            ))

    # 大块连续分配 + 写入特征值 + 全量回读校验 + GC 内存回落检查
    buf = None
    chunk_size = 4096
    pat_a = _make_pattern(chunk_size, seed=0x5A, mult=73)
    pat_b = _make_pattern(chunk_size, seed=0xC3, mult=131)
    try:
        gc.collect()
        free_before = gc.mem_free()
        buf = bytearray(stress_size)
        free_during = gc.mem_free()

        n_chunks = stress_size // chunk_size
        for i in range(n_chunks):
            off = i * chunk_size
            buf[off:off + chunk_size] = pat_a if (i & 1) == 0 else pat_b

        # 回读全量比对（bytes() 切片拷贝 4KB，兼容所有 MicroPython 版本的比较语义）
        mv = memoryview(buf)
        bad_idx = -1
        for i in range(n_chunks):
            off = i * chunk_size
            expect = pat_a if (i & 1) == 0 else pat_b
            if bytes(mv[off:off + chunk_size]) != expect:
                bad_idx = i
                break
        mv = None

        if bad_idx >= 0:
            rep.add("FAIL", "PSRAM 读写校验", "%s 连续块第 %d 页回读数据不一致！" % (_fmt_bytes(stress_size), bad_idx))
        else:
            # 确认真的释放后 GC 回收
            del buf
            buf = None
            gc.collect()
            free_after = gc.mem_free()
            leaked = free_before - free_after
            if leaked <= 16384:
                rep.add("PASS", "PSRAM 读写与回收", "%s 全量写入回读一致 | 分配前 %s / 占用中 %s / 回收后 %s (差额 %d B)" % (
                    _fmt_bytes(stress_size), _fmt_bytes(free_before), _fmt_bytes(free_during), _fmt_bytes(free_after), leaked
                ))
            else:
                rep.add("FAIL", "PSRAM 读写与回收", "释放 %s 后内存未正常回落：前 %d B -> 后 %d B (差额 %d B)" % (
                    _fmt_bytes(stress_size), free_before, free_after, leaked
                ))
    except MemoryError as e:
        rep.add("FAIL", "PSRAM 读写与回收", "连续分配 %s 失败: %s" % (_fmt_bytes(stress_size), e))
    except Exception as e:
        rep.add("FAIL", "PSRAM 读写与回收", "测试异常: %s" % e)
    finally:
        if buf is not None:
            buf = None
        gc.collect()

    return tier, total


def _check_partitions_and_vfs(rep, flash_size):
    vfs_part_size = None
    factory_size = None
    vfs_total = None
    vfs_free = None

    try:
        import esp32
        fat_subtype = getattr(esp32.Partition, "SUBTYPE_DATA_FAT", 0x81)
        app_parts = esp32.Partition.find(esp32.Partition.TYPE_APP)
        data_parts = esp32.Partition.find(esp32.Partition.TYPE_DATA)
        summary = []
        for p in app_parts + data_parts:
            ptype, subtype, addr, size, label, encrypted = p.info()
            summary.append("%s@0x%X(%s)" % (label, addr, _fmt_bytes(size)))
            if label == "factory" or (ptype == esp32.Partition.TYPE_APP and factory_size is None):
                factory_size = size
            if label == "vfs" or (ptype == esp32.Partition.TYPE_DATA and subtype == fat_subtype):
                vfs_part_size = size
        rep.add("INFO", "分区表详情", " | ".join(summary) if summary else "未枚举到分区")

        if factory_size is None:
            rep.add("FAIL", "App 分区", "未找到 factory/app 分区")
        elif factory_size >= EXPECTED_FACTORY_BYTES:
            rep.add("PASS", "App 分区", "factory=%s (>= 标准 0x%X)" % (_fmt_bytes(factory_size), EXPECTED_FACTORY_BYTES))
        else:
            rep.add("WARN", "App 分区", "factory=%s (< 当前定制标准 0x%X，若对方增删功能请注意空间)" % (
                _fmt_bytes(factory_size), EXPECTED_FACTORY_BYTES
            ))

        if vfs_part_size is None:
            rep.add("FAIL", "VFS 分区表", "未找到 vfs/fat 数据分区")
        elif vfs_part_size >= MIN_VFS_FLOOR_BYTES:
            rep.add("PASS", "VFS 分区表", "vfs=%s (>= 下限 %s)" % (_fmt_bytes(vfs_part_size), _fmt_bytes(MIN_VFS_FLOOR_BYTES)))
        else:
            rep.add("FAIL", "VFS 分区表", "vfs=%s (< 下限 %s)" % (_fmt_bytes(vfs_part_size), _fmt_bytes(MIN_VFS_FLOOR_BYTES)))
    except Exception as e:
        rep.add("WARN", "分区表检查", "esp32.Partition 查询失败: %s" % e)

    try:
        st = os.statvfs("/")
        bsize = st[0]
        frsize = st[1] if st[1] else bsize
        blocks = st[2]
        bfree = st[3]
        vfs_total = frsize * blocks
        vfs_free = frsize * bfree

        if vfs_part_size is not None and vfs_part_size > 0:
            ratio = vfs_total / float(vfs_part_size)
            if 0.75 <= ratio <= 1.05 and vfs_total >= int(MIN_VFS_FLOOR_BYTES * 0.85):
                rep.add("PASS", "VFS 容量对照", "实际 %s / 分区 %s (利用率 %.1f%%), 可用 %s" % (
                    _fmt_bytes(vfs_total), _fmt_bytes(vfs_part_size), ratio * 100.0, _fmt_bytes(vfs_free)
                ))
            else:
                rep.add("FAIL", "VFS 容量对照", "实际 %s 与分区 %s 偏差异常 (比例 %.1f%%)" % (
                    _fmt_bytes(vfs_total), _fmt_bytes(vfs_part_size), ratio * 100.0
                ))
        else:
            if vfs_total >= int(MIN_VFS_FLOOR_BYTES * 0.85):
                rep.add("PASS", "VFS 容量", "总计 %s, 可用 %s" % (_fmt_bytes(vfs_total), _fmt_bytes(vfs_free)))
            else:
                rep.add("FAIL", "VFS 容量", "总计 %s 偏小 (< %s)" % (_fmt_bytes(vfs_total), _fmt_bytes(int(MIN_VFS_FLOOR_BYTES * 0.85))))
    except Exception as e:
        rep.add("FAIL", "VFS 容量", "os.statvfs('/') 失败: %s" % e)

    # 临时文件读写删校验
    payload = _make_pattern(1024, seed=0x33, mult=29)
    try:
        with open(TMP_VFS_PATH, "wb") as f:
            f.write(payload)
        with open(TMP_VFS_PATH, "rb") as f:
            got = f.read()
        if got == payload:
            rep.add("PASS", "VFS 文件读写", "1024B 写入回读一致")
        else:
            rep.add("FAIL", "VFS 文件读写", "回读内容不一致 (len=%d)" % len(got))
    except Exception as e:
        rep.add("FAIL", "VFS 文件读写", "读写异常: %s" % e)
    finally:
        _safe_remove(TMP_VFS_PATH)

    return vfs_total, vfs_part_size


def _check_gpio19_20_safe(rep):
    from machine import Pin, I2C, mem32

    # 1. 读取初始化前 USB 控制器寄存器（只读诊断）
    try:
        jtag_before = mem32[USB_SERIAL_JTAG_CONF0_REG] & 0xFFFFFFFF
        wrap_before = mem32[USB_WRAP_OTG_CONF_REG] & 0xFFFFFFFF
        rep.add("INFO", "USB 寄存器(前)", "JTAG_CONF0=0x%08X (PAD_EN=%d) | WRAP_CONF=0x%08X (PAD_EN=%d)" % (
            jtag_before, 1 if (jtag_before & USB_SERIAL_JTAG_USB_PAD_ENABLE) else 0,
            wrap_before, 1 if (wrap_before & USB_WRAP_USB_PAD_ENABLE) else 0,
        ))
    except Exception as e:
        rep.add("WARN", "USB 寄存器(前)", "mem32 读取失败: %s" % e)

    # 2. 输入上下拉安全读取（禁止推挽输出与 PWM 挂载，兼容装车外设未上电场景）
    pull_info = {}
    init_ok = True
    try:
        for pid in (19, 20):
            p_up = Pin(pid, Pin.IN, Pin.PULL_UP)
            time.sleep_ms(5)
            v_up = p_up.value()
            p_dn = Pin(pid, Pin.IN, Pin.PULL_DOWN)
            time.sleep_ms(5)
            v_dn = p_dn.value()
            pull_info[pid] = (v_up, v_dn)
            # 恢复高阻输入态
            Pin(pid, Pin.IN)

        # 读取 Pin 初始化后的 USB_SERIAL_JTAG_USB_PAD_ENABLE 位
        jtag_after = mem32[USB_SERIAL_JTAG_CONF0_REG] & 0xFFFFFFFF
        pad_en = 1 if (jtag_after & USB_SERIAL_JTAG_USB_PAD_ENABLE) else 0
        if pad_en == 0:
            rep.add("PASS", "GPIO19/20 JTAG 解绑", "USB_SERIAL_JTAG_CONF0_REG=0x%08X (USB_PAD_ENABLE=0)" % jtag_after)
        else:
            rep.add("FAIL", "GPIO19/20 JTAG 解绑", "USB_SERIAL_JTAG_USB_PAD_ENABLE 仍为 1 (0x%08X)，USB 垫未释放！" % jtag_after)
    except Exception as e:
        init_ok = False
        rep.add("FAIL", "GPIO19/20 初始化", "异常: %s" % e)
    finally:
        for pid in (19, 20):
            try:
                Pin(pid, Pin.IN)
            except Exception:
                pass

    # 3. 只读 I2C0 总线探测 (SDA=20, SCL=19)
    i2c_devs = []
    i2c_ok = False
    try:
        i2c = I2C(I2C_TEST_ID, sda=Pin(I2C_SDA_PIN), scl=Pin(I2C_SCL_PIN), freq=I2C_FREQ)
        i2c_devs = list(i2c.scan() or ())
        i2c_ok = True
        if i2c_devs:
            rep.add("PASS", "I2C0 探测 (19/20)", "扫到外设: %s（直接证明 GPIO19/20 硬件复用正常）" % [hex(d) for d in i2c_devs])
        else:
            rep.add("INFO", "I2C0 探测 (19/20)", "scan() 为空（裸板或装车外设未上电均属正常）")
    except Exception as e:
        rep.add("FAIL", "I2C0 探测 (19/20)", "I2C(0, sda=20, scl=19) 创建/扫描失败: %s" % e)
    finally:
        for pid in (19, 20):
            try:
                Pin(pid, Pin.IN)
            except Exception:
                pass

    # 4. 综合解读输入上下拉结果（不自动做推挽输出或挂载 PWM）
    if init_ok and pull_info:
        s19 = pull_info[19]
        s20 = pull_info[20]
        detail = "GPIO19(UP=%d, DOWN=%d) | GPIO20(UP=%d, DOWN=%d)" % (s19[0], s19[1], s20[0], s20[1])
        if i2c_devs:
            rep.add("PASS", "GPIO19/20 上下拉", detail + "（已检测到 I2C 外设，外部上拉压过内部弱下拉属正常）")
        elif s19 == (1, 0) and s20 == (1, 0):
            rep.add("PASS", "GPIO19/20 上下拉", detail + "（弱上拉=1/弱下拉=0，符合空载普通 IO）")
        else:
            rep.add("WARN", "GPIO19/20 上下拉", detail + "（若已装车可能是外接上拉/未上电外设钳位；主脚本已跳过推挽/PWM，请用 verify_car_loopback.py 阶段 A 确认）")

    rep.add("INFO", "GPIO19/20 推挽/PWM", "按装车安全规范已在主脚本跳过；请断开外设/确认裸板后用 verify_car_loopback.py 阶段 A 实测")
    return i2c_ok, i2c_devs


def _check_extended_gpio_irq(rep):
    from machine import Pin

    ram_pat = _make_pattern(256, seed=0xA5, mult=37)
    ram_sentinel = bytearray(ram_pat)
    vfs_pat = _make_pattern(256, seed=0x5E, mult=61)
    registered = []

    def _irq_noop(_pin):
        pass

    try:
        # 写入 VFS 哨兵文件
        with open(SENTINEL_VFS_PATH, "wb") as f:
            f.write(vfs_pat)

        # 仅以输入态注册/注销 GPIO45~48 中断（绝不设为输出）
        ok_pins = []
        fail_pins = []
        for pid in IRQ_TEST_PINS:
            try:
                p = Pin(pid, Pin.IN)
                p.irq(trigger=Pin.IRQ_FALLING, handler=_irq_noop)
                registered.append(p)
                ok_pins.append(pid)
            except Exception as e:
                fail_pins.append("%d(%s)" % (pid, e))

        # 注销中断后再检查双哨兵
        for p in registered:
            try:
                p.irq(handler=None)
            except Exception:
                pass
        registered = []

        gc.collect()

        # 校验 RAM 哨兵
        ram_ok = (bytes(ram_sentinel) == ram_pat)
        # 校验 VFS 哨兵
        with open(SENTINEL_VFS_PATH, "rb") as f:
            got_vfs = f.read()
        vfs_ok = (got_vfs == vfs_pat)

        if not fail_pins and ram_ok and vfs_ok:
            rep.add("PASS", "GPIO45~48 中断与双哨兵", "输入态 IRQ 注册/注销成功 %s；RAM 与 VFS 哨兵均完整无踩踏" % str(ok_pins))
        else:
            msgs = []
            if fail_pins:
                msgs.append("失败引脚=%s" % ", ".join(fail_pins))
            if not ram_ok:
                msgs.append("RAM 哨兵损坏")
            if not vfs_ok:
                msgs.append("VFS 哨兵损坏")
            rep.add("FAIL", "GPIO45~48 中断与双哨兵", " | ".join(msgs))
    except Exception as e:
        rep.add("FAIL", "GPIO45~48 中断与双哨兵", "测试异常: %s" % e)
    finally:
        for p in registered:
            try:
                p.irq(handler=None)
            except Exception:
                pass
        _safe_remove(SENTINEL_VFS_PATH)


def _alloc_and_drop_encoder(Encoder, unit, a, b):
    # 在独立栈帧中创建并释放引用，确保 del + gc.collect() 真正触发 finaliser
    e = Encoder(unit, a, b, phases=4, filter_ns=1000)
    uid = e.id()
    e.value(77)
    val = e.value()
    del e
    return uid, val


def _check_pcnt(rep):
    import machine

    missing = [n for n in ("Encoder", "encoder", "Counter", "counter") if not hasattr(machine, n)]
    if missing:
        rep.add("FAIL", "PCNT 模块导出", "machine 缺少属性: %s" % missing)
        return

    Encoder = machine.Encoder
    Counter = machine.Counter
    rep.add("PASS", "PCNT 模块导出", "Encoder / encoder / Counter / counter 均存在")

    # 检查常量
    enc_consts = ("IRQ_ZERO", "IRQ_ROLL_OVER", "IRQ_ROLL_UNDER", "IRQ_MATCH")
    cnt_consts = enc_consts + ("RISING", "FALLING", "UP", "DOWN")
    m_enc = [c for c in enc_consts if not hasattr(Encoder, c)]
    m_cnt = [c for c in cnt_consts if not hasattr(Counter, c)]
    if m_enc or m_cnt:
        rep.add("FAIL", "PCNT 常量导出", "缺少 Encoder:%s Counter:%s" % (m_enc, m_cnt))
    else:
        rep.add("PASS", "PCNT 常量导出", "IRQ_* / RISING / FALLING / UP / DOWN 齐全")

    objs = []
    try:
        # 1. 同时初始化 4 路硬件正交编码器（含 GPIO46）
        for u, a, b in PCNT_TEST_UNITS:
            e = Encoder(u, a, b, phases=4, filter_ns=1000)
            objs.append(e)
            if e.id() != u:
                raise RuntimeError("Unit %d id() 返回 %s" % (u, e.id()))
        rep.add("PASS", "4路 PCNT 同时初始化", "Unit 0~3 含 GPIO46 均就绪: %s" % str(PCNT_TEST_UNITS))

        # 2. 读写、32位边界、滤波、暂停/恢复、status 检查
        e0 = objs[0]
        try:
            e0.value(100)
            assert e0.value() == 100, "value(100) 读回异常"
            e0.value(2000000000)
            assert e0.value() == 2000000000, "32位正数读写异常: %s" % e0.value()
            e0.value(-2000000000)
            assert e0.value() == -2000000000, "32位负数读写异常: %s" % e0.value()
            prev_ns = e0.filter_ns(500)
            assert 950 <= prev_ns <= 1050, "filter_ns 初始读回异常: %s" % prev_ns
            prev_ns2 = e0.filter_ns()
            assert 450 <= prev_ns2 <= 550, "filter_ns(500) 读回异常: %s" % prev_ns2
            e0.pause()
            e0.resume()
            st = e0.status()
            assert isinstance(st, int), "status() 非 int: %r" % (st,)
            e0.value(0)
            rep.add("PASS", "PCNT API 与 32位计数", "value(±2e9)/filter_ns/pause/resume/status 正常 (prev_ns=%d->%d)" % (prev_ns, prev_ns2))
        except Exception as ex:
            rep.add("FAIL", "PCNT API 与 32位计数", "异常: %s" % ex)

        # 2b. 64位 setter 截断探测（当前固件 machine_encoder.c 使用 mp_obj_get_int_truncated，独立分级为 WARN 不阻断后续测试）
        try:
            big_val = 10000000000
            e0.value(big_val)
            got_big = e0.value()
            e0.value(0)
            if got_big == big_val:
                rep.add("PASS", "PCNT 64位 setter", "value(10000000000) 精确回读")
            else:
                rep.add("WARN", "PCNT 64位 setter", "写入 %d 回读 %d（被截断为 32 位；当前固件已知限制 mp_obj_get_int_truncated）" % (big_val, got_big))
        except Exception as ex:
            rep.add("WARN", "PCNT 64位 setter", "探测异常: %s" % ex)

        # 3. 纯软件参数预校验：非法参数抛 ValueError 且不破坏正在运行的 Unit 0
        try:
            e0.value(12345)
            bad_cases = (
                ("unit越界(99)", lambda: Encoder(99, 12, 13)),
                ("unit越界(-1)", lambda: Encoder(-1, 12, 13)),
                ("AB同脚",       lambda: Encoder(0, 12, 12)),
                ("phases=3",     lambda: Encoder(0, 12, 13, phases=3)),
                ("filter_ns=-1", lambda: Encoder(0, 12, 13, filter_ns=-1)),
            )
            bad_errs = []
            for label, fn in bad_cases:
                try:
                    bad_obj = fn()
                    try:
                        bad_obj.deinit()
                    except Exception:
                        pass
                    bad_errs.append("%s 未抛异常" % label)
                except ValueError:
                    pass
                except Exception as ex:
                    bad_errs.append("%s 抛出非 ValueError: %r" % (label, ex))

            if not bad_errs and e0.id() == 0 and e0.value() == 12345:
                rep.add("PASS", "PCNT 参数预校验保护", "5 类非法参数均抛 ValueError 且原 Unit 0 (val=12345) 未受影响")
            else:
                rep.add("FAIL", "PCNT 参数预校验保护", "异常=%s | e0.id()=%s e0.value()=%s" % (bad_errs, e0.id(), e0.value()))
        except Exception as ex:
            rep.add("FAIL", "PCNT 参数预校验保护", "异常: %s" % ex)

        # 4. 同会话安全接管 + 失效对象保护
        try:
            e0_new = Encoder(0, 12, 13, phases=4, filter_ns=1000)
            objs.append(e0_new)
            old_id = e0.id()
            new_id = e0_new.id()
            stale_errs = []
            for mname, fn in (
                ("value",     lambda: e0.value()),
                ("filter_ns", lambda: e0.filter_ns()),
                ("pause",     lambda: e0.pause()),
                ("resume",    lambda: e0.resume()),
                ("status",    lambda: e0.status()),
            ):
                try:
                    fn()
                    stale_errs.append(mname)
                except ValueError:
                    pass
                except Exception as ex:
                    stale_errs.append("%s(%r)" % (mname, ex))

            if old_id == -1 and new_id == 0 and not stale_errs:
                rep.add("PASS", "PCNT 同会话接管与失效保护", "旧对象 id()=-1，新对象 id()=0，5 个旧方法均抛 ValueError")
            else:
                rep.add("FAIL", "PCNT 同会话接管与失效保护", "old_id=%s new_id=%s 未拦截方法=%s" % (old_id, new_id, stale_errs))
        except Exception as ex:
            rep.add("FAIL", "PCNT 同会话接管与失效保护", "异常: %s" % ex)

        # 全部释放以便测 GC 回收与 Counter
        for o in objs:
            try:
                o.deinit()
            except Exception:
                pass
        objs = []

        # 5. del + gc.collect() 自动回收测试
        try:
            uid, val = _alloc_and_drop_encoder(Encoder, 0, 12, 13)
            gc.collect()
            e_after_gc = Encoder(0, 12, 13, phases=4, filter_ns=1000)
            objs.append(e_after_gc)
            if uid == 0 and val == 77 and e_after_gc.id() == 0:
                e_after_gc.deinit()
                if e_after_gc.id() == -1:
                    rep.add("PASS", "PCNT GC Finaliser 回收", "函数作用域退出 + gc.collect() 后 Unit 0 可重新创建并正常 deinit")
                else:
                    rep.add("FAIL", "PCNT GC Finaliser 回收", "deinit() 后 id()=%s (期望 -1)" % e_after_gc.id())
            else:
                rep.add("FAIL", "PCNT GC Finaliser 回收", "uid=%s val=%s reinit_id=%s" % (uid, val, e_after_gc.id()))
        except Exception as ex:
            rep.add("FAIL", "PCNT GC Finaliser 回收", "异常: %s" % ex)
        finally:
            for o in objs:
                try:
                    o.deinit()
                except Exception:
                    pass
            objs = []

        # 6. Counter 基本模式测试
        try:
            cnt = Counter(0, 12, Counter.UP, edge=Counter.RISING, filter_ns=1000)
            objs.append(cnt)
            cnt.value(42)
            assert cnt.id() == 0 and cnt.value() == 42
            cnt.deinit()
            assert cnt.id() == -1
            cnt2 = Counter(0, 12, Counter.DOWN, edge=Counter.FALLING, filter_ns=500)
            objs.append(cnt2)
            assert cnt2.id() == 0
            cnt2.deinit()
            objs = []
            rep.add("PASS", "PCNT Counter 基础模式", "RISING/UP 与 FALLING/DOWN 初始化、读写、deinit 正常")
        except Exception as ex:
            rep.add("FAIL", "PCNT Counter 基础模式", "异常: %s" % ex)

    except Exception as e:
        rep.add("FAIL", "PCNT 硬件编码器测试", "异常: %s" % e)
    finally:
        for o in objs:
            try:
                o.deinit()
            except Exception:
                pass
        # 兜底清理 Unit 0~3 防止异常退出残留
        gc.collect()


def _check_core_modules(rep):
    # machine.PWM API（不驱动任何硬件引脚）
    try:
        from machine import PWM
        missing = [a for a in ("freq", "duty_u16", "deinit") if not hasattr(PWM, a)]
        if not missing:
            rep.add("PASS", "machine.PWM API", "具备 freq / duty_u16 / deinit（未驱动任何引脚）")
        else:
            rep.add("FAIL", "machine.PWM API", "缺少方法: %s" % missing)
    except Exception as e:
        rep.add("FAIL", "machine.PWM API", "导入失败: %s" % e)

    # network（只实例化检查，不强行拉起热点/联网）
    try:
        import network
        sta = network.WLAN(network.STA_IF)
        ap = network.WLAN(network.AP_IF)
        rep.add("PASS", "network 模块", "STA_IF(active=%s) / AP_IF(active=%s)" % (sta.active(), ap.active()))
    except Exception as e:
        rep.add("FAIL", "network 模块", "检查失败: %s" % e)

    # neopixel / framebuf
    for mod_name, attr in (("neopixel", "NeoPixel"), ("framebuf", "FrameBuffer")):
        try:
            m = __import__(mod_name)
            if hasattr(m, attr):
                rep.add("PASS", "%s 模块" % mod_name, "已内置且含 %s" % attr)
            else:
                rep.add("FAIL", "%s 模块" % mod_name, "缺少属性 %s" % attr)
        except Exception as e:
            rep.add("FAIL", "%s 模块" % mod_name, "导入失败: %s" % e)

    # _thread
    try:
        import _thread
        lock = _thread.allocate_lock()
        assert lock.acquire(1)
        assert lock.locked()
        lock.release()
        assert not lock.locked()
        done = [0]

        def _worker():
            done[0] = 1

        _thread.start_new_thread(_worker, ())
        t0 = _now_ms()
        while not done[0] and _elapsed_ms(t0) < 500:
            time.sleep_ms(5)
        if done[0]:
            rep.add("PASS", "_thread 模块", "锁操作与子线程启动正常")
        else:
            rep.add("FAIL", "_thread 模块", "子线程 500ms 内未置位完成标志")
    except Exception as e:
        rep.add("FAIL", "_thread 模块", "检查失败: %s" % e)

    # 标准/工具模块
    try:
        obj = {"k": [1, 2, "ok"]}
        assert json.loads(json.dumps(obj)) == obj
        import uselect
        import struct
        import math
        try:
            import ure as re
        except ImportError:
            import re
        assert re.search("s3", "esp32s3") is not None
        assert struct.unpack("<H", struct.pack("<H", 0x1234))[0] == 0x1234
        assert abs(math.sin(0.0)) < 1e-6
        assert hasattr(time, "ticks_ms") and hasattr(time, "ticks_diff")
        _ = uselect.poll()
        rep.add("PASS", "基础标准库", "json / uselect / struct / re / math / ticks_ms 均正常")
    except Exception as e:
        rep.add("FAIL", "基础标准库", "检查失败: %s" % e)


def _check_bluetooth(rep, allow_no_ble):
    fail_level = "WARN" if allow_no_ble else "FAIL"
    ble = None
    irq_events = []

    def _ble_irq(event, data):
        irq_events.append(event)

    try:
        import bluetooth
    except ImportError:
        tip = "（已开启 allow_no_ble，降级为 WARN；旧固件 MICROPY_PY_BLUETOOTH=0 预期如此）" if allow_no_ble else "（默认必过；旧固件基线测试可设 ALLOW_NO_BLE=True 或 --allow-no-ble）"
        rep.add(fail_level, "bluetooth 深度校验", "未编译 bluetooth 模块 " + tip)
        return False

    try:
        ble = bluetooth.BLE()
        ble.irq(_ble_irq)
        ble.active(True)
        if not ble.active():
            rep.add(fail_level, "bluetooth 深度校验", "ble.active(True) 后仍为 False")
            return False

        mac_info = ble.config("mac")
        if not (isinstance(mac_info, tuple) and len(mac_info) == 2 and len(mac_info[1]) == 6):
            rep.add(fail_level, "bluetooth 深度校验", "MAC 返回格式异常: %r" % (mac_info,))
            return False
        addr_type, addr_bytes = mac_info
        mac_str = ":".join("%02X" % b for b in addr_bytes)

        # 基础 GAP 配置读取与安全停止指令验证
        gap_detail = ""
        for key in ("gap_name", "mtu"):
            try:
                gap_detail += " %s=%r" % (key, ble.config(key))
            except Exception:
                pass
        ble.gap_advertise(None)
        ble.gap_scan(None)

        rep.add("PASS", "bluetooth 深度校验", "BLE active OK | addr_type=%s MAC=%s |%s | irq/gap 正常" % (
            addr_type, mac_str, gap_detail
        ))
        return True
    except Exception as e:
        rep.add(fail_level, "bluetooth 深度校验", "BLE 功能调用异常: %s" % e)
        return False
    finally:
        if ble is not None:
            try:
                ble.irq(None)
            except Exception:
                pass
            try:
                ble.active(False)
            except Exception:
                pass
            try:
                if ble.active():
                    rep.add("WARN", "bluetooth 清理", "finally 中 ble.active(False) 后仍为 True")
            except Exception:
                pass


def _get_lv_test_cache():
    try:
        import __main__
        state = __main__.__dict__.get("_fw_verify_lv_state")
        if isinstance(state, dict):
            return state
        state = {}
        __main__.__dict__["_fw_verify_lv_state"] = state
        return state
    except Exception:
        return {}


def _check_lvgl_and_display(rep):
    # LVGL 8.3 + 32 位色契约校验（drivers/ui.py 强依赖；按需求分级为 WARN 不阻塞）
    try:
        import lvgl as lv
    except ImportError:
        rep.add("WARN", "LVGL 8.3 契约", "未编译 lvgl 模块（使用纯 OLED 不阻塞，但 drivers/ui.py 无法运行）")
        lv = None

    if lv is not None:
        widget = None
        try:
            ver = ""
            if hasattr(lv, "version_major"):
                ver = "v%s.%s.%s" % (lv.version_major(), lv.version_minor(), lv.version_patch())
            color_sz = getattr(getattr(lv, "color_t", None), "__SIZE__", None)

            req_attrs = ("init", "disp_draw_buf_t", "disp_drv_t", "scr_act", "color_black", "OPA", "SCROLLBAR_MODE")
            missing = [a for a in req_attrs if not hasattr(lv, a)]
            if missing or color_sz != 4:
                rep.add("WARN", "LVGL 8.3 契约", "%s color_t.__SIZE__=%r (drivers/ui.py 要求 4/LVGL8.3) | 缺属性=%s" % (
                    ver or "unknown", color_sz, missing
                ))
            else:
                # 兼容同一 REPL 会话重复执行：未初始化时才调 lv.init()
                already_init = False
                if hasattr(lv, "is_initialized"):
                    try:
                        already_init = bool(lv.is_initialized())
                    except Exception:
                        already_init = False
                if not already_init:
                    lv.init()

                cache = _get_lv_test_cache()
                flush_state = cache.get("flush_state")
                if flush_state is None:
                    flush_state = {"calls": 0, "deref_len": 0, "err": None}
                    cache["flush_state"] = flush_state
                flush_state["calls"] = 0
                flush_state["deref_len"] = 0
                flush_state["err"] = None

                disp = cache.get("disp")
                drv = cache.get("drv")
                if disp is None or drv is None:
                    W, H = 128, 64
                    ROWS = 8
                    buf = bytearray(W * ROWS * 4)
                    db = lv.disp_draw_buf_t()
                    db.init(buf, None, W * ROWS)

                    drv = lv.disp_drv_t()
                    drv.init()
                    drv.draw_buf = db
                    drv.hor_res = W
                    drv.ver_res = H

                    def _dummy_flush(d, area, color_p):
                        try:
                            n_px = (area.x2 - area.x1 + 1) * (area.y2 - area.y1 + 1)
                            raw = color_p.__dereference__(n_px * 4)
                            flush_state["calls"] += 1
                            flush_state["deref_len"] = len(raw)
                        except Exception as ex:
                            flush_state["err"] = repr(ex)
                        finally:
                            d.flush_ready()

                    drv.flush_cb = _dummy_flush
                    disp = drv.register()
                    cache["buf"] = buf
                    cache["db"] = db
                    cache["drv"] = drv
                    cache["disp"] = disp

                scr = disp.get_scr_act() if hasattr(disp, "get_scr_act") else lv.scr_act()
                scr.set_style_bg_color(lv.color_black(), 0)
                scr.set_style_bg_opa(lv.OPA.COVER, 0)
                scr.clear_flag(lv.obj.FLAG.SCROLLABLE)
                scr.set_scrollbar_mode(lv.SCROLLBAR_MODE.OFF)
                widget = lv.label(scr)
                widget.set_text("OK")
                widget.center()
                if hasattr(scr, "invalidate"):
                    scr.invalidate()
                if hasattr(lv, "refr_now"):
                    lv.refr_now(disp)
                else:
                    lv.timer_handler()

                if flush_state["err"] is None and flush_state["calls"] > 0 and flush_state["deref_len"] > 0:
                    rep.add("PASS", "LVGL 8.3 契约", "%s 32位色(SIZE=4) | 离线 flush_cb=%d次 deref=%dB（兼容 drivers/ui.py）" % (
                        ver or "LVGL8", flush_state["calls"], flush_state["deref_len"]
                    ))
                else:
                    rep.add("WARN", "LVGL 8.3 契约", "离线渲染回调异常: calls=%d deref=%d err=%s" % (
                        flush_state["calls"], flush_state["deref_len"], flush_state["err"]
                    ))
        except Exception as e:
            rep.add("WARN", "LVGL 8.3 契约", "校验异常（不阻塞）: %s" % e)
        finally:
            if widget is not None:
                try:
                    widget.delete()
                except Exception:
                    pass

    # ili9XXX（INFO 探测）
    try:
        import ili9XXX
        drivers = [d for d in ("st7789", "gc9a01", "ili9341", "ili9488", "st7735") if hasattr(ili9XXX, d)]
        rep.add("INFO", "ili9XXX 屏幕驱动", "可用: %s" % drivers)
    except Exception as e:
        rep.add("INFO", "ili9XXX 屏幕驱动", "未包含 (%s)" % e)


def _check_optional_modules(rep):
    # espnow（当前 v1.19.1 未包含，按要求设为 WARN/INFO）
    try:
        import espnow
        if hasattr(espnow, "ESPNow"):
            rep.add("PASS", "espnow 模块", "已内置 espnow.ESPNow（加分项）")
        else:
            rep.add("WARN", "espnow 模块", "可导入但缺少 ESPNow 类")
    except ImportError:
        rep.add("WARN", "espnow 模块", "未编译 espnow（当前 v1.19.1 基线原本未内置，不阻塞）")
    except Exception as e:
        rep.add("WARN", "espnow 模块", "探测异常: %s" % e)

    for mname in ("uasyncio", "lodepng", "espidf", "webrepl"):
        try:
            __import__(mname)
            rep.add("INFO", "扩展模块 %s" % mname, "存在")
        except ImportError:
            rep.add("INFO", "扩展模块 %s" % mname, "未内置")

    try:
        root_files = os.listdir("/")
        has_boot = "boot.py" in root_files
        has_main = "main.py" in root_files
        rep.add("INFO", "板载 VFS 根目录", "文件数=%d | boot.py=%s main.py=%s（本验收不依赖 drivers/）" % (
            len(root_files), has_boot, has_main
        ))
    except Exception as e:
        rep.add("INFO", "板载 VFS 根目录", "枚举失败: %s" % e)


def run_tests(expected_psram=None, allow_no_ble=None, verbose=True, emit_json=None):
    exp = EXPECTED_PSRAM if expected_psram is None else expected_psram
    allow_nb = ALLOW_NO_BLE if allow_no_ble is None else bool(allow_no_ble)
    do_json = EMIT_JSON_LINE if emit_json is None else bool(emit_json)

    rep = _Reporter(verbose=verbose)
    t_start = _now_ms()

    if verbose:
        print("=" * 64)
        print("ESP32-S3 定制固件基线验收 (verify_firmware.py)")
        print("配置: EXPECTED_PSRAM=%r | ALLOW_NO_BLE=%s" % (exp, allow_nb))
        print("=" * 64)

    _section("1. 系统与 Flash", verbose)
    sys_info = _check_system(rep)
    flash_size = _check_flash(rep)

    _section("2. PSRAM 堆与连续读写", verbose)
    psram_tier, psram_total = _check_psram(rep, exp)

    _section("3. 分区表与 VFS", verbose)
    vfs_total, vfs_part_size = _check_partitions_and_vfs(rep, flash_size)

    _section("4. GPIO19 / GPIO20 安全释放检查", verbose)
    i2c_ok, i2c_devs = _check_gpio19_20_safe(rep)

    _section("5. GPIO45~48 输入中断与双哨兵防踩踏", verbose)
    _check_extended_gpio_irq(rep)

    _section("6. 4路硬件 PCNT 与生命周期", verbose)
    _check_pcnt(rep)

    _section("7. 核心运行时模块", verbose)
    _check_core_modules(rep)

    _section("8. Bluetooth 深度校验", verbose)
    ble_ok = _check_bluetooth(rep, allow_nb)

    _section("9. LVGL 8.3 契约与扩展探测", verbose)
    _check_lvgl_and_display(rep)
    _check_optional_modules(rep)

    elapsed = _elapsed_ms(t_start)
    ok = (rep.counts["FAIL"] == 0)

    if verbose:
        print("\n" + "=" * 64)
        print("验收汇总 | 耗时: %d ms | PASS=%d FAIL=%d WARN=%d INFO=%d SKIP=%d" % (
            elapsed,
            rep.counts["PASS"], rep.counts["FAIL"], rep.counts["WARN"],
            rep.counts["INFO"], rep.counts["SKIP"],
        ))
        print("结论: %s" % ("通过 (OK)" if ok else "未通过 (存在 FAIL 项)"))
        print("=" * 64)

    summary = {
        "ok": ok,
        "elapsed_ms": elapsed,
        "counts": rep.counts,
        "psram_tier": psram_tier,
        "psram_total": psram_total,
        "flash_size": flash_size,
        "vfs_total": vfs_total,
        "vfs_part_size": vfs_part_size,
        "i2c_ok": i2c_ok,
        "i2c_devs": i2c_devs,
        "ble_ok": ble_ok,
        "sys_info": sys_info,
        "results": rep.results,
    }
    if do_json:
        print("__FW_VERIFY_JSON__:" + json.dumps(summary))
    return summary


if __name__ == "__main__" and RUN_ON_LOAD and not globals().get("_FW_DISABLE_AUTO_RUN"):
    run_tests()
