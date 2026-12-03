# -*- coding: utf-8 -*-
"""
_utils.py —— 公共工具函数（共享模块）
====================================================
2026-10-27 从 新单独模块/ 各 Mixin 文件抽取（原 整体文件/esp32s3robot.py 99-122 行，逐字保留），
纯函数、无硬件依赖，供全部模块复用，避免逐文件复制。

用法：from _utils import _clamp, _map, _now, _elapsed, _Obj
"""
import time

# 兼容 CPython 仿真测试环境与 MicroPython 固件
if not hasattr(time, 'ticks_ms'):
    time.ticks_ms = lambda: int(time.time() * 1000)
if not hasattr(time, 'ticks_diff'):
    time.ticks_diff = lambda a, b: a - b
if not hasattr(time, 'sleep_ms'):
    time.sleep_ms = lambda ms: time.sleep(ms / 1000.0)

sleep_ms = time.sleep_ms
ticks_ms = time.ticks_ms
ticks_diff = time.ticks_diff

# 功能：数值限幅到 [lo, hi]
def _clamp(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v

# 功能：数值线性映射（ADC 值域→0~1000 归一化）
def _map(x, in_min, in_max, out_min, out_max):
    if in_max == in_min:
        return out_min
    return (x - in_min) * (out_max - out_min) // (in_max - in_min) + out_min

# 功能：取毫秒级时间戳（ticks_ms）
def _now():
    return time.ticks_ms()

# 功能：计算距 start 已过毫秒数（处理回绕）
def _elapsed(start):
    return time.ticks_diff(time.ticks_ms(), start)

# 功能：角度归一化至 (-180.0, +180.0]
def _wrap_deg(deg):
    while deg > 180.0:
        deg -= 360.0
    while deg <= -180.0:
        deg += 360.0
    return deg

# 说明：通用空对象：属性动态挂载（IMU 数据缓存容器）
class _Obj(object):
    pass


def resolve_i2c_bus(owner=None, bus_id=0, sda=None, scl=None, i2c_cls=None, pin_cls=None, i2c_obj=None, freq=400000):
    """按 (bus_id, sda, scl) 复用已有 I2C 实例或单次创建并缓存，便于后续接入多路通道选通。"""
    if i2c_obj is not None:
        return i2c_obj

    bus_id = int(bus_id)
    sda_pin = int(sda) if sda is not None else None
    scl_pin = int(scl) if scl is not None else None

    if owner is not None and sda_pin is not None and scl_pin is not None:
        buses = getattr(owner, '_i2c_buses', None)
        if isinstance(buses, dict):
            cached = buses.get(bus_id)
            if cached is not None and cached[0] is not None and cached[1] == sda_pin and cached[2] == scl_pin:
                return cached[0]
        main_i2c = getattr(owner, 'i2c', None)
        if (
            main_i2c is not None
            and getattr(owner, '_i2c_id', 0) == bus_id
            and getattr(owner, 'i2c_sda', None) == sda_pin
            and getattr(owner, 'i2c_scl', None) == scl_pin
        ):
            if not isinstance(buses, dict):
                buses = {}
                setattr(owner, '_i2c_buses', buses)
            buses[bus_id] = (main_i2c, sda_pin, scl_pin)
            return main_i2c

    if i2c_cls is None or pin_cls is None or sda_pin is None or scl_pin is None:
        return None

    created = i2c_cls(bus_id, scl=pin_cls(scl_pin), sda=pin_cls(sda_pin), freq=int(freq))
    if owner is not None:
        buses = getattr(owner, '_i2c_buses', None)
        if not isinstance(buses, dict):
            buses = {}
            setattr(owner, '_i2c_buses', buses)
        buses[bus_id] = (created, sda_pin, scl_pin)
    return created


def scan_i2c_addr(i2c_obj, addr):
    """单次扫描 I2C 总线，返回 (已应答地址列表, 目标地址是否存在)。"""
    if i2c_obj is None:
        return [], False
    try:
        devs = list(i2c_obj.scan() or ())
    except Exception:
        return [], False
    return devs, (int(addr) in devs)
