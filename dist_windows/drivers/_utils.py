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
