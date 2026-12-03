# -*- coding: utf-8 -*-
"""
boot.py —— ESP32-S3 智能小车上电/复位安全初始化（保守智能版）
========================================================================
在每次冷启动、硬件复位或软复位时于 main.py 之前最优先执行，耗时 < 20ms：
  1. 熄灭板载 WS2812 RGB（GPIO 48），防止单总线毛刺随机亮灯；
  2. 将蜂鸣器引脚（GPIO 14）拉低静默；
  3. 对无冲突电机控制脚（GPIO 4, 5, 6, 10, 11, 15, 16, 17）强制输出低电平 0，
     覆盖 AT8236 (M1/M3/M4) 与 DRV8837 (L/R 00 滑行停机)，杜绝上电/报错复位后疯转；
  4. 按运行期自动生成的 boot_cfg.json 保守识别硬件构型：
     - 未生成配置时（出厂默认 safe）：仅对复用脚 GPIO 3/8 启用弱下拉，不强拉 I2C(1/2/8/9) 与灰度/灯环(21)；
     - AT8236 模式：额外拉低配置的电机引脚（含 M2 的 GPIO 3/8）；
     - DRV8837 模式：保持 I2C0(1/2) 与 I2C1(8/9) 高阻，不对抗外部上拉；
     - 若显式配置过圆形灯环 (ring_pin/ring_leds) 或补光灯 (color_led_pin)，同步一并熄灭。
"""

import gc

try:
    import ujson as json
except ImportError:
    import json

try:
    from machine import Pin, PWM
    _HAS_MACHINE = True
except ImportError:
    Pin = None
    PWM = None
    _HAS_MACHINE = False

try:
    import neopixel
except ImportError:
    neopixel = None

BOOT_CFG_FILE = "boot_cfg.json"
ONBOARD_RGB_PIN = 48
BUZZER_PIN = 14
SAFE_MOTOR_PINS = (4, 5, 6, 10, 11, 15, 16, 17)
AT8236_MOTOR_PINS = (10, 11, 8, 3, 15, 16, 4, 5)
DRV8837_MOTOR_PINS = (5, 6, 16, 17)
SHARED_PULLDOWN_PINS = (3, 8)


def _load_boot_cfg(cfg_path=BOOT_CFG_FILE):
    try:
        with open(cfg_path, "r") as f:
            data = json.load(f)
        if isinstance(data, dict):
            return data
    except Exception:
        pass
    return {}


def _safe_pin_low(pin_num, pin_cls=None, pwm_cls=None):
    p_cls = pin_cls or Pin
    w_cls = pwm_cls if pwm_cls is not None else PWM
    if p_cls is None or pin_num is None:
        return
    pin_id = int(pin_num)
    if w_cls is not None:
        try:
            w = w_cls(p_cls(pin_id))
            w.deinit()
        except Exception:
            pass
    try:
        p = p_cls(pin_id, p_cls.OUT)
        p.value(0)
    except Exception:
        pass


def _safe_pin_pulldown(pin_num, pin_cls=None):
    p_cls = pin_cls or Pin
    if p_cls is None or pin_num is None:
        return
    try:
        pd = getattr(p_cls, "PULL_DOWN", None)
        if pd is not None:
            p_cls(int(pin_num), p_cls.IN, pd)
        else:
            p_cls(int(pin_num), p_cls.IN)
    except Exception:
        pass


def _clear_neopixel(pin_num, count=1, pin_cls=None, np_mod=None):
    p_cls = pin_cls or Pin
    np_lib = np_mod or neopixel
    if p_cls is None or np_lib is None or pin_num is None or int(count) <= 0:
        return
    try:
        n = int(count)
        np = np_lib.NeoPixel(p_cls(int(pin_num)), n)
        for i in range(n):
            np[i] = (0, 0, 0)
        np.write()
    except Exception:
        pass


def run_boot(cfg_path=BOOT_CFG_FILE, pin_cls=None, pwm_cls=None, np_mod=None):
    """执行上电安全初始化：熄灭灯光、静默蜂鸣器、清零安全电机引脚。"""
    p_cls = pin_cls or Pin
    if p_cls is None:
        return False

    cfg = _load_boot_cfg(cfg_path)
    chip = str(cfg.get("driver_chip", "safe")).strip().lower()

    # 1. 板载 WS2812 RGB 熄灭 (GPIO 48)
    rgb_pin = cfg.get("rgb_pin", ONBOARD_RGB_PIN)
    if rgb_pin is not None:
        _clear_neopixel(rgb_pin, 1, pin_cls=p_cls, np_mod=np_mod)

    # 2. 蜂鸣器强制静默 (GPIO 14)
    buz_pin = cfg.get("buzzer_pin", BUZZER_PIN)
    if buz_pin is not None:
        _safe_pin_low(buz_pin, pin_cls=p_cls, pwm_cls=pwm_cls)

    # 3. 无冲突电机引脚立即强制归零 (00 滑行 / PWM=0)
    pulled_low = set()
    for p in SAFE_MOTOR_PINS:
        _safe_pin_low(p, pin_cls=p_cls, pwm_cls=pwm_cls)
        pulled_low.add(p)

    # 4. 按配置保守处理复用脚与实际使用到的电机引脚
    custom_motors = cfg.get("motor_pins")
    if chip == "at8236":
        pins = custom_motors if isinstance(custom_motors, (list, tuple)) and custom_motors else AT8236_MOTOR_PINS
        for p in pins:
            if p is not None and int(p) not in pulled_low:
                _safe_pin_low(int(p), pin_cls=p_cls, pwm_cls=pwm_cls)
                pulled_low.add(int(p))
    elif chip == "drv8837":
        pins = custom_motors if isinstance(custom_motors, (list, tuple)) and custom_motors else DRV8837_MOTOR_PINS
        for p in pins:
            if p is not None and int(p) not in pulled_low:
                _safe_pin_low(int(p), pin_cls=p_cls, pwm_cls=pwm_cls)
                pulled_low.add(int(p))
    else:
        for p in SHARED_PULLDOWN_PINS:
            if p not in pulled_low:
                _safe_pin_pulldown(p, pin_cls=p_cls)

    # 5. 仅在已显式配置过圆形灯环或补光灯时才熄灭对应引脚，避免误触寻迹输入脚
    ring_pin = cfg.get("ring_pin")
    ring_leds = cfg.get("ring_leds", 0)
    if ring_pin is not None and int(ring_leds or 0) > 0:
        _clear_neopixel(int(ring_pin), int(ring_leds), pin_cls=p_cls, np_mod=np_mod)

    color_led_pin = cfg.get("color_led_pin")
    if color_led_pin is not None:
        _safe_pin_low(int(color_led_pin), pin_cls=p_cls, pwm_cls=pwm_cls)

    gc.collect()
    return True


if _HAS_MACHINE:
    try:
        run_boot()
    except Exception:
        pass
