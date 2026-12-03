# -*- coding: utf-8 -*-
"""
peripherals.py —— 板载基础人机交互外设驱动库 (WS2812 RGB彩灯 / 三按键状态机 / 无源蜂鸣器)
========================================================================================
【硬件定义与引脚说明】：
  1. WS2812 RGB彩灯：单总线数据驱动，引脚为 GPIO 48。
     - 支持常用预设颜色：红、绿、蓝、黄、青、品红、紫、白，以及自定义 RGB(0~255)；
     - 内置 celebrate() 动作完成欢呼闪烁灯效。
  2. 板载三按键 (KEY1 / KEY2 / KEY3)：
     - 引脚映射：KEY1 -> GPIO 35, KEY2 -> GPIO 36, KEY3 -> GPIO 37
     - 接法：外部硬件上拉 / 内部 PULL_UP，按下接 GND 为低电平 (0)；
     - 状态机支持：按下瞬态检测 (is_down)、任意键检测 (is_any_down 防撞急停)、单击/双击/长按事件轮询 (poll_event)。
  3. 板载无源蜂鸣器：
     - 引脚映射：GPIO 14
     - 驱动方式：PWM 方波输出，默认频率 3000Hz~4000Hz，支持音调/节拍鸣叫。
========================================================================================
"""

import time
from _utils import _now, _elapsed, _clamp

try:
    from machine import Pin, PWM
    _HAS_MACHINE = True
except ImportError:
    _HAS_MACHINE = False

from config import (
    RGB_PIN, KEY1_PIN, KEY2_PIN, KEY3_PIN, KEY4_PIN, KEY5_PIN,
    KEY_ACTIVE_LEVEL, BUZZER_PIN
)


# ============================================================================
# 一、WS2812 NeoPixel 板载 RGB 彩灯驱动
# ============================================================================
class StatusRGB(object):
    """板载 WS2812 NeoPixel RGB 彩灯驱动类 (GPIO 48)"""

    def __init__(self, pin_num=RGB_PIN):
        self.pin_num = pin_num
        self.np = None
        self.last_color = (0, 0, 0)
        self.last_preset = "off"
        self.init(pin_num)

    def init(self, pin_num=None):
        """初始化或重设 WS2812 引脚"""
        if pin_num is not None:
            self.pin_num = int(pin_num)
        if self.pin_num is not None and _HAS_MACHINE:
            try:
                import neopixel
                self.np = neopixel.NeoPixel(Pin(self.pin_num), 1)
                self.off()
            except Exception as e:
                print("[StatusRGB] 初始化异常:", e)
                self.np = None

    def set_pin(self, pin_num):
        """允许用户动态修改 WS2812 RGB 引脚"""
        self.init(pin_num)

    def set_color(self, r, g, b, brightness=None):
        """设置 RGB 颜色数值 (0~255)，可选指定亮度 (0~100 或 0~255)"""
        r = float(max(0, min(255, r)))
        g = float(max(0, min(255, g)))
        b = float(max(0, min(255, b)))
        if brightness is not None:
            br = float(brightness)
            ratio = (br / 100.0) if br <= 100 else (br / 255.0)
            ratio = max(0.0, min(1.0, ratio))
            r *= ratio
            g *= ratio
            b *= ratio
        r = int(r)
        g = int(g)
        b = int(b)
        self.last_color = (r, g, b)
        if self.np:
            try:
                self.np[0] = (r, g, b)
                self.np.write()
            except Exception:
                pass

    def off(self):
        """熄灭彩灯"""
        self.last_preset = "off"
        self.set_color(0, 0, 0)

    def red(self, brightness=55):
        """红色指示 (常用于急停、报警、离线)"""
        self.set_color(brightness, 0, 0)

    def green(self, brightness=45):
        """绿色指示 (常用于直行、就绪、运行正常)"""
        self.set_color(0, brightness, 0)

    def blue(self, brightness=45):
        """蓝色指示 (常用于蓝牙/WiFi连接、就绪待命)"""
        self.set_color(0, 0, brightness)

    def yellow(self):
        """黄色指示 (常用于警告、减速缓冲)"""
        self.set_color(45, 35, 0)

    def cyan(self):
        """青色指示 (常用于横移、倒车、特殊动作)"""
        self.set_color(0, 40, 40)

    def magenta(self):
        """品红指示"""
        self.set_color(45, 0, 45)

    def purple(self):
        """紫色指示 (常用于定角旋转、姿态校准)"""
        self.set_color(30, 0, 50)

    def white(self, brightness=40):
        """白色指示"""
        self.set_color(brightness, brightness, brightness)

    def set_preset(self, color_name):
        """按预设颜色名设置 RGB（支持中文与英文）"""
        name = str(color_name).strip().lower()
        self.last_preset = name
        mapping = {
            '红色': self.red, 'red': self.red,
            '绿色': self.green, 'green': self.green,
            '蓝色': self.blue, 'blue': self.blue,
            '黄色': self.yellow, 'yellow': self.yellow,
            '青色': self.cyan, 'cyan': self.cyan,
            '品红': self.magenta, 'magenta': self.magenta,
            '紫色': self.purple, 'purple': self.purple,
            '白色': self.white, 'white': self.white,
            '灭': self.off, '熄灭': self.off, 'off': self.off, 'black': self.off
        }
        func = mapping.get(name, self.off)
        func()

    def celebrate(self):
        """彩色欢呼跑马闪烁灯效 (常用于闭环回到原点、寻线到达终点)"""
        for _ in range(3):
            self.green()
            time.sleep_ms(120)
            self.cyan()
            time.sleep_ms(120)
            self.yellow()
            time.sleep_ms(120)
        self.green()


# ============================================================================
# 二、板载三按键状态机检测管理 (支持单击、双击、长按与防撞刹车)
# ============================================================================
class KeyManager(object):
    """板载按键状态机类 (标准 3 键 IO35/36/37；迷宫扩展 5 键 KEY1~KEY5 = IO35/36/37/38/39)"""

    _DEFAULT_KEY_PINS = {1: KEY1_PIN, 2: KEY2_PIN, 3: KEY3_PIN, 4: KEY4_PIN, 5: KEY5_PIN}

    def __init__(self, key_pins=(KEY1_PIN, KEY2_PIN, KEY3_PIN), active_level=KEY_ACTIVE_LEVEL):
        self.active_level = active_level
        self.pins = {}
        self.set_pins(key_pins=key_pins, active_level=active_level)

    def set_pins(self, k1=None, k2=None, k3=None, k4=None, k5=None, key_pins=None, active_level=None):
        """允许用户自定义按键引脚及触发电平 (支持 KEY1~KEY5)"""
        if active_level is not None:
            self.active_level = int(active_level)

        if key_pins is not None:
            self.pins = {}
            for idx, p in enumerate(key_pins, start=1):
                self._bind_pin(idx, p)
        else:
            for idx, p in enumerate((k1, k2, k3, k4, k5), start=1):
                if p is not None:
                    self._bind_pin(idx, p)

    def _bind_pin(self, idx, pin_num):
        if _HAS_MACHINE and pin_num is not None:
            try:
                self.pins[int(idx)] = Pin(int(pin_num), Pin.IN, Pin.PULL_UP)
            except Exception:
                self.pins[int(idx)] = None
        else:
            self.pins[int(idx)] = None

    def _ensure_key_bound(self, key_id):
        k = int(key_id)
        if k not in self.pins and k in self._DEFAULT_KEY_PINS:
            self._bind_pin(k, self._DEFAULT_KEY_PINS[k])
        return self.pins.get(k)

    def is_down(self, key_id):
        """
        检测指定按键当前是否处于按下状态
        参数 key_id: 整数 1~5，对应 KEY1~KEY5 (IO35/36/37/38/39)
        返回: True (按下) 或 False (未按下)
        """
        p = self._ensure_key_bound(key_id)
        if p is None or not _HAS_MACHINE:
            return False
        try:
            return p.value() == self.active_level
        except Exception:
            return False

    def is_any_down(self):
        """
        检测当前已配置的按键中是否有任意按键被按下 (常用于紧急打断、急停保护)
        返回: True 或 False
        """
        for k in sorted(self.pins.keys()):
            if self.is_down(k):
                return True
        return False

    def wait_press(self, key_id=1, timeout_ms=None):
        """
        阻塞等待指定按键 (默认 KEY1) 或任意按键被按下并释放
        参数:
          key_id: 1~5 或 "KEY1"~"KEY5", 若为 None 或 0 则等待任意已绑定按键
          timeout_ms: 最大超时时间 (毫秒)，None 表示无限等待
        返回: True (成功按下), False (超时退出)
        """
        if isinstance(key_id, str):
            k_upper = key_id.upper()
            if '5' in k_upper: key_id = 5
            elif '4' in k_upper: key_id = 4
            elif '3' in k_upper: key_id = 3
            elif '2' in k_upper: key_id = 2
            elif '1' in k_upper: key_id = 1
            else: key_id = None
        if key_id is not None and key_id != 0:
            self._ensure_key_bound(key_id)
        t0 = time.ticks_ms()
        while True:
            pressed = self.is_any_down() if (key_id is None or key_id == 0) else self.is_down(key_id)
            if pressed:
                # 消除抖动并等待释放
                time.sleep_ms(20)
                while (self.is_any_down() if (key_id is None or key_id == 0) else self.is_down(key_id)):
                    time.sleep_ms(10)
                return True
            if timeout_ms is not None and time.ticks_diff(time.ticks_ms(), t0) >= timeout_ms:
                return False
            time.sleep_ms(10)

    def poll_event(self):
        """
        轮询按键事件 (带消抖、双击检测与长按识别，支持 KEY1~KEY5)
        返回: None (无事件) 或元组 (event_type, key_id)
          - event_type: "single"(单击), "double"(双击), "long"(长按)
          - key_id: 已配置的按键编号 (1~5)
        """
        for k in sorted(self.pins.keys()):
            if self.is_down(k):
                t_p = time.ticks_ms()
                is_long = False
                while self.is_down(k):
                    if time.ticks_diff(time.ticks_ms(), t_p) > 1000:
                        is_long = True
                        while self.is_down(k):
                            time.sleep_ms(15)
                        break
                    time.sleep_ms(10)

                if is_long:
                    return ("long", k)

                t_rel = time.ticks_ms()
                double_clicked = False
                while time.ticks_diff(time.ticks_ms(), t_rel) < 280:
                    if self.is_down(k):
                        t_p2 = time.ticks_ms()
                        while self.is_down(k) and time.ticks_diff(time.ticks_ms(), t_p2) < 800:
                            time.sleep_ms(10)
                        double_clicked = True
                        break
                    time.sleep_ms(10)

                return ("double", k) if double_clicked else ("single", k)

        return None


# ============================================================================
# 三、板载蜂鸣器驱动
# ============================================================================
class Buzzer(object):
    """板载无源蜂鸣器驱动类 (GPIO 14)"""

    def __init__(self, pin_num=BUZZER_PIN):
        self.pin_num = pin_num

    def set_pin(self, pin_num):
        """允许用户自定义蜂鸣器引脚"""
        self.pin_num = int(pin_num) if pin_num is not None else None

    def beep(self, freq=3000, duration_ms=50):
        """蜂鸣发声一段指定时间"""
        if not _HAS_MACHINE or self.pin_num is None:
            return
        # 优先使用硬件 PWM
        try:
            p = PWM(Pin(self.pin_num), freq=freq, duty=512)
            time.sleep_ms(duration_ms)
            p.deinit()
            return
        except Exception:
            pass

        # 若硬件 PWM 通道被 4 路电机占满 (ESP32-S3 限 8 通道)，使用精准微秒方波保底输出
        try:
            p = Pin(self.pin_num, Pin.OUT)
            freq = max(100, min(10000, int(freq)))
            half_us = 500000 // freq
            cycles = int(freq * duration_ms / 1000)
            for _ in range(cycles):
                p.value(1)
                time.sleep_us(half_us)
                p.value(0)
                time.sleep_us(half_us)
        except Exception:
            pass

    def tone(self, freq, duration_ms=100):
        """播放单音"""
        self.beep(freq, duration_ms)

    def play_tone(self, freq=131, duration_ms=200, count=1, interval_ms=50):
        """
        播放指定频率与时长的音调，支持循环鸣叫与音符名称解析
        参数:
          freq: 频率数值 (Hz) 或音名字符串 (如 'C3 (131Hz) Do'、'131'、'C4' 等)
          duration_ms: 每次发声时长 (毫秒)
          count: 循环次数 (默认1次)
          interval_ms: 循环发声间隔时间 (毫秒)
        """
        if isinstance(freq, str):
            import re
            m = re.search(r'(\d+)', freq)
            if m:
                freq = int(m.group(1))
            else:
                tones = {
                    'C3': 131, 'D3': 147, 'E3': 165, 'F3': 175, 'G3': 196, 'A3': 220, 'B3': 247,
                    'C4': 262, 'D4': 294, 'E4': 330, 'F4': 349, 'G4': 392, 'A4': 440, 'B4': 494,
                    'C5': 523, 'D5': 587, 'E5': 659, 'F5': 698, 'G5': 784, 'A5': 880, 'B5': 988
                }
                for k, v in tones.items():
                    if k in freq.upper():
                        freq = v
                        break
                else:
                    freq = 131
        freq = int(freq)
        count = max(1, int(count))
        duration_ms = max(10, int(duration_ms))
        interval_ms = max(0, int(interval_ms))

        for i in range(count):
            self.beep(freq=freq, duration_ms=duration_ms)
            if i < count - 1 and interval_ms > 0:
                time.sleep_ms(interval_ms)

    def success(self):
        """成功提示音效 (双音阶快速上升)"""
        self.beep(2400, 40)
        time.sleep_ms(20)
        self.beep(3600, 60)

    def alert(self):
        """警报/脱线提示音效"""
        for _ in range(2):
            self.beep(1200, 80)
            time.sleep_ms(40)
