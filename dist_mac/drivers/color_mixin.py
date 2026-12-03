# -*- coding: utf-8 -*-
"""
color_mixin.py —— ESP32-S3 机器人 TCS34725 颜色识别 Mixin
封装白平衡校准、颜色判定 (is_color / get_color_name)、HSV 参数获取及 RGB 联动
"""

import time

from _utils import resolve_i2c_bus, scan_i2c_addr

try:
    from machine import Pin, I2C
except ImportError:
    Pin = None
    I2C = None

try:
    import color_sensor
except ImportError:
    color_sensor = None


class ColorMixin(object):
    """TCS34725 颜色传感器功能 Mixin"""

    def _init_color_state(self):
        self._color_inited = False
        self._color_i2c = None
        self._color_led_pin = None
        self._color_last_result = None

    def initColorSensor(self, sda=None, scl=None, led_pin=None, i2c=None, i2c_id=None):
        """
        初始化 TCS34725 颜色传感器（先单次 scan() 确认 0x29 在线，未检测到则安全跳过）。
        若未指定 SDA/SCL，优先复用已初始化的 I2C 总线，或使用默认引脚 (SDA=20, SCL=19)。
        """
        if hasattr(self, '_ensure'):
            self._ensure()
        if not hasattr(self, '_color_inited'):
            self._init_color_state()

        if color_sensor is None:
            print("[ColorSensor] color_sensor 驱动未就绪，跳过初始化")
            self._color_inited = False
            self._color_i2c = None
            return False

        bus_id = int(i2c_id) if i2c_id is not None else int(getattr(self, '_i2c_id', 0))
        sda_pin = int(sda) if sda is not None else int(getattr(self, 'i2c_sda', 20))
        scl_pin = int(scl) if scl is not None else int(getattr(self, 'i2c_scl', 19))

        try:
            i2c_obj = resolve_i2c_bus(
                self, bus_id, sda_pin, scl_pin,
                i2c_cls=I2C, pin_cls=Pin, i2c_obj=i2c, freq=400000,
            )
        except Exception as e:
            print("[ColorSensor] 创建 I2C%d 失败，跳过初始化:" % bus_id, e)
            self._color_inited = False
            self._color_i2c = None
            return False

        if i2c_obj is None:
            print("[ColorSensor] I2C%d (SDA=%d, SCL=%d) 总线未就绪，跳过初始化" % (bus_id, sda_pin, scl_pin))
            self._color_inited = False
            self._color_i2c = None
            return False

        devs, found = scan_i2c_addr(i2c_obj, 0x29)
        if not found:
            print("[ColorSensor] I2C%d (SDA=%d, SCL=%d) scan=%s 未检测到 0x29，跳过初始化" % (
                bus_id, sda_pin, scl_pin, [hex(d) for d in devs]
            ))
            self._color_inited = False
            self._color_i2c = None
            return False

        self._color_i2c = i2c_obj
        self._color_led_pin = led_pin

        try:
            ok = bool(color_sensor.tcs34725_init(self._color_i2c, led_pin=led_pin))
            self._color_inited = ok
            if ok:
                print("[ColorSensor] TCS34725 初始化成功 (I2C%d SDA=%d SCL=%d)" % (bus_id, sda_pin, scl_pin))
                if led_pin is not None and hasattr(self, '_sync_boot_cfg'):
                    self._sync_boot_cfg()
            else:
                self._color_i2c = None
            return ok
        except Exception as e:
            print("[ColorSensor] 初始化失败，已跳过:", e)
            self._color_inited = False
            self._color_i2c = None
            return False

    def detectColor(self):
        """执行一次检测，返回包含 color_cn, color_en, display_rgb, hsv, raw 的结果字典"""
        if not getattr(self, '_color_inited', False) or self._color_i2c is None:
            return {
                "color_en": "None", "color_cn": "未连接",
                "display_rgb": (0, 0, 0), "hsv": (0.0, 0.0, 0.0),
                "raw": (0, 0, 0, 0)
            }
        try:
            res = color_sensor.detect_color(self._color_i2c)
            self._color_last_result = res
            return res
        except Exception as e:
            now = time.ticks_ms() if hasattr(time, 'ticks_ms') else 0
            last_err = getattr(self, '_last_color_read_err', 0)
            if not hasattr(time, 'ticks_diff') or time.ticks_diff(now, last_err) > 2000:
                print("[ColorSensor] 读取异常:", e)
                self._last_color_read_err = now
            return {
                "color_en": "Unknown", "color_cn": "未知",
                "display_rgb": (0, 0, 0), "hsv": (0.0, 0.0, 0.0),
                "raw": (0, 0, 0, 0)
            }

    def isColor(self, target_color):
        """
        判断当前识别到的颜色是否匹配目标颜色 (支持中文 '红色' 或英文 'Red')
        返回布尔值 True / False
        """
        res = self.detectColor()
        t = str(target_color).strip().lower()
        cn = res.get("color_cn", "").lower()
        en = res.get("color_en", "").lower()
        return t in cn or t in en or cn in t or en in t

    def getColorName(self, lang='cn'):
        """获取当前识别到的颜色名称字符串 (lang='cn' 返回中文，'en' 返回英文)"""
        res = self.detectColor()
        return res.get("color_cn" if lang == 'cn' else "color_en", "未知")

    def getColorParam(self, param='h'):
        """
        获取当前颜色参数数值:
        'h': 色相 (0~360)
        's': 饱和度 (0~1.0)
        'v': 明度 (0~1.0)
        'r': 原始红色分量
        'g': 原始绿色分量
        'b': 原始蓝色分量
        'clear' / 'c': 原始光照分量
        """
        res = self.detectColor()
        p = str(param).strip().lower()
        h, s, v = res.get("hsv", (0.0, 0.0, 0.0))
        r, g, b, c = res.get("raw", (0, 0, 0, 0))
        if p in ('h', 'hue', '色相'):
            return round(h, 1)
        elif p in ('s', 'sat', 'saturation', '饱和度'):
            return round(s, 3)
        elif p in ('v', 'val', 'value', '明度'):
            return round(v, 3)
        elif p in ('r', 'red', '红'):
            return r
        elif p in ('g', 'green', '绿'):
            return g
        elif p in ('b', 'blue', '蓝'):
            return b
        elif p in ('c', 'clear', '亮度', '光强'):
            return c
        return 0

    def calibrateColorWhite(self, samples=10):
        """启动白平衡校准并自动保存校准文件"""
        if not getattr(self, '_color_inited', False) or self._color_i2c is None:
            if not self.initColorSensor():
                return False
        try:
            return color_sensor.calibrate_white(self._color_i2c, samples=samples)
        except Exception as e:
            print("[ColorSensor] 校准失败:", e)
            return False

    def setColorWhiteBalance(self, kr=1.65, kg=1.0, kb=1.35, save=False, save_file="color_calib.json"):
        """手动设置并可选保存 TCS34725 白平衡参数 (color_calib.json)"""
        if color_sensor is None:
            return False
        try:
            color_sensor.set_white_balance(float(kr), float(kg), float(kb), save=bool(save), save_file=save_file)
            return True
        except Exception as e:
            print("[ColorSensor] 设置白平衡失败:", e)
            return False

    def syncColorToRGB(self, brightness=0.2):
        """将当前识别到的颜色同步点亮到车身板载 WS2812 RGB 灯"""
        res = self.detectColor()
        r, g, b = res.get("display_rgb", (0, 0, 0))
        br_pct = int(max(0.0, min(1.0, brightness)) * 100)
        if hasattr(self, 'rgb') and self.rgb is not None:
            self.rgb.set_color(r, g, b, brightness=br_pct)
        elif hasattr(self, 'set_rgb_color'):
            self.set_rgb_color(r, g, b, br_pct)

    # 别名兼容
    init_color_sensor = initColorSensor
    detect_color = detectColor
    is_color = isColor
    get_color_name = getColorName
    get_color_param = getColorParam
    calibrate_color_white = calibrateColorWhite
    set_color_white_balance = setColorWhiteBalance
    sync_color_to_rgb = syncColorToRGB
