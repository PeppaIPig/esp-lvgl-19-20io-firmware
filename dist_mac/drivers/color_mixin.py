# -*- coding: utf-8 -*-
"""
color_mixin.py —— ESP32-S3 机器人 TCS34725 颜色识别 Mixin
封装白平衡校准、颜色判定 (is_color / get_color_name)、HSV 参数获取及 RGB 联动
"""

import time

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

    def initColorSensor(self, sda=None, scl=None, led_pin=None):
        """
        初始化 TCS34725 颜色传感器
        若未指定 SDA/SCL，优先复用已初始化的 I2C 总线，或使用默认引脚 (SDA=20, SCL=19)
        """
        if hasattr(self, '_ensure'):
            self._ensure()
        if not hasattr(self, '_color_inited'):
            self._init_color_state()

        if color_sensor is None:
            print("[ColorSensor] color_sensor 驱动未就绪")
            return False

        # 确定 I2C 实例
        i2c_obj = None

        # 1. 如果用户明确传入了引脚
        if sda is not None and scl is not None and I2C is not None and Pin is not None:
            try:
                i2c_obj = I2C(0, scl=Pin(int(scl)), sda=Pin(int(sda)), freq=400000)
            except Exception as e:
                print("[ColorSensor] 创建指定 I2C 失败:", e)

        # 2. 尝试复用主控已有 I2C (例如 MPU 已建立在 20, 19 总线上)
        # 2. 检查现有机器人实例是否已有可用的 I2C 句柄 (如 OLED 或 MPU 已探测并建立的通道)
        if i2c_obj is None:
            if hasattr(self, 'i2c') and self.i2c is not None:
                i2c_obj = self.i2c
            elif hasattr(self, 'mpu') and self.mpu is not None and hasattr(self.mpu, 'i2c'):
                i2c_obj = self.mpu.i2c
            elif hasattr(self, '_i2c') and self._i2c is not None:
                i2c_obj = self._i2c

        # 3. 若已有 I2C 句柄，优先在现有总线上扫描
        if i2c_obj is not None:
            try:
                if 0x29 in i2c_obj.scan():
                    self._color_i2c = i2c_obj
                    self._color_led_pin = led_pin
                    ok = color_sensor.tcs34725_init(self._color_i2c, led_pin=led_pin)
                    self._color_inited = ok
                    if ok:
                        print("[ColorSensor] TCS34725 初始化成功")
                    return ok
            except Exception:
                pass

        # 4. 自动探测引脚 (统一与 MPU 陀螺仪一致：首选 SDA=20, SCL=19；备选 SDA=19, SCL=20)
        found_i2c = None
        if I2C is not None and Pin is not None:
            pin_pairs = []
            if sda is not None and scl is not None:
                pin_pairs = [(int(sda), int(scl)), (int(scl), int(sda))]
            else:
                pin_pairs = [(20, 19), (19, 20)]

            for cand_sda, cand_scl in pin_pairs:
                try:
                    cand_i2c = I2C(0, scl=Pin(cand_scl), sda=Pin(cand_sda), freq=400000)
                    devs = cand_i2c.scan()
                    if 0x29 in devs:
                        found_i2c = cand_i2c
                        break
                except Exception:
                    pass

        if found_i2c is None:
            return False

        self._color_i2c = found_i2c
        self._color_led_pin = led_pin

        try:
            ok = color_sensor.tcs34725_init(self._color_i2c, led_pin=led_pin)
            self._color_inited = ok
            if ok:
                print("[ColorSensor] TCS34725 初始化成功")
            return ok
        except Exception as e:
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
    sync_color_to_rgb = syncColorToRGB
