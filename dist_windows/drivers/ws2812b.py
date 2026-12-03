"""
MicroPython Driver for WS2812 / WS2812B / NeoPixel Addressable RGB LEDs & Circular Rings
-----------------------------------------------------------------------------------------
Target Platform: ESP32-S3 / ESP32 / ESP8266 / RP2040 / Standard MicroPython
Author: PeppaIPig
License: MIT

Features:
- Seamless support for ESP32-S3 hardware RMT / bitbang NeoPixel output
- Flexible Pin specification (GPIO number int or machine.Pin instance)
- Non-destructive global brightness control (0-255 or 0.0-1.0)
- Predefined color constants & named colors (CN/EN)
- Circular Ring support: offset/direction mapping, sector lighting, angle-based pointer,
  front/back/left/right half-ring indicators, non-blocking radar/spinner & rainbow steps
- Built-in animations: Color Wipe, Rainbow Cycle, Theater Chase, Breathing, Bar Meter
- Automatic mock / fallback support for CPython & unit testing
"""

try:
    import utime as time
except ImportError:
    import time

if not hasattr(time, "sleep_ms"):
    time.sleep_ms = lambda ms: time.sleep(ms / 1000.0)

try:
    import machine
    from machine import Pin
    import neopixel
    _HARDWARE_AVAILABLE = True
except ImportError:
    _HARDWARE_AVAILABLE = False
    machine = None
    Pin = None
    neopixel = None


class _MockNeoPixel:
    """Mock NeoPixel buffer for testing and simulation in standard Python."""
    def __init__(self, pin, n, bpp=3, timing=1):
        self.pin = pin
        self.n = n
        self.bpp = bpp
        self.timing = timing
        self.buffer = [(0, 0, 0)] * n

    def __setitem__(self, index, val):
        self.buffer[index] = val

    def __getitem__(self, index):
        return self.buffer[index]

    def __len__(self):
        return self.n

    def fill(self, color):
        for i in range(self.n):
            self.buffer[i] = color

    def write(self):
        pass


class WS2812B:
    """
    MicroPython WS2812 / WS2812B / NeoPixel LED Controller (supports strips and circular rings).
    """

    BLACK   = (0, 0, 0)
    OFF     = (0, 0, 0)
    WHITE   = (255, 255, 255)
    RED     = (255, 0, 0)
    GREEN   = (0, 255, 0)
    BLUE    = (0, 0, 255)
    YELLOW  = (255, 255, 0)
    CYAN    = (0, 255, 255)
    MAGENTA = (255, 0, 255)
    PURPLE  = (128, 0, 128)
    ORANGE  = (255, 128, 0)
    PINK    = (255, 105, 180)
    GOLD    = (255, 215, 0)

    _COLOR_MAP = {
        "black": (0, 0, 0), "off": (0, 0, 0), "灭": (0, 0, 0), "熄灭": (0, 0, 0), "黑": (0, 0, 0), "黑色": (0, 0, 0),
        "white": (255, 255, 255), "白": (255, 255, 255), "白色": (255, 255, 255),
        "red": (255, 0, 0), "红": (255, 0, 0), "红色": (255, 0, 0),
        "green": (0, 255, 0), "绿": (0, 255, 0), "绿色": (0, 255, 0),
        "blue": (0, 0, 255), "蓝": (0, 0, 255), "蓝色": (0, 0, 255),
        "yellow": (255, 255, 0), "黄": (255, 255, 0), "黄色": (255, 255, 0),
        "cyan": (0, 255, 255), "青": (0, 255, 255), "青色": (0, 255, 255),
        "magenta": (255, 0, 255), "品红": (255, 0, 255),
        "purple": (128, 0, 128), "紫": (128, 0, 128), "紫色": (128, 0, 128),
        "orange": (255, 128, 0), "橙": (255, 128, 0), "橙色": (255, 128, 0),
        "pink": (255, 105, 180), "粉": (255, 105, 180), "粉色": (255, 105, 180),
        "gold": (255, 215, 0), "金": (255, 215, 0), "金色": (255, 215, 0),
    }

    def __init__(self, pin=5, num_leds=16, brightness=255, bpp=3, timing=1, offset=0, clockwise=True):
        self.num_leds = max(1, int(num_leds))
        self.bpp = bpp
        self.timing = timing
        self.offset = int(offset) % self.num_leds
        self.clockwise = bool(clockwise)
        self._spinner_pos = 0
        self._rainbow_pos = 0

        if _HARDWARE_AVAILABLE:
            if isinstance(pin, int):
                self._pin = Pin(pin, Pin.OUT)
            else:
                self._pin = pin
            self._np = neopixel.NeoPixel(self._pin, self.num_leds, bpp=self.bpp, timing=self.timing)
        else:
            self._pin = pin
            self._np = _MockNeoPixel(self._pin, self.num_leds, bpp=self.bpp, timing=self.timing)

        self._raw_buffer = [(0, 0, 0)] * self.num_leds
        self._brightness = 1.0
        self.set_brightness(brightness)

    # -------------------------------------------------------------------------
    # Brightness control
    # -------------------------------------------------------------------------
    @property
    def brightness(self):
        return self._brightness

    @brightness.setter
    def brightness(self, val):
        self.set_brightness(val)

    def set_brightness(self, val):
        if isinstance(val, float):
            scaled = max(0.0, min(1.0, val))
        else:
            scaled = max(0.0, min(1.0, val / 255.0))
        self._brightness = scaled

    def _scale_color(self, color):
        if self._brightness >= 0.999:
            return color
        if self._brightness <= 0.001:
            return (0, 0, 0) if len(color) == 3 else (0, 0, 0, 0)

        b = self._brightness
        if len(color) == 3:
            return (int(color[0] * b), int(color[1] * b), int(color[2] * b))
        elif len(color) == 4:
            return (int(color[0] * b), int(color[1] * b), int(color[2] * b), int(color[3] * b))
        return color

    # -------------------------------------------------------------------------
    # Color conversions & Utilities
    # -------------------------------------------------------------------------
    @classmethod
    def resolve_color(cls, color):
        """Resolve RGB tuple, hex int/string, or CN/EN color name into (r, g, b)."""
        if isinstance(color, (tuple, list)):
            if len(color) >= 3:
                return cls.rgb(color[0], color[1], color[2])
            return cls.BLACK
        if isinstance(color, int):
            return cls.hex(color)
        if isinstance(color, str):
            s = color.strip().lower()
            if s in cls._COLOR_MAP:
                return cls._COLOR_MAP[s]
            if s.startswith("#") or s.startswith("0x"):
                return cls.hex(s)
        return cls.WHITE

    @staticmethod
    def rgb(r, g, b):
        return (
            max(0, min(255, int(r))),
            max(0, min(255, int(g))),
            max(0, min(255, int(b)))
        )

    @staticmethod
    def hex(hex_val):
        if isinstance(hex_val, str):
            hex_val = hex_val.strip().lstrip("#")
            if hex_val.lower().startswith("0x"):
                hex_val = hex_val[2:]
            val = int(hex_val, 16)
        else:
            val = int(hex_val)
        return ((val >> 16) & 0xFF, (val >> 8) & 0xFF, val & 0xFF)

    @staticmethod
    def wheel(pos):
        pos = pos & 255
        if pos < 85:
            return (255 - pos * 3, pos * 3, 0)
        elif pos < 170:
            pos -= 85
            return (0, 255 - pos * 3, pos * 3)
        else:
            pos -= 170
            return (pos * 3, 0, 255 - pos * 3)

    @staticmethod
    def hsv_to_rgb(h, s, v):
        if s == 0.0:
            val = int(v * 255)
            return (val, val, val)

        i = int(h * 6.0)
        f = (h * 6.0) - i
        p = v * (1.0 - s)
        q = v * (1.0 - s * f)
        t = v * (1.0 - s * (1.0 - f))
        i %= 6

        if i == 0:
            r, g, b = v, t, p
        elif i == 1:
            r, g, b = q, v, p
        elif i == 2:
            r, g, b = p, v, t
        elif i == 3:
            r, g, b = p, q, v
        elif i == 4:
            r, g, b = t, p, v
        else:
            r, g, b = v, p, q

        return (int(r * 255), int(g * 255), int(b * 255))

    # -------------------------------------------------------------------------
    # Core Pixel Manipulation
    # -------------------------------------------------------------------------
    def __len__(self):
        return self.num_leds

    def __setitem__(self, index, color):
        self.set_pixel(index, color)

    def __getitem__(self, index):
        return self._raw_buffer[index]

    def set_pixel(self, index, color):
        color = self.resolve_color(color)
        if 0 <= index < self.num_leds:
            self._raw_buffer[index] = color
            self._np[index] = self._scale_color(color)
        else:
            raise IndexError("Pixel index {} out of range (0-{})".format(index, self.num_leds - 1))

    def get_pixel(self, index):
        return self._raw_buffer[index]

    def fill(self, color):
        color = self.resolve_color(color)
        for i in range(self.num_leds):
            self._raw_buffer[i] = color
            self._np[i] = self._scale_color(color)

    def clear(self):
        self.fill(self.BLACK)

    def show(self):
        for i in range(self.num_leds):
            self._np[i] = self._scale_color(self._raw_buffer[i])
        self._np.write()

    # -------------------------------------------------------------------------
    # Circular Ring Helpers (圆形灯环坐标/角度/扇区/非阻塞动画)
    # -------------------------------------------------------------------------
    def set_ring_config(self, offset=0, clockwise=True):
        """配置圆形灯环零点灯号偏移与方向（顺时针/逆时针）。"""
        self.offset = int(offset) % self.num_leds
        self.clockwise = bool(clockwise)

    def _map_ring_index(self, logical_idx):
        step = int(logical_idx) if self.clockwise else -int(logical_idx)
        return (self.offset + step) % self.num_leds

    def set_ring_pixel(self, index, color, clear_others=False, show=True):
        """按逻辑环位置点亮单颗灯珠（自动应用 offset 与方向映射）。"""
        if clear_others:
            self.clear()
        phys = self._map_ring_index(index)
        self.set_pixel(phys, color)
        if show:
            self.show()

    def set_sector(self, start_idx, end_idx, color, clear_others=False, show=True):
        """点亮从 start_idx 到 end_idx 的扇区（支持跨 0 点环绕）。"""
        if clear_others:
            self.clear()
        color = self.resolve_color(color)
        s = int(start_idx) % self.num_leds
        e = int(end_idx) % self.num_leds
        idx = s
        for _ in range(self.num_leds):
            self.set_pixel(self._map_ring_index(idx), color)
            if idx == e:
                break
            idx = (idx + 1) % self.num_leds
        if show:
            self.show()

    def set_angle(self, angle_deg, color, width=1, clear_others=True, show=True):
        """按圆周角度 (0~360°, 0°=正前方12点钟方向) 点亮 width 颗灯珠。"""
        if clear_others:
            self.clear()
        color = self.resolve_color(color)
        norm = (float(angle_deg) % 360.0) / 360.0
        center = int(round(norm * self.num_leds)) % self.num_leds
        w = max(1, min(self.num_leds, int(width)))
        half = w // 2
        for k in range(w):
            pos = (center - half + k) % self.num_leds
            self.set_pixel(self._map_ring_index(pos), color)
        if show:
            self.show()

    def set_half(self, side="front", color=(255, 255, 255), clear_others=True, show=True):
        """
        点亮方向半环（假定 0 号逻辑灯在正前方 12 点钟方向）：
          - front / 前: 前半环
          - back  / 后: 后半环
          - right / 右: 右半环
          - left  / 左: 左半环
          - all   / 全: 全环
        """
        s = str(side).strip().lower()
        n = self.num_leds
        if s in ("all", "全", "全环"):
            self.fill(color)
            if show:
                self.show()
            return

        if clear_others:
            self.clear()
        q = max(1, n // 4)
        half = max(1, n // 2)
        if s in ("front", "前", "前半环"):
            start_i = (n - q) % n
            count = half
        elif s in ("right", "右", "右半环"):
            start_i = 0
            count = half
        elif s in ("back", "后", "后半环"):
            start_i = q % n
            count = half
        elif s in ("left", "左", "左半环"):
            start_i = (n // 2) % n
            count = half
        else:
            start_i = 0
            count = half

        for k in range(count):
            self.set_pixel(self._map_ring_index((start_i + k) % n), color)
        if show:
            self.show()

    def spinner_step(self, color=(0, 180, 255), tail_len=4, bg_color=(0, 0, 0), step=1):
        """非阻塞单帧旋转雷达/彗星拖尾灯效（适合放主循环刷新）。"""
        c = self.resolve_color(color)
        bg = self.resolve_color(bg_color)
        tail = max(1, min(self.num_leds, int(tail_len)))
        self.fill(bg)
        for t in range(tail):
            idx = (self._spinner_pos - t) % self.num_leds
            fade = float(tail - t) / float(tail)
            fade = fade * fade
            col = (int(c[0] * fade), int(c[1] * fade), int(c[2] * fade))
            self.set_pixel(self._map_ring_index(idx), col)
        self.show()
        self._spinner_pos = (self._spinner_pos + int(step)) % self.num_leds

    def rainbow_step(self, step=4):
        """非阻塞单帧环形彩虹流动刷新（适合放主循环）。"""
        for i in range(self.num_leds):
            pixel_index = (int(i * 256 / self.num_leds) + self._rainbow_pos) & 255
            self.set_pixel(self._map_ring_index(i), self.wheel(pixel_index))
        self.show()
        self._rainbow_pos = (self._rainbow_pos + int(step)) & 255

    # -------------------------------------------------------------------------
    # Animation and Effect Routines
    # -------------------------------------------------------------------------
    def color_wipe(self, color, wait_ms=30):
        color = self.resolve_color(color)
        for i in range(self.num_leds):
            self.set_pixel(self._map_ring_index(i), color)
            self.show()
            if wait_ms > 0:
                time.sleep_ms(wait_ms)

    def rainbow(self, wait_ms=20, iterations=1):
        for _ in range(int(iterations)):
            for j in range(256):
                color = self.wheel(j)
                for i in range(self.num_leds):
                    self.set_pixel(i, color)
                self.show()
                if wait_ms > 0:
                    time.sleep_ms(wait_ms)

    def rainbow_cycle(self, wait_ms=20, iterations=1):
        for _ in range(int(iterations)):
            for j in range(256):
                for i in range(self.num_leds):
                    pixel_index = (int(i * 256 / self.num_leds) + j) & 255
                    self.set_pixel(self._map_ring_index(i), self.wheel(pixel_index))
                self.show()
                if wait_ms > 0:
                    time.sleep_ms(wait_ms)

    def theater_chase(self, color, wait_ms=50, iterations=10):
        color = self.resolve_color(color)
        for _ in range(int(iterations)):
            for q in range(3):
                for i in range(0, self.num_leds, 3):
                    if i + q < self.num_leds:
                        self.set_pixel(self._map_ring_index(i + q), color)
                self.show()
                if wait_ms > 0:
                    time.sleep_ms(wait_ms)
                for i in range(0, self.num_leds, 3):
                    if i + q < self.num_leds:
                        self.set_pixel(self._map_ring_index(i + q), self.BLACK)

    def breathe(self, color, steps=40, wait_ms=25):
        color = self.resolve_color(color)
        saved_brightness = self._brightness
        for s in range(steps + 1):
            factor = (s / float(steps)) ** 2
            self._brightness = saved_brightness * factor
            self.fill(color)
            self.show()
            if wait_ms > 0:
                time.sleep_ms(wait_ms)
        for s in range(steps, -1, -1):
            factor = (s / float(steps)) ** 2
            self._brightness = saved_brightness * factor
            self.fill(color)
            self.show()
            if wait_ms > 0:
                time.sleep_ms(wait_ms)
        self._brightness = saved_brightness

    def bar_meter(self, value, max_value, color=None, empty_color=(0, 0, 0)):
        empty_c = self.resolve_color(empty_color)
        active_c = self.resolve_color(color) if color is not None else None
        if max_value <= 0:
            lit_count = 0
        else:
            ratio = max(0.0, min(1.0, float(value) / float(max_value)))
            lit_count = int(round(ratio * self.num_leds))

        for i in range(self.num_leds):
            phys = self._map_ring_index(i)
            if i < lit_count:
                if active_c is not None:
                    pixel_col = active_c
                else:
                    wheel_val = max(0, min(85, int(85 - (i / float(max(1, self.num_leds - 1))) * 85)))
                    pixel_col = self.wheel(wheel_val)
                self.set_pixel(phys, pixel_col)
            else:
                self.set_pixel(phys, empty_c)
        self.show()


NeoPixelStrip = WS2812B
NeoPixel = WS2812B
