# -*- coding: utf-8 -*-
"""
ring_mixin.py —— WS2812B 圆形 RGB 灯环功能 Mixin
========================================================================
面向圆形排列的可编程 RGB 灯环（默认 16 颗灯珠，引脚 GPIO 21 / 5 可配）：
  - 支持零点灯号偏移与顺/逆时针方向配置
  - 全环颜色、单灯、扇区范围、圆周角度(0~360°)、方向半环(前/后/左/右)
  - 环形进度光柱 (可联动 TOF 距离或电量)、非阻塞旋转雷达与阻塞动态特效
"""

try:
    from ws2812b import WS2812B
except ImportError:
    WS2812B = None

from config import DRV8837_RING_PIN, DRV8837_RING_LEDS


class RingMixin(object):
    """WS2812B 圆形 RGB 灯环控制 Mixin"""

    def _init_ring_state(self):
        self._ring = None
        self._ring_pin = DRV8837_RING_PIN
        self._ring_num_leds = DRV8837_RING_LEDS
        self._ring_pin_active = None
        self._ring_leds_active = 0
        self._ring_brightness_pct = 50

    def _ensure_ring(self):
        if self._ring is None:
            self.init_ring(
                pin=getattr(self, '_ring_pin', DRV8837_RING_PIN),
                num_leds=getattr(self, '_ring_num_leds', DRV8837_RING_LEDS),
                brightness=getattr(self, '_ring_brightness_pct', 50),
            )
        return self._ring

    def init_ring(self, pin=DRV8837_RING_PIN, num_leds=DRV8837_RING_LEDS, brightness=50, offset=0, clockwise=True):
        """
        初始化圆形 WS2812B RGB 灯环
        :param pin: 信号引脚 (如 21 或 5)
        :param num_leds: 灯珠数量 (默认 16)
        :param brightness: 全局亮度百分比 (0 ~ 100%)
        :param offset: 0°(12点钟方向) 对应的物理灯号偏移
        :param clockwise: 逻辑灯号增长方向 (True=顺时针, False=逆时针)
        """
        if hasattr(self, '_ensure'):
            self._ensure()
        if not hasattr(self, '_ring'):
            self._init_ring_state()
        if WS2812B is None:
            print("[RingRGB] ws2812b 驱动未就绪")
            return False

        self._ring_pin = int(pin)
        self._ring_num_leds = max(1, int(num_leds))
        br_pct = max(0.0, min(100.0, float(brightness)))
        self._ring_brightness_pct = br_pct
        self._ring = WS2812B(
            pin=self._ring_pin,
            num_leds=self._ring_num_leds,
            brightness=br_pct / 100.0,
            offset=int(offset),
            clockwise=bool(clockwise),
        )
        self._ring.clear()
        self._ring.show()
        self._ring_pin_active = self._ring_pin
        self._ring_leds_active = self._ring_num_leds
        if hasattr(self, '_sync_boot_cfg'):
            self._sync_boot_cfg()
        return True

    def ring_set_brightness(self, brightness=50):
        """设置圆形灯环亮度 (0 ~ 100%)"""
        ring = self._ensure_ring()
        if ring is None:
            return
        br_pct = max(0.0, min(100.0, float(brightness)))
        self._ring_brightness_pct = br_pct
        ring.set_brightness(br_pct / 100.0)
        ring.show()

    def ring_clear(self):
        """熄灭圆形灯环全部灯珠"""
        ring = self._ensure_ring()
        if ring is None:
            return
        ring.clear()
        ring.show()

    def ring_fill(self, color):
        """全环填充颜色（支持预设颜色名、十六进制或 (r,g,b)）"""
        ring = self._ensure_ring()
        if ring is None:
            return
        ring.fill(color)
        ring.show()

    def ring_fill_rgb(self, r, g, b):
        """全环填充自定义 RGB 颜色"""
        self.ring_fill((int(r), int(g), int(b)))

    def ring_set_pixel(self, index, r, g, b, clear_others=False):
        """点亮圆形灯环上第 index 颗灯珠"""
        ring = self._ensure_ring()
        if ring is None:
            return
        ring.set_ring_pixel(int(index), (int(r), int(g), int(b)), clear_others=bool(clear_others), show=True)

    def ring_set_sector(self, start_idx, end_idx, r, g, b, clear_others=False):
        """点亮圆形灯环扇区 (start_idx -> end_idx，支持跨 0 点环绕)"""
        ring = self._ensure_ring()
        if ring is None:
            return
        ring.set_sector(int(start_idx), int(end_idx), (int(r), int(g), int(b)), clear_others=bool(clear_others), show=True)

    def ring_set_angle(self, angle_deg, r, g, b, width=1, clear_others=True):
        """按圆周角度 (0~360°, 0°=正前方) 点亮 width 颗灯珠"""
        ring = self._ensure_ring()
        if ring is None:
            return
        ring.set_angle(float(angle_deg), (int(r), int(g), int(b)), width=int(width), clear_others=bool(clear_others), show=True)

    def ring_set_half(self, side='front', color='white', clear_others=True):
        """按方向点亮半环: 'front'/'back'/'left'/'right'/'all'"""
        ring = self._ensure_ring()
        if ring is None:
            return
        ring.set_half(side=side, color=color, clear_others=bool(clear_others), show=True)

    def ring_bar_meter(self, value, max_value, auto_color=True, r=0, g=255, b=0):
        """圆形灯环进度光柱（auto_color=True 时绿->黄->红渐变）"""
        ring = self._ensure_ring()
        if ring is None:
            return
        col = None if auto_color else (int(r), int(g), int(b))
        ring.bar_meter(float(value), float(max_value), color=col)

    def ring_effect(self, effect='rainbow_cycle', r=0, g=255, b=0, wait_ms=25, iterations=1):
        """播放灯环动态特效: rainbow_cycle / rainbow / color_wipe / breathe / theater_chase"""
        ring = self._ensure_ring()
        if ring is None:
            return
        eff = str(effect).strip().lower()
        col = (int(r), int(g), int(b))
        w = max(0, int(wait_ms))
        it = max(1, int(iterations))
        if eff in ('rainbow_cycle', '环形彩虹'):
            ring.rainbow_cycle(wait_ms=w, iterations=it)
        elif eff in ('rainbow', '全环彩虹'):
            ring.rainbow(wait_ms=w, iterations=it)
        elif eff in ('color_wipe', '流水填充'):
            ring.color_wipe(col, wait_ms=w)
        elif eff in ('breathe', '呼吸灯'):
            for _ in range(it):
                ring.breathe(col, steps=30, wait_ms=w)
        elif eff in ('theater_chase', '跑马灯'):
            ring.theater_chase(col, wait_ms=w, iterations=it)

    def ring_spinner_step(self, r=0, g=180, b=255, tail_len=4):
        """非阻塞单步旋转雷达/彗星灯效"""
        ring = self._ensure_ring()
        if ring is None:
            return
        ring.spinner_step((int(r), int(g), int(b)), tail_len=int(tail_len))

    def ring_rainbow_step(self, step=4):
        """非阻塞单步环形彩虹流动"""
        ring = self._ensure_ring()
        if ring is None:
            return
        ring.rainbow_step(step=int(step))

    # 驼峰别名兼容
    initRing = init_ring
    ringSetBrightness = ring_set_brightness
    ringClear = ring_clear
    ringFill = ring_fill
    ringFillRGB = ring_fill_rgb
    ringSetPixel = ring_set_pixel
    ringSetSector = ring_set_sector
    ringSetAngle = ring_set_angle
    ringSetHalf = ring_set_half
    ringBarMeter = ring_bar_meter
    ringEffect = ring_effect
    ringSpinnerStep = ring_spinner_step
    ringRainbowStep = ring_rainbow_step
