# -*- coding: utf-8 -*-
"""
ui.py —— ESP32-S3 OLED (SSD1306 128x64) 完整 UI 系统单文件版本
==============================================================
适配 Mixly 3.0 单文件依赖自动拷贝机制，兼容所有 'from ui.xxx import yyy' 导入。
"""
import sys

_cur_mod = sys.modules[__name__]
sys.modules['ui'] = _cur_mod
for _sub in ['display', 'icons', 'gfx', 'sound', 'state', 'page', 'pages', 'boot', 'keys', 'app']:
    setattr(_cur_mod, _sub, _cur_mod)
    sys.modules['ui.' + _sub] = _cur_mod


# =============== SECTION: display.py ===============
"""
display.py —— SSD1306 128x64 + LVGL 8.3 单色显示驱动
=====================================================
固件实测（ESP32-S3 / LVGL 8.3.7 / lv_micropython）：
  - lv.color_t.__SIZE__ == 4   -> LV_COLOR_DEPTH = 32（ARGB8888）
  - flush_cb 的 color_p 是 Blob，必须 color_p.__dereference__(n) 取 memoryview
  - 每帧必须调用 drv.flush_ready()，否则 LVGL 卡死
  - 绘制缓冲按 4 字节/像素分配，不足会越界并重启

做法：LVGL 渲染成 32 位色，这里逐像素阈值化成 1bpp 页缓冲（8 页 x 128 字节）；
脏页范围先攒着，一帧结束再一次性发给屏幕（每页单独发的话事务开销能吃 60ms）。
翻页动画不经过 LVGL：直接拿两屏 1bpp 快照按字节切片拼中间帧，一帧就是一次 I2C。
"""

try:
    import lvgl as lv
except ImportError:
    lv = None
try:
    from machine import I2C, Pin
except ImportError:
    I2C = None
    Pin = None
try:
    from _utils import resolve_i2c_bus, scan_i2c_addr
except ImportError:
    resolve_i2c_bus = None
    scan_i2c_addr = None
import time
import gc

W, H = 128, 64
PAGES = H // 8
ADDR = 0x3C

# ---- SSD1306 初始化命令 ----
# 注意：最后发送 0xAE（关闭显示），清空 GDDRAM 之后再显式开启 0xAF，彻底杜绝开机随机雪花乱码
_INIT = (
    0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40,
    0x8D, 0x14, 0x20, 0x00, 0xA1, 0xC8, 0xDA, 0x12,
    0x81, 0xCF, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0x2E, 0xAE,
)


class Display(object):
    @staticmethod
    def probe(sda=20, scl=19, freq=400000, addr=ADDR, i2c=None, owner=None, i2c_id=0):
        """单次 scan() 检测 OLED (0x3C) 是否在线；不反接引脚试探。"""
        sda_pin = 20 if sda is None else int(sda)
        scl_pin = 19 if scl is None else int(scl)
        bus_id = int(i2c_id)
        try:
            if resolve_i2c_bus is not None:
                i2c_obj = resolve_i2c_bus(
                    owner, bus_id, sda_pin, scl_pin,
                    i2c_cls=I2C, pin_cls=Pin, i2c_obj=i2c, freq=freq,
                )
            else:
                i2c_obj = i2c if i2c is not None else (
                    I2C(bus_id, sda=Pin(sda_pin), scl=Pin(scl_pin), freq=freq) if I2C and Pin else None
                )
        except Exception as e:
            print("[OLED] 创建 I2C%d 失败，跳过初始化:" % bus_id, e)
            return None, False

        if i2c_obj is None:
            print("[OLED] I2C%d (SDA=%d, SCL=%d) 总线未就绪，跳过初始化" % (bus_id, sda_pin, scl_pin))
            return None, False

        if scan_i2c_addr is not None:
            devs, found = scan_i2c_addr(i2c_obj, addr)
        else:
            try:
                devs = list(i2c_obj.scan() or ())
            except Exception:
                devs = []
            found = int(addr) in devs

        if not found:
            print("[OLED] I2C%d (SDA=%d, SCL=%d) scan=%s 未检测到 0x%02X，跳过初始化" % (
                bus_id, sda_pin, scl_pin, [hex(d) for d in devs], int(addr)
            ))
            return i2c_obj, False
        return i2c_obj, True

    def __init__(self, sda=20, scl=19, freq=400000, addr=ADDR, buf_rows=32, i2c=None, _prechecked=False):
        self.addr = addr
        sda = 20 if sda is None else int(sda)
        scl = 19 if scl is None else int(scl)
        self.sda, self.scl = sda, scl
        self.available = False
        self.frames = bytearray(W * PAGES)      # SSD1306 页格式影子缓冲
        self.last_ms = time.ticks_ms()
        self.flush_count = 0
        self.d0 = PAGES        # 本帧脏页范围（延迟到帧末一次性推）
        self.d1 = -1
        self.t_lv = 0          # 上一帧 LVGL 渲染耗时（us）
        self.t_flush = 0       # 上一帧 转 1bpp + I2C 耗时（us）
        self.t_bus = 0         # 其中 I2C 传输耗时（us）
        self.px = 0            # 上一帧转换的像素数
        self.trace = False     # 调试：记录一帧里的脏矩形
        self.areas = []
        self.body_locked = False  # 详情页模式下锁定 Page 2..7，防止 LVGL 污染原生点阵字库

        if _prechecked and i2c is not None:
            self.i2c = i2c
        else:
            i2c_obj, ok = Display.probe(sda=sda, scl=scl, freq=freq, addr=addr, i2c=i2c)
            self.i2c = i2c_obj
            if not ok:
                return

        if lv is None:
            print("[OLED] lvgl 模块不可用，跳过初始化")
            return

        self.available = True
        self.i2c.writeto(self.addr, b'\x00' + bytes(_INIT))
        self.clear()
        self.cmd(0xAF)         # 清空全黑后再开启显示，零乱码开机

        lv.init()

        # 绘制缓冲：4 字节/像素（本固件 32 位色）
        # 开机时模块刚导入完、堆很碎，16KB 连续内存可能分配不出来 -> 降档重试
        gc.collect()
        self.buf = None
        self.buf_px = 0
        for rows in (buf_rows, 16, 8):
            try:
                self.buf = bytearray(W * rows * 4)
                self.buf_px = W * rows
                break
            except MemoryError:
                gc.collect()
        if self.buf is None:
            raise MemoryError("no room for lvgl draw buffer")
        self.db = lv.disp_draw_buf_t()
        self.db.init(self.buf, None, self.buf_px)

        self.drv = lv.disp_drv_t()
        self.drv.init()
        self.drv.draw_buf = self.db
        self.drv.flush_cb = self._flush
        self.drv.hor_res = W
        self.drv.ver_res = H
        self.drv.register()

        # 不要调 lv.theme_mono_init(0, 1)：这个固件里它要 3 个参数，传 NULL disp
        # 会直接 LoadProhibited 硬崩（try/except 拦不住）。所有控件都自己设了样式。

        scr = lv.scr_act()
        scr.set_style_bg_color(lv.color_black(), 0)
        scr.set_style_bg_opa(lv.OPA.COVER, 0)
        scr.set_style_border_width(0, 0)
        scr.set_style_pad_all(0, 0)
        # 屏幕默认可滚动：滚动条呼吸动画会一直把底部几行 + 大片区域弄脏，
        # 导致每帧都刷一大块。关掉。
        scr.clear_flag(lv.obj.FLAG.SCROLLABLE)
        try:
            scr.set_scrollbar_mode(lv.SCROLLBAR_MODE.OFF)
        except Exception:
            pass

    # ---- 低层 ----
    def cmd(self, *args):
        if not getattr(self, 'available', True) or self.i2c is None:
            return
        self.i2c.writeto(self.addr, b'\x00' + bytes(args))

    def contrast(self, val):
        self.cmd(0x81, max(0, min(255, int(val))))

    def flip(self, inverted=True):
        """180 度屏幕显示方向翻转（应对正装/倒装接线）"""
        if inverted:
            self.cmd(0xA0, 0xC0)
        else:
            self.cmd(0xA1, 0xC8)

    def clear(self):
        for i in range(len(self.frames)):
            self.frames[i] = 0
        if not getattr(self, 'available', True) or self.i2c is None:
            return
        self.cmd(0x21, 0, W - 1, 0x22, 0, PAGES - 1)
        self.i2c.writeto(self.addr, b'\x40' + self.frames)

    def _push(self, p0, p1, fb):
        """一次事务发命令、一次事务发数据：每页单独发的话 8 页要 16 次 I2C，
        在这个板子上光事务开销就 50ms+，动画根本跑不动。"""
        if not getattr(self, 'available', True) or self.i2c is None:
            return
        try:
            self.i2c.writeto(self.addr, b'\x00\x21\x00\x7f\x22' + bytes((p0, p1)))
            self.i2c.writeto(self.addr, b'\x40' + fb[p0 * W:(p1 + 1) * W])
        except Exception:
            pass

    def _flush(self, drv, area, color_p):
        t0 = time.ticks_us()
        x1, y1, x2, y2 = area.x1, area.y1, area.x2, area.y2
        if x1 < 0:
            x1 = 0
        if y1 < 0:
            y1 = 0
        if x2 >= W:
            x2 = W - 1
        if y2 >= H:
            y2 = H - 1

        if self.body_locked:
            if y1 >= 14:
                drv.flush_ready()
                return
            if y2 >= 14:
                y2 = 13

        w = x2 - x1 + 1
        h = y2 - y1 + 1
        if w <= 0 or h <= 0:
            drv.flush_ready()
            return

        mv = color_p.__dereference__(w * h * 4)   # ARGB8888
        fb = self.frames
        o = 0
        for row in range(h):
            y = y1 + row
            i = (y >> 3) * W + x1
            mask = 1 << (y & 7)
            nmask = 255 ^ mask
            for col in range(w):
                if mv[o + 1] > 48:                # 用绿通道当亮度阈值
                    fb[i] |= mask
                else:
                    fb[i] &= nmask
                o += 4
                i += 1

        # 不在这里推 I2C：一次重绘会调很多次 flush（每个脏矩形一次），
        # 每个都单独发事务的话光开销就 60ms+。先把脏页范围记下来，帧末一起推。
        ta = time.ticks_us()
        p0 = y1 >> 3
        p1 = y2 >> 3
        if p0 < self.d0:
            self.d0 = p0
        if p1 > self.d1:
            self.d1 = p1

        self.flush_count += 1
        self.px += w * h
        if self.trace and len(self.areas) < 8:
            self.areas.append((x1, y1, x2, y2))
        self.t_flush += time.ticks_diff(time.ticks_us(), t0)
        drv.flush_ready()

    # ---- 常用 ----
    def _flush_dirty(self):
        if self.d1 < self.d0:
            return
        p0 = self.d0
        p1 = self.d1
        self.d0 = PAGES
        self.d1 = -1
        ta = time.ticks_us()
        self._push(p0, p1, self.frames)
        self.t_bus += time.ticks_diff(time.ticks_us(), ta)

    def tick(self, ms=None):
        """推一帧：必须先推进 LVGL 的内部 tick，否则定时器只跑一次"""
        if not getattr(self, 'available', True) or lv is None:
            return
        now = time.ticks_ms()
        if ms is None:
            ms = time.ticks_diff(now, self.last_ms)
            if ms <= 0:
                ms = 1
        self.last_ms = now
        lv.tick_inc(ms)
        t0 = time.ticks_us()
        self.t_flush = 0
        self.t_bus = 0
        self.px = 0
        self.areas = []
        lv.timer_handler()
        self.t_lv = time.ticks_diff(time.ticks_us(), t0) - self.t_flush
        self._flush_dirty()

    # ---- 截图式翻页 ----
    # 每帧用 LVGL 重绘一次要 150ms+（这个固件的解释器很慢，1bpp 转换按像素走），
    # 根本做不到动画。所以翻页改成：先把新旧两屏都画成 1bpp 快照（每屏 1KB），
    # 中间帧只用字节切片拼，I2C 一次推一整屏 —— 一帧 ~12ms，翻页就很顺了。
    def capture(self):
        return bytes(self.frames)

    def refresh_now(self):
        """同步把脏区全部画完（不等定时器）"""
        if not getattr(self, 'available', True) or lv is None:
            return
        lv.tick_inc(20)
        lv.timer_handler()
        try:
            lv.refr_now(None)
            lv.timer_handler()
        except Exception:
            pass
        self._flush_dirty()

    def push(self, buf):
        self.frames[:] = buf
        self.d0 = PAGES
        self.d1 = -1
        self._push(0, PAGES - 1, buf)

    def body_push(self, p0=2, p1=PAGES - 1):
        """把手画好的 frames 直接推上去（动画帧用）：一次事务、不等 LVGL"""
        self.d0 = PAGES
        self.d1 = -1
        self._push(p0, p1, self.frames)

    def slide(self, a, b, d=1, steps=8, hold=0):
        """a 旧屏、b 新屏，d>0 新屏从右侧滑入，d<0 从左侧滑入

        优化：非线性减速停靠 + 只推送变化的 Page 2..7（顶部状态栏保持不动），
        在 800kHz 下每帧仅需 ~9.8ms，8 步约 90ms 顺滑就位。
        """
        if not getattr(self, 'available', True):
            return
        out = bytearray(self.frames)
        out[0:2 * W] = b[0:2 * W]      # 顶部状态栏（前 16 行）直接就位
        for s in range(1, steps + 1):
            u = s / float(steps)
            ease = 1.0 - (1.0 - u) * (1.0 - u)
            dx = int(W * ease + 0.5)
            if dx > W:
                dx = W
            for p in range(2, PAGES):
                base = p * W
                if d > 0:
                    out[base:base + W] = a[base + dx:base + W] + b[base:base + dx]
                else:
                    out[base:base + W] = b[base:base + dx] + a[base:base + W - dx]
            self.frames[:] = out
            self.body_push(2, PAGES - 1)
            if hold:
                time.sleep_ms(hold)

    def screen(self):
        return lv.scr_act()

    def ascii_lines(self):
        """逐行输出 ASCII，避免一次分配 4KB 连续内存"""
        buf = bytearray(W // 2)
        for y in range(H):
            base = (y >> 3) * W
            mask = 1 << (y & 7)
            i = 0
            for x in range(0, W, 2):
                n = 0
                if self.frames[base + x] & mask:
                    n += 1
                if self.frames[base + x + 1] & mask:
                    n += 1
                buf[i] = 35 if n == 2 else (43 if n == 1 else 46)
                i += 1
            yield bytes(buf).decode()

    def ascii(self):
        return '\n'.join(self.ascii_lines())


# =============== SECTION: icons.py ===============
"""
icons.py —— 32x32 网格矢量图标（全部用矩形拼，不依赖字体符号）
==============================================================
每个图标在 30x30 的设计网格里描述成一串矩形：
    (x, y, w, h, 是否实心, 圆角)
运行时按目标尺寸等比缩放，所以同一个图标既能画在 18px 的边上，
也能画在 30px 的中间，切换时尺寸连续变化就是"轮播"的放大缩小效果。

    图标     含义
    dash     仪表盘（外框 + 进度条 + 指针）
    drive    方向盘
    imu      姿态波形
    color    颜色传感器镜头
    motor    四个电机
    tune     三条滑杆
    set      齿轮 / 设置
"""

try:
    import lvgl as lv
except ImportError:
    lv = None

GRID = 30

ICONS = {
    "dash": (
        (1, 4, 28, 22, 0, 3),
        (4, 20, 22, 4, 1, 0),
        (21, 8, 3, 10, 1, 0),
    ),
    "drive": (
        (1, 1, 28, 28, 0, 14),
        (11, 11, 8, 8, 1, 4),
        (13, 4, 4, 7, 1, 0),
        (13, 20, 4, 6, 1, 0),
        (4, 13, 8, 4, 1, 0),
        (20, 13, 6, 4, 1, 0),
    ),
    "imu": (
        (1, 17, 4, 7, 1, 0),
        (7, 11, 4, 13, 1, 0),
        (13, 3, 4, 21, 1, 0),
        (19, 11, 4, 13, 1, 0),
        (25, 17, 4, 7, 1, 0),
    ),
    "color": (
        (3, 3, 24, 24, 0, 12),
        (12, 12, 6, 6, 1, 3),
        (21, 2, 6, 6, 1, 3),
    ),
    "motor": (
        (2, 2, 12, 12, 0, 1),
        (16, 2, 12, 12, 0, 1),
        (2, 16, 12, 12, 0, 1),
        (16, 16, 12, 12, 1, 1),
    ),
    "ble": (
        (13, 3, 4, 24, 1, 0),        # 中心天线立柱
        (7, 9, 3, 12, 1, 1),         # 内左信号波
        (20, 9, 3, 12, 1, 1),        # 内右信号波
        (2, 5, 3, 20, 1, 1),         # 外左信号波
        (25, 5, 3, 20, 1, 1),        # 外右信号波
    ),
    "user": (
        (3, 2, 24, 26, 0, 2),        # 外框代码卡片
        (7, 7, 16, 2, 1, 0),         # 代码行 1
        (7, 13, 16, 2, 1, 0),        # 代码行 2
        (7, 19, 10, 2, 1, 0),        # 代码行 3
    ),
    "tune": (
        (2, 4, 26, 2, 1, 0),
        (8, 1, 4, 8, 1, 1),
        (2, 14, 26, 2, 1, 0),
        (19, 11, 4, 8, 1, 1),
        (2, 24, 26, 2, 1, 0),
        (13, 21, 4, 8, 1, 1),
    ),
    "set": (
        (7, 7, 16, 16, 0, 3),
        (12, 0, 6, 7, 1, 1),
        (12, 23, 6, 7, 1, 1),
        (0, 12, 7, 6, 1, 1),
        (23, 12, 7, 6, 1, 1),
        (12, 12, 6, 6, 1, 3),
    ),
}

# 菜单停驻时的微动帧序列（轻微灵动跳动/转动）
ANIM_ICONS = {
    "dash": (
        ICONS["dash"],
        ((1, 4, 28, 22, 0, 3), (4, 20, 22, 4, 1, 0), (22, 7, 3, 11, 1, 0)),
        ICONS["dash"],
        ((1, 4, 28, 22, 0, 3), (4, 20, 22, 4, 1, 0), (20, 10, 3, 8, 1, 0)),
    ),
    "drive": (
        ICONS["drive"],
        (
            (1, 1, 28, 28, 0, 14),
            (11, 11, 8, 8, 1, 4),
            (10, 4, 4, 7, 1, 0),
            (16, 20, 4, 6, 1, 0),
            (4, 15, 8, 4, 1, 0),
            (20, 11, 6, 4, 1, 0),
        ),
        ICONS["drive"],
        (
            (1, 1, 28, 28, 0, 14),
            (11, 11, 8, 8, 1, 4),
            (16, 4, 4, 7, 1, 0),
            (10, 20, 4, 6, 1, 0),
            (4, 11, 8, 4, 1, 0),
            (20, 15, 6, 4, 1, 0),
        ),
    ),
    "imu": (
        ICONS["imu"],
        ((1, 14, 4, 10, 1, 0), (7, 8, 4, 16, 1, 0), (13, 5, 4, 19, 1, 0), (19, 13, 4, 11, 1, 0), (25, 19, 4, 5, 1, 0)),
        ICONS["imu"],
        ((1, 19, 4, 5, 1, 0), (7, 13, 4, 11, 1, 0), (13, 5, 4, 19, 1, 0), (19, 8, 4, 16, 1, 0), (25, 14, 4, 10, 1, 0)),
    ),
    "color": (
        ICONS["color"],
        ((3, 3, 24, 24, 0, 12), (11, 11, 8, 8, 1, 4), (21, 2, 6, 6, 1, 3)),
        ICONS["color"],
        ((3, 3, 24, 24, 0, 12), (13, 13, 4, 4, 1, 2), (21, 2, 6, 6, 1, 3)),
    ),
    "motor": (
        ((2, 2, 12, 12, 0, 1), (16, 2, 12, 12, 0, 1), (2, 16, 12, 12, 0, 1), (16, 16, 12, 12, 1, 1)),
        ((2, 2, 12, 12, 0, 1), (16, 2, 12, 12, 0, 1), (2, 16, 12, 12, 1, 1), (16, 16, 12, 12, 0, 1)),
        ((2, 2, 12, 12, 1, 1), (16, 2, 12, 12, 0, 1), (2, 16, 12, 12, 0, 1), (16, 16, 12, 12, 0, 1)),
        ((2, 2, 12, 12, 0, 1), (16, 2, 12, 12, 1, 1), (2, 16, 12, 12, 0, 1), (16, 16, 12, 12, 0, 1)),
    ),
    "tune": (
        ICONS["tune"],
        ((2, 4, 26, 2, 1, 0), (11, 1, 4, 8, 1, 1), (2, 14, 26, 2, 1, 0), (16, 11, 4, 8, 1, 1), (2, 24, 26, 2, 1, 0), (15, 21, 4, 8, 1, 1)),
        ICONS["tune"],
        ((2, 4, 26, 2, 1, 0), (5, 1, 4, 8, 1, 1), (2, 14, 26, 2, 1, 0), (21, 11, 4, 8, 1, 1), (2, 24, 26, 2, 1, 0), (11, 21, 4, 8, 1, 1)),
    ),
    "set": (
        ICONS["set"],
        ((7, 7, 16, 16, 0, 3), (3, 3, 6, 6, 1, 1), (21, 3, 6, 6, 1, 1), (3, 21, 6, 6, 1, 1), (21, 21, 6, 6, 1, 1), (12, 12, 6, 6, 1, 3)),
    ),
    "ble": (
        ICONS["ble"],
        (
            (13, 3, 4, 24, 1, 0),
            (7, 9, 3, 12, 1, 1),
            (20, 9, 3, 12, 1, 1),
        ),
        ICONS["ble"],
    ),
    "user": (
        ICONS["user"],
        (
            (3, 2, 24, 26, 0, 2),
            (7, 7, 16, 2, 1, 0),
            (7, 13, 12, 2, 1, 0),
            (7, 19, 14, 2, 1, 0),
        ),
        ICONS["user"],
    ),
}



def _icon_rect(parent, filled):
    o = lv.obj(parent)
    o.set_style_pad_all(0, 0)
    o.set_style_bg_color(lv.color_white(), 0)
    o.set_style_bg_opa(lv.OPA.COVER if filled else lv.OPA.TRANSP, 0)
    o.set_style_border_width(0 if filled else 1, 0)
    o.set_style_border_color(lv.color_white(), 0)
    o.set_style_radius(0, 0)
    o.clear_flag(lv.obj.FLAG.SCROLLABLE)
    o.clear_flag(lv.obj.FLAG.CLICKABLE)
    return o


class Icon(object):
    """一个图标实例：place(x, y, size) 缩放定位，供轮播动画逐帧调用"""

    def __init__(self, parent, kind):
        self.spec = ICONS[kind]
        self.size = -1
        self.box = lv.obj(parent)
        self.box.set_pos(0, 0)
        self.box.set_size(GRID, GRID)
        self.box.set_style_bg_opa(lv.OPA.TRANSP, 0)
        self.box.set_style_border_width(0, 0)
        self.box.set_style_pad_all(0, 0)
        self.box.clear_flag(lv.obj.FLAG.SCROLLABLE)
        self.box.clear_flag(lv.obj.FLAG.CLICKABLE)
        self.objs = []
        for (rx, ry, rw, rh, f, r) in self.spec:
            self.objs.append(_icon_rect(self.box, f))
        self.place(0, 0, 18)
        self.hide()

    def place(self, x, y, size):
        if size < 6:
            size = 6
        x = int(x)
        y = int(y)
        size = int(size)
        self.box.set_pos(x, y)
        if size == self.size:
            return
        self.box.set_size(size, size)
        self.size = size
        k = size / float(GRID)
        for (rx, ry, rw, rh, f, r), o in zip(self.spec, self.objs):
            o.set_pos(int(rx * k + 0.5), int(ry * k + 0.5))
            o.set_size(max(1, int(rw * k + 0.5)), max(1, int(rh * k + 0.5)))
            o.set_style_radius(int(r * k + 0.5), 0)

    def show(self):
        self.box.clear_flag(lv.obj.FLAG.HIDDEN)

    def hide(self):
        self.box.add_flag(lv.obj.FLAG.HIDDEN)


# =============== SECTION: gfx.py ===============
"""
gfx.py —— 直接往 1bpp 屏幕缓冲里画东西（动画专用，绕过 LVGL）
=============================================================
为什么不用 LVGL 画动画帧：这块板子上"重绘 -> 32 位色 -> 逐像素转 1bpp"一帧要
100ms 量级（转换 12us/像素），缩放动画根本跑不动。图标全是矩形和圆拼的，
直接按同样的几何光栅化进 page 格式的缓冲，一个图标不到 1ms，一帧只剩一次 I2C。

缓冲格式与 SSD1306 一致：frames[page*128 + x]，第 k 位 = 第 page*8+k 行，最高位是每字节最左列。
"""

W = 128
H = 64
PAGES = 8


def px(fb, x, y):
    if 0 <= x < W and 0 <= y < H:
        fb[(y >> 3) * W + x] |= 1 << (y & 7)


def hline(fb, x0, x1, y):
    """第 y 行 [x0, x1] 全部置位

    SSD1306 的字节是"一列 8 行"，所以横向的一行只能是每列点一个位，
    一个字节最多负责一个像素——没有按字节批量写的机会。
    """
    if y < 0 or y >= H:
        return
    if x0 < 0:
        x0 = 0
    if x1 > W - 1:
        x1 = W - 1
    if x1 < x0:
        return
    k = (y >> 3) * W
    m = 1 << (y & 7)
    for x in range(x0, x1 + 1):
        fb[k + x] |= m


def vline(fb, x, y0, y1):
    if x < 0 or x >= W:
        return
    if y0 < 0:
        y0 = 0
    if y1 > H - 1:
        y1 = H - 1
    for y in range(y0, y1 + 1):
        fb[(y >> 3) * W + x] |= 1 << (y & 7)


def rect(fb, x, y, w, h, filled):
    if w <= 0 or h <= 0:
        return
    if filled:
        for yy in range(y, y + h):
            hline(fb, x, x + w - 1, yy)
    else:
        hline(fb, x, x + w - 1, y)
        if h > 1:
            hline(fb, x, x + w - 1, y + h - 1)
        if h > 2:
            vline(fb, x, y + 1, y + h - 2)
            if w > 1:
                vline(fb, x + w - 1, y + 1, y + h - 2)


def circle(fb, cx, cy, r, filled):
    """扫描线画圆：每行算一次弦长"""
    if r < 1:
        px(fb, cx, cy)
        return
    for dy in range(-r, r + 1):
        dx = int((r * r - dy * dy) ** 0.5)
        if filled:
            hline(fb, cx - dx, cx + dx, cy + dy)
        else:
            px(fb, cx - dx, cy + dy)
            if dx:
                px(fb, cx + dx, cy + dy)


GRID = 30   # 与 ui/icons.py 的设计网格一致


def icon(fb, spec, x, y, size):
    """把 icons.py 里的矩形规格按 size 等比缩放画到缓冲上（缩放算法与 Icon.place 一致）"""
    k = size / float(GRID)
    x = int(x)
    y = int(y)
    for (rx, ry, rw, rh, f, r) in spec:
        ix = x + int(rx * k + 0.5)
        iy = y + int(ry * k + 0.5)
        iw = int(rw * k + 0.5)
        ih = int(rh * k + 0.5)
        if iw < 1:
            iw = 1
        if ih < 1:
            ih = 1
        rad = int(r * k + 0.5)
        if rad >= ((iw if iw < ih else ih) >> 1) and rad > 0:
            circle(fb, ix + iw // 2, iy + ih // 2, (iw if iw > ih else ih) // 2, f)
        else:
            # 半径 1~3 的圆角在这个尺寸下只差几个像素，按直角画，肉眼看不出来
            rect(fb, ix, iy, iw, ih, f)


def clear_rect(fb, x0, y0, w, h):
    """按位掩码清空矩形区域 [x0, y0, w, h]，保留同字节内其它行与区域外的像素"""
    if w <= 0 or h <= 0 or x0 >= W or y0 >= H:
        return
    x0 = max(0, x0)
    x1 = min(W, x0 + w)
    y0 = max(0, y0)
    y1 = min(H - 1, y0 + h - 1)
    p0 = y0 >> 3
    p1 = y1 >> 3
    for p in range(p0, p1 + 1):
        a = (y0 & 7) if p == p0 else 0
        b = (y1 & 7) if p == p1 else 7
        m = ((1 << (b + 1)) - 1) & ~((1 << a) - 1)
        nm = 255 ^ m
        base = p * W
        for x in range(x0, x1):
            fb[base + x] &= nm


def clear_rows(fb, y0, y1):
    """把 [y0, y1] 行清成黑（按位掩码，保住同一字节里的其它行）"""
    p0 = y0 >> 3
    p1 = y1 >> 3
    for p in range(p0, p1 + 1):
        a = (y0 & 7) if p == p0 else 0
        b = (y1 & 7) if p == p1 else 7
        m = ((1 << (b + 1)) - 1) & ~((1 << a) - 1)
        nm = 255 ^ m
        base = p * W
        for i in range(base, base + W):
            fb[i] &= nm


TITLE_W = 76


def clear_card(fb):
    """把卡片活动区域（Page 2..7）完全清空，保留顶部状态栏（Page 0..1）"""
    for p in range(2, 8):
        base = p * W
        for i in range(base, base + W):
            fb[i] = 0


def blit_title(fb, strip, x):
    """把 76 像素宽的标题条贴到 Page 5..7 上的水平位置 x（支持屏幕左右边缘裁剪）"""
    w = TITLE_W
    x0 = 0 if x < 0 else x
    x1 = W if (x + w) > W else (x + w)
    if x1 <= x0:
        return
    src_start = x0 - x
    src_len = x1 - x0
    b5 = 5 * W
    s5 = strip[src_start:src_start + src_len]
    for i in range(src_len):
        fb[b5 + x0 + i] |= (s5[i] & 0x80)
    b6 = 6 * W
    fb[b6 + x0:b6 + x1] = strip[w + src_start:w + src_start + src_len]
    b7 = 7 * W
    s7 = strip[2 * w + src_start:2 * w + src_start + src_len]
    for i in range(src_len):
        fb[b7 + x0 + i] |= (s7[i] & 0x3F)



# =============== SECTION: sound.py ===============
"""
sound.py —— 蜂鸣器按键音与声学反馈
===================================
用于按键点击、选项切换、保存及任务启动的清脆音效提示，无需屏幕弹窗。
硬件 PWM 优先，通道占满时无缝降级到精准微秒方波。
"""

import time

try:
    from machine import Pin, PWM
    _HAS_PIN = True
except Exception:
    _HAS_PIN = False


class Sound(object):
    def __init__(self, pin=14):
        self.pin = pin
        self.enabled = True

    def click(self):
        """按键移动/数值切换清脆短音"""
        if not self.enabled:
            return
        self._beep(2800, 20)

    def ok(self):
        """确认/进入高音"""
        if not self.enabled:
            return
        self._beep(3400, 30)

    def action(self):
        """任务启动/执行双音节上升鸣叫"""
        if not self.enabled:
            return
        self._beep(2400, 25)
        time.sleep_ms(15)
        self._beep(3600, 40)

    def stop(self):
        """急停/停止低音提示"""
        if not self.enabled:
            return
        self._beep(1200, 50)

    def _beep(self, freq, duration_ms):
        if not _HAS_PIN or self.pin is None:
            return
        try:
            p = PWM(Pin(self.pin), freq=freq, duty=512)
            time.sleep_ms(duration_ms)
            p.deinit()
            return
        except Exception:
            pass

        # 降级：微秒方波
        try:
            p = Pin(self.pin, Pin.OUT)
            half_us = int(500000 / freq)
            cycles = int(freq * duration_ms / 1000)
            for _ in range(cycles):
                p.value(1)
                time.sleep_us(half_us)
                p.value(0)
                time.sleep_us(half_us)
        except Exception:
            pass


# =============== SECTION: state.py ===============
"""
state.py —— 全局共享状态（UI 只读，传感器/控制任务写）
=====================================================
UI 绝不在渲染回调里读 I2C，只读这里的快照。
没有接传感器时用 MockSource 产生平滑变化的数据，方便调动画。
"""

import math   # 放在模块级：这个固件里函数内 import 一次要 20 多毫秒


class CarState(object):
    def __init__(self):
        # 仪表盘基础状态
        self.voltage = 7.42         # 电池电压 (V)
        self.vbat = 7.42            # 兼容字段
        self.vbat_pct = 85          # 电池百分比 (0~100)
        self.running = False        # 运行状态
        self.speed = 0              # 实际车速 (0~100%)
        
        # 姿态传感器 (MPU6050)
        self.yaw = 12.8             # 原始偏航角 (-180 ~ +180)
        self.yaw_offset = 12.8      # 零点偏航角（重新定位偏航时更新）
        self.pitch = 0.0
        self.roll = 0.0

        # 颜色识别 (TCS34725)
        self.color = "RED"
        self.color_hex = "#ff5c5c"
        self.rgb = (220, 30, 25)

        # 1. DRIVE 选项
        self.drive_mode = 0         # 0: 开环 (OPEN), 1: 闭环 (CLOSED)
        self.drive_speed = 50       # 设定速度 (10% ~ 100%)
        self.lock_yaw = True        # 航向锁定 (ON / OFF)

        # 2. COLOR 选项
        self.color_target = 0       # 目标颜色索引
        self.color_bright = 128     # 补光灯亮度 (0 ~ 255)

        # 3. USER 选项
        self.user_action = ""       # "LINE_TRACK", "COLOR_TRACK", "MAZE_MAP", "STOP_ALL"

        # 4. SET 选项
        self.contrast = 128         # 屏幕对比度 (0 ~ 255)
        self.buzzer_vol = 0         # 蜂鸣器级别 (0 ~ 12)
        self.version = "v1.0.0"     # 固件版本号

        # Mixly 用户自定义行与诊断
        self.user_lines = ["USER APP READY", "Run via Mixly", "Waiting..."]
        self.mode_confirmed = False
        self.imu_ok = True
        self.color_ok = True
        self.oled_ok = True
        self.err = ""

    def rel_yaw(self):
        """相对零点的偏航角（-180 ~ +180）"""
        d = self.yaw - self.yaw_offset
        while d > 180.0:
            d -= 360.0
        while d < -180.0:
            d += 360.0
        return d

    def snapshot(self):
        return (self.running, self.speed, self.vbat, self.yaw, self.rel_yaw(), self.color)


class MockSource(object):
    """无硬件时产生平滑变化的假数据，用来检查各页面刷新与动画"""

    def __init__(self, state):
        self.s = state
        self.t = 0.0

    def update(self, dt):
        self.t += dt
        s = self.s
        if s.running:
            s.speed = min(100, max(20, int(s.drive_speed + 15 * math.sin(self.t * 1.5))))
        else:
            s.speed = 0

        # 偏航角随机游走/变化
        s.yaw = (s.yaw + dt * (15.0 if s.running else 0.5))
        if s.yaw > 180.0:
            s.yaw -= 360.0
        elif s.yaw < -180.0:
            s.yaw += 360.0

        s.vbat = 7.42 + 0.08 * math.sin(self.t * 0.2)
        s.voltage = s.vbat
        s.vbat_pct = max(0, min(100, int((s.vbat - 6.8) / (8.4 - 6.8) * 100)))

        colors = [
            ("RED", "#ff5c5c", (220, 30, 25)),
            ("GREEN", "#63ffb0", (25, 210, 35)),
            ("BLUE", "#5cb8ff", (30, 45, 220)),
            ("YELLOW", "#ffd479", (220, 200, 25)),
            ("CYAN", "#63ffe6", (30, 220, 220)),
            ("PURPLE", "#c07cff", (190, 80, 255)),
            ("WHITE", "#ffffff", (255, 255, 255)),
        ]
        c_idx = int(self.t * 0.4) % len(colors)
        s.color, s.color_hex, s.rgb = colors[c_idx]


# =============== SECTION: page.py ===============
"""
page.py —— 卡片式页面模型（基于 MicroPython 原生 framebuf 8x8 单色位图字库）
========================================================================
菜单层由 App 统一绘制与管理：
    0 .. 11   顶部状态栏：电池 + 电压（左） / 当前页面名（右）
    12        分隔线
    16 .. 63  Page 2..7：主菜单轮播 / 详情页内容

二级页面直接基于 framebuf 8x8 点阵字库极速渲染，像素级锐利、无反走样模糊、无内存碎片。
"""

try:
    import framebuf
except ImportError:
    framebuf = None
try:
    import lvgl as lv
except ImportError:
    lv = None
from ui.display import W, H

TITLE_X, TITLE_Y, TITLE_W, TITLE_H = 26, 47, 76, 15


class TitleBox(object):
    """标题条：用于主菜单轮播居中标题"""

    def __init__(self, parent):
        self.root = lv.obj(parent)
        self.root.set_pos(TITLE_X, TITLE_Y)
        self.root.set_size(TITLE_W, TITLE_H)
        self.root.set_style_bg_opa(lv.OPA.TRANSP, 0)
        self.root.set_style_border_width(0, 0)
        self.root.set_style_pad_all(0, 0)
        self.root.clear_flag(lv.obj.FLAG.SCROLLABLE)

        self.lbl = lv.label(self.root)
        self.lbl.set_pos(0, 0)
        self.lbl.set_size(TITLE_W, TITLE_H)
        self.lbl.set_style_text_align(lv.TEXT_ALIGN.CENTER, 0)
        self.lbl.set_style_text_color(lv.color_white(), 0)
        self.lbl.set_style_text_font(lv.font_montserrat_14, 0)
        self.lbl.clear_flag(lv.obj.FLAG.SCROLLABLE)

    def set(self, text):
        self.lbl.set_text(text)

    def set_x(self, x):
        self.root.set_x(int(x))

    def show(self):
        self.root.clear_flag(lv.obj.FLAG.HIDDEN)

    def hide(self):
        self.root.add_flag(lv.obj.FLAG.HIDDEN)


class Page(object):
    title = "PAGE"
    icon = "dash"

    def __init__(self, app, idx, total):
        self.app = app
        self.idx = idx
        self.total = total
        self.fb = framebuf.FrameBuffer(self.app.disp.frames, W, H, framebuf.MONO_VLSB)
        self.root = None
        self.build()

    def build(self):
        pass

    def on_enter(self, push=True):
        self.render(push=push)

    def on_exit(self):
        pass

    def on_key(self, ev):
        pass

    def tick(self, now):
        pass

    def render(self, push=True):
        pass


# =============== SECTION: boot.py ===============
"""
boot.py —— 开机动画
===================
小车图标 + 两个转动的轮子（3 帧循环，80ms/帧）+ 底部进度条。
整个动画 1.4 秒；7 个页面在这期间构建（用户看不到那段耗时）。
"""

try:
    import lvgl as lv
except ImportError:
    lv = None
import time
from ui.display import W, H

DURATION_MS = 1300
FRAME_MS = 65


def _splash_rect(parent, x, y, w, h, filled=False, radius=0):
    o = lv.obj(parent)
    o.set_pos(x, y)
    o.set_size(w, h)
    o.set_style_radius(radius, 0)
    o.set_style_border_width(0 if filled else 1, 0)
    o.set_style_border_color(lv.color_white(), 0)
    o.set_style_bg_color(lv.color_white(), 0)
    o.set_style_bg_opa(lv.OPA.COVER if filled else lv.OPA.TRANSP, 0)
    o.set_style_pad_all(0, 0)
    o.clear_flag(lv.obj.FLAG.SCROLLABLE)
    return o


class Splash(object):
    def __init__(self, parent=None):
        self.root = lv.obj(parent or lv.scr_act())
        self.root.set_pos(0, 0)
        self.root.set_size(W, H)
        self.root.set_style_bg_color(lv.color_black(), 0)
        self.root.set_style_bg_opa(lv.OPA.COVER, 0)
        self.root.set_style_border_width(0, 0)
        self.root.set_style_pad_all(0, 0)
        self.root.clear_flag(lv.obj.FLAG.SCROLLABLE)
        self.root.clear_flag(lv.obj.FLAG.CLICKABLE)

        # 小车整体容器（便于做整体颠簸起伏和冲出屏幕）
        self.car = lv.obj(self.root)
        self.car.set_pos(0, 0)
        self.car.set_size(W, 52)
        self.car.set_style_bg_opa(lv.OPA.TRANSP, 0)
        self.car.set_style_border_width(0, 0)
        self.car.set_style_pad_all(0, 0)
        self.car.clear_flag(lv.obj.FLAG.SCROLLABLE)
        self.car.clear_flag(lv.obj.FLAG.CLICKABLE)

        # 车身
        _splash_rect(self.car, 30, 14, 68, 26, radius=3)
        # 车顶/驾驶舱
        _splash_rect(self.car, 44, 6, 40, 9, radius=2)
        # 轮子
        self.wheels = []
        for cx in (42, 86):
            _splash_rect(self.car, cx - 5, 38, 11, 11, radius=5)
            spoke = _splash_rect(self.car, cx, 40, 1, 7, filled=True)
            self.wheels.append((cx, spoke))
        # 进度条
        self.bar = lv.bar(self.root)
        self.bar.set_pos(14, 54)
        self.bar.set_size(100, 5)
        self.bar.set_range(0, 100)
        self.bar.set_value(0, False)
        self.bar.set_style_bg_color(lv.color_black(), 0)
        self.bar.set_style_bg_opa(lv.OPA.COVER, 0)
        self.bar.set_style_border_width(1, 0)
        self.bar.set_style_border_color(lv.color_white(), 0)
        self.bar.set_style_pad_all(1, 0)
        self.bar.set_style_radius(0, 0)
        self.bar.set_style_bg_color(lv.color_white(), lv.PART.INDICATOR)
        self.bar.set_style_radius(0, lv.PART.INDICATOR)

        self.t0 = None
        self.frame = -1
        self.exit_step = 0

    def frame_set(self, i):
        """轮辐 4 帧顺时针平滑转动"""
        if i == self.frame:
            return
        self.frame = i
        for cx, s in self.wheels:
            if i == 0:
                s.set_size(1, 7)
                s.set_pos(cx, 40)
            elif i == 1:
                s.set_size(5, 5)
                s.set_pos(cx - 2, 41)
            elif i == 2:
                s.set_size(7, 1)
                s.set_pos(cx - 3, 43)
            else:
                s.set_size(3, 3)
                s.set_pos(cx - 1, 42)

    def tick(self, now):
        """返回 True 表示动画结束"""
        if self.t0 is None:
            self.t0 = now
            self.frame_set(0)
            return False
        el = time.ticks_diff(now, self.t0)

        # 进度未满时：小车正常行驶，路面颠簸 + 轮子旋转
        if el < DURATION_MS:
            # 轮子旋转
            self.frame_set((el // FRAME_MS) % 4)
            # 细微路面颠簸（每隔 90ms 起伏 1px）
            bounce = 1 if ((el // 90) % 2 == 1) else 0
            self.car.set_y(bounce)
            p = el * 100 // DURATION_MS
            self.bar.set_value(p, False)
            return False

        # 进度达到 100% 后：小车加速向前冲出屏幕
        self.bar.set_value(100, False)
        self.exit_step += 1
        if self.exit_step == 1:
            self.car.set_pos(20, 0)
            return False
        elif self.exit_step == 2:
            self.car.set_pos(55, 0)
            return False
        elif self.exit_step == 3:
            self.car.set_pos(100, 0)
            return False
        return True

    def close(self):
        r = self.root
        self.root = None
        if r is None:
            return
        for name in ("del_async", "del_obj", "delete"):
            f = getattr(r, name, None)
            if f is not None:
                f()
                return



# =============== SECTION: pages.py ===============
"""
pages.py —— 6 大核心功能页（基于原生 framebuf 8x8 单色点阵字库适配 128x64 OLED）
================================================================================
1. DASH  : 仪表盘（综合状态、车速、偏航角、颜色识别、返回）
2. DRIVE : 行驶控制（模式切换、设定速度、航向锁定、返回、保存）
3. IMU   : 姿态传感器（重新定位偏航零点、返回、保存）
4. COLOR : 颜色识别（目标颜色识别、补光亮度、返回、保存）
5. USER  : 用户功能（寻迹、颜色追踪、迷宫地图、全部停止、返回、保存）
6. SET   : 系统设置（屏幕对比度、蜂鸣器音量级别、固件版本、返回、保存）
"""

import time
from ui.page import Page


class ListPage(Page):
    """
    通用二级列表菜单（基于 MicroPython 原生 framebuf 8x8 单色位图字库）：
    - 视窗纵向 48 像素（Page 2..7: y=16..63），容纳 4 行（每行 12 像素）。
    - 选中项反色高亮条（白底黑字），未选中项黑底白字。
    - 右侧 2px 滚动条轨道与位置滑块。
    - 数值右对齐，极速无闪烁渲染（body_push 一次 I2C 约 9ms）。
    """

    def build(self):
        self.selected = 0
        self.top_i = 0
        self.items = []
        self._hint_time = 0
        self._hint_idx = -1
        self._hint_text = ""
        self.init_items()

    def init_items(self):
        pass

    def val_text(self, it, idx):
        if idx == self._hint_idx and self._hint_text:
            return self._hint_text
        t = it.get("type", "")
        if t == "toggle":
            return "ON" if it.get("value") else "OFF"
        elif t == "enum":
            opts = it.get("options", [])
            idx_opt = it.get("value", 0)
            return opts[idx_opt] if idx_opt < len(opts) else ""
        elif t == "value":
            return "%s%s" % (it.get("value", 0), it.get("unit", ""))
        elif t == "info":
            return str(it.get("value", ""))
        elif t == "action":
            return ">"
        elif t in ("back", "save"):
            return ""
        return ""

    def on_enter(self, push=True):
        self.selected = 0
        self.top_i = 0
        self._hint_text = ""
        self._hint_idx = -1
        self.render(push=push)

    def on_exit(self):
        self._hint_text = ""

    def render(self, push=True):
        # 清空列表主体区域（Page 2..7: rows 16..63）
        self.fb.fill_rect(0, 16, 128, 48, 0)
        n = len(self.items)
        if n == 0:
            if push:
                self.app.disp.body_push(2, 7)
            return

        # 维护滚动视窗
        if self.selected < self.top_i:
            self.top_i = self.selected
        elif self.selected >= self.top_i + 4:
            self.top_i = self.selected - 3
        if self.top_i > max(0, n - 4):
            self.top_i = max(0, n - 4)

        # 绘制当前视窗内的 4 行
        for r in range(4):
            idx = self.top_i + r
            if idx >= n:
                break
            it = self.items[idx]
            bar_y = 16 + r * 12
            text_y = bar_y + 2
            is_sel = (idx == self.selected)

            if is_sel:
                self.fb.fill_rect(0, bar_y, 122, 12, 1)
                col = 0
            else:
                col = 1

            name = it.get("name", "")
            val = self.val_text(it, idx)

            self.fb.text(name, 2, text_y, col)
            if val:
                vx = 120 - len(val) * 8
                self.fb.text(val, vx, text_y, col)

        # 超过 4 项时在右侧显示滚动条
        if n > 4:
            self.fb.vline(125, 16, 48, 1)
            thumb_h = max(6, int(48 * 4 / n))
            thumb_y = 16 + int((48 - thumb_h) * self.top_i / (n - 4))
            self.fb.fill_rect(124, thumb_y, 3, thumb_h, 1)

        if push:
            self.app.disp.body_push(2, 7)

    def tick(self, now):
        if self._hint_text and time.ticks_diff(now, self._hint_time) > 600:
            self._hint_text = ""
            self._hint_idx = -1
            self.render(push=True)

    def on_key(self, ev):
        n = len(self.items)
        if n == 0:
            return

        if ev in ("left", "up"):
            if self.selected > 0:
                self.selected -= 1
                if hasattr(self.app, "sound"):
                    self.app.sound.click()
                self.render(push=True)
        elif ev in ("right", "down"):
            if self.selected < n - 1:
                self.selected += 1
                if hasattr(self.app, "sound"):
                    self.app.sound.click()
                self.render(push=True)
        elif ev in ("ok", "enter"):
            it = self.items[self.selected]
            self.activate(it)
        elif ev in ("ok_long", "left_long", "esc", "back"):
            if hasattr(self.app, "sound"):
                self.app.sound.ok()
            self.app.exit_detail()

    def activate(self, it):
        t = it.get("type", "")
        if t == "back":
            if hasattr(self.app, "sound"):
                self.app.sound.ok()
            self.app.exit_detail()
        elif t == "save":
            if hasattr(self.app, "sound"):
                self.app.sound.action()
            if "on_action" in it:
                it["on_action"]()
            self._hint_idx = self.selected
            self._hint_text = "SAVED"
            self._hint_time = time.ticks_ms()
            self.render(push=True)
        elif t == "action":
            if hasattr(self.app, "sound"):
                self.app.sound.action()
            if "on_action" in it:
                it["on_action"]()
            self._hint_idx = self.selected
            self._hint_text = "DONE"
            self._hint_time = time.ticks_ms()
            self.render(push=True)
        elif t == "toggle":
            it["value"] = not it.get("value", False)
            if hasattr(self.app, "sound"):
                self.app.sound.click()
            if "on_change" in it:
                it["on_change"](it["value"])
            self.render(push=True)
        elif t == "enum":
            opts = it.get("options", [])
            if opts:
                it["value"] = (it.get("value", 0) + 1) % len(opts)
            if hasattr(self.app, "sound"):
                self.app.sound.click()
            if "on_change" in it:
                it["on_change"](it["value"])
            self.render(push=True)
        elif t == "value":
            v = it.get("value", 0) + it.get("step", 1)
            if v > it.get("max", 100):
                v = it.get("min", 0)
            it["value"] = v
            if hasattr(self.app, "sound"):
                self.app.sound.click()
            if "on_change" in it:
                it["on_change"](it["value"])
            self.render(push=True)


class DashPage(Page):
    title = "DASH"
    icon = "dash"

    def build(self):
        self._last_state = None

    def on_enter(self, push=True):
        self.render(push=push)

    def on_key(self, ev):
        if ev in ("ok", "enter", "ok_long", "left_long", "esc", "back", "left", "right"):
            if hasattr(self.app, "sound"):
                self.app.sound.ok()
            self.app.exit_detail()

    def render(self, push=True):
        s = self.app.state
        self.fb.fill_rect(0, 16, 128, 48, 0)

        # Row 0: STA & SPD
        sta_str = "STA: RUN" if s.running else "STA: STOP"
        spd_str = "SPD: %3d%%" % int(s.speed)
        self.fb.text(sta_str, 4, 18, 1)
        self.fb.text(spd_str, 68, 18, 1)

        # Row 1: YAW
        ry = s.rel_yaw()
        yaw_str = "YAW: %+6.1f deg" % ry
        self.fb.text(yaw_str, 4, 30, 1)

        # Row 2: CLR & visual box
        clr_str = "CLR: %s" % s.color
        self.fb.text(clr_str, 4, 42, 1)
        self.fb.rect(80, 41, 10, 10, 1)
        if s.running:
            self.fb.fill_rect(82, 43, 6, 6, 1)

        # Row 3: Inverted Back button
        self.fb.fill_rect(0, 52, 128, 12, 1)
        self.fb.text("  [<- Back]  ", 16, 54, 0)

        if push:
            self.app.disp.body_push(2, 7)

    def tick(self, now):
        s = self.app.state
        key = (s.running, int(s.speed), int(s.rel_yaw() * 10), s.color)
        if key != self._last_state:
            self._last_state = key
            self.render(push=True)


class DrivePage(ListPage):
    title = "DRIVE"
    icon = "drive"

    def init_items(self):
        s = self.app.state
        self.items = [
            {
                "name": "MODE",
                "type": "enum",
                "value": s.drive_mode,
                "options": ["OPEN", "CLOSED"],
                "on_change": self._set_mode,
            },
            {
                "name": "SPEED",
                "type": "value",
                "value": s.drive_speed,
                "min": 10,
                "max": 100,
                "step": 10,
                "unit": "%",
                "on_change": self._set_speed,
            },
            {
                "name": "LOCK YAW",
                "type": "toggle",
                "value": s.lock_yaw,
                "on_change": self._set_lock_yaw,
            },
            {
                "name": "<- Back",
                "type": "back",
            },
            {
                "name": "Save",
                "type": "save",
                "on_action": self._save,
            },
        ]

    def _set_mode(self, v):
        self.app.state.drive_mode = v

    def _set_speed(self, v):
        self.app.state.drive_speed = v

    def _set_lock_yaw(self, v):
        self.app.state.lock_yaw = v

    def _save(self):
        s = self.app.state
        self.app.params["drive_mode"] = s.drive_mode
        self.app.params["drive_speed"] = s.drive_speed
        self.app.params["lock_yaw"] = s.lock_yaw


class ImuPage(ListPage):
    title = "IMU"
    icon = "imu"

    def init_items(self):
        self.items = [
            {
                "name": "RE-ZERO YAW",
                "type": "action",
                "on_action": self._rezero,
            },
            {
                "name": "<- Back",
                "type": "back",
            },
            {
                "name": "Save",
                "type": "save",
                "on_action": self._save,
            },
        ]

    def _rezero(self):
        s = self.app.state
        s.yaw_offset = s.yaw

    def _save(self):
        self.app.params["yaw_offset"] = self.app.state.yaw_offset


class ColorPage(ListPage):
    title = "COLOR"
    icon = "color"

    def init_items(self):
        s = self.app.state
        self.items = [
            {
                "name": "DETECT",
                "type": "enum",
                "value": s.color_target,
                "options": ["RED", "GREEN", "BLUE", "YELLOW", "CYAN", "PURPLE", "WHITE"],
                "on_change": self._set_target,
            },
            {
                "name": "BRIGHT",
                "type": "value",
                "value": s.color_bright,
                "min": 0,
                "max": 255,
                "step": 32,
                "on_change": self._set_bright,
            },
            {
                "name": "<- Back",
                "type": "back",
            },
            {
                "name": "Save",
                "type": "save",
                "on_action": self._save,
            },
        ]

    def _set_target(self, v):
        self.app.state.color_target = v

    def _set_bright(self, v):
        self.app.state.color_bright = v

    def _save(self):
        s = self.app.state
        self.app.params["color_target"] = s.color_target
        self.app.params["color_bright"] = s.color_bright


class UserPage(ListPage):
    title = "USER"
    icon = "user"

    def init_items(self):
        self.items = [
            {
                "name": "LINE TRACK",
                "type": "action",
                "on_action": lambda: self._run_task("LINE_TRACK"),
            },
            {
                "name": "COLOR TRACK",
                "type": "action",
                "on_action": lambda: self._run_task("COLOR_TRACK"),
            },
            {
                "name": "MAZE MAP",
                "type": "action",
                "on_action": lambda: self._run_task("MAZE_MAP"),
            },
            {
                "name": "STOP ALL",
                "type": "action",
                "on_action": self._stop_all,
            },
            {
                "name": "<- Back",
                "type": "back",
            },
            {
                "name": "Save",
                "type": "save",
                "on_action": self._save,
            },
        ]

    def _run_task(self, name):
        s = self.app.state
        s.user_action = name
        s.running = True

    def _stop_all(self):
        s = self.app.state
        s.user_action = "STOP_ALL"
        s.running = False
        s.speed = 0
        if hasattr(self.app, "sound"):
            self.app.sound.stop()

    def _save(self):
        self.app.params["user_action"] = self.app.state.user_action


class SetPage(ListPage):
    title = "SET"
    icon = "set"

    def init_items(self):
        s = self.app.state
        self.items = [
            {
                "name": "CONTRAST",
                "type": "value",
                "value": s.contrast,
                "min": 0,
                "max": 255,
                "step": 32,
                "on_change": self._set_contrast,
            },
            {
                "name": "BUZZER",
                "type": "value",
                "value": s.buzzer_vol,
                "min": 0,
                "max": 12,
                "step": 1,
                "unit": "LV",
                "on_change": self._set_buzzer,
            },
            {
                "name": "VERSION",
                "type": "info",
                "value": s.version,
            },
            {
                "name": "<- Back",
                "type": "back",
            },
            {
                "name": "Save",
                "type": "save",
                "on_action": self._save,
            },
        ]

    def _set_contrast(self, v):
        self.app.state.contrast = v
        if hasattr(self.app, "disp") and hasattr(self.app.disp, "contrast"):
            self.app.disp.contrast(v)

    def _set_buzzer(self, v):
        self.app.state.buzzer_vol = v
        if hasattr(self.app, "sound"):
            self.app.sound.enabled = (v > 0)

    def _save(self):
        s = self.app.state
        self.app.params["contrast"] = s.contrast
        self.app.params["buzzer_vol"] = s.buzzer_vol


# =============== SECTION: keys.py ===============
"""
keys.py —— 板载三按键输入驱动 (GPIO 35/36/37)
==============================================
KEY1 (GPIO 35) -> left  (主菜单左滑 / 二级列表向上 / 参数减小)
KEY2 (GPIO 36) -> ok    (确认进入 / 切换选项 / 执行动作)
KEY3 (GPIO 37) -> right (主菜单右滑 / 二级列表向下 / 参数增加)

功能特性：
1. 硬件引脚上拉输入 (active_level=0)，安全容错初始化；
2. 硬件触点软件消抖 (>= 25ms)；
3. 单击短按识别；
4. 长按识别 (>= 500ms，触发 ok_long / left_long / right_long)；
5. 方向键按住连发自重复 (Auto-repeat 160ms，长按快速连推)；
6. 开机动画响应：在播放开机动效期间按下任意键立刻跳过动画直接就位。
"""

try:
    from machine import Pin
except ImportError:
    Pin = None
import time


class GpioKeys(object):
    def __init__(self, pins=(35, 36, 37), active_level=0, app=None, long_ms=500, repeat_ms=160):
        self.pins = []
        for p in pins:
            try:
                self.pins.append(Pin(int(p), Pin.IN, Pin.PULL_UP))
            except Exception as e:
                self.pins.append(None)
        self.active = active_level
        self.app = app
        self.long_ms = long_ms
        self.repeat_ms = repeat_ms
        self.down_at = [0, 0, 0]
        self.long_done = [False, False, False]
        self.last_rep = [0, 0, 0]
        self.names = ("left", "ok", "right")

    def poll(self):
        now = time.ticks_ms()
        for i, p in enumerate(self.pins):
            if p is None:
                continue
            try:
                pressed = (p.value() == self.active)
            except Exception:
                continue

            if pressed:
                if self.down_at[i] == 0:
                    self.down_at[i] = now
                    self.long_done[i] = False
                    self.last_rep[i] = now
                else:
                    held = time.ticks_diff(now, self.down_at[i])
                    # 长按判定（500ms 触发）
                    if not self.long_done[i] and held >= self.long_ms:
                        self.long_done[i] = True
                        if self.app:
                            if getattr(self.app, "splash", None) is not None:
                                self.app.skip_boot()
                            else:
                                self.app.key(self.names[i] + "_long")
                    # 连发（仅针对 left / right 方向键）
                    elif i != 1 and self.long_done[i] and time.ticks_diff(now, self.last_rep[i]) >= self.repeat_ms:
                        self.last_rep[i] = now
                        if self.app and getattr(self.app, "splash", None) is None:
                            self.app.key(self.names[i])
            else:
                if self.down_at[i] != 0:
                    held = time.ticks_diff(now, self.down_at[i])
                    self.down_at[i] = 0
                    # 消除触点抖动 (>= 25ms 且未触发长按才触发单击)
                    if not self.long_done[i] and held >= 25:
                        if self.app:
                            if getattr(self.app, "splash", None) is not None:
                                self.app.skip_boot()
                            else:
                                self.app.key(self.names[i])


# =============== SECTION: app.py ===============
"""
app.py —— 卡片轮播 UI 引擎
==========================
菜单层：中间 30px 大图标 + 两侧 18px 邻页图标 + 底部标题条；左右键整屏滑动翻页，
        顶部状态栏保持不动（照片里那种"一屏一个功能"的老人机菜单）。

详情层：点 OK 后推入该功能的数据页；浏览态长按 OK 返回菜单。

翻页动画在 ui/display.py 里做：先把新旧两屏抓成 1bpp 快照，再用字节切片拼中间帧。
（每帧都过 LVGL 重绘的话，这块板子一帧要 150ms，根本动不起来。）

按键：left / right / ok / ok_long / left_long（没装按键时从 REPL 注入）
"""

try:
    import lvgl as lv
except ImportError:
    lv = None
import time
import gc
import _thread

from ui.display import Display, W, H
from ui.state import CarState, MockSource
from ui.icons import Icon
from ui.boot import Splash
from ui.page import TitleBox
from ui.sound import Sound
from ui.keys import GpioKeys
import ui.gfx as gfx
import ui.icons as icons
import ui.pages as pages

PAGE_CLASSES = (
    pages.DashPage,
    pages.DrivePage,
    pages.ImuPage,
    pages.ColorPage,
    pages.UserPage,
    pages.SetPage,
)

# ---- 轮播槽位（图标带 16..45）----
CX, CY, CS = 49, 16, 30        # 中间：30px
LX, LY, GS = 4, 22, 18         # 左边：18px
RX = W - GS - 4                # 右边：18px

TITLE_X = 26                   # 标题条静止位置（与 page.TITLE_X 一致）
TITLE_W = 76

SRC_HZ = 0.05          # 假数据 20Hz 刷新就够，math.sin 在这块板子上要 1ms 一次

# 缩放式翻页：中间大图标缩到侧栏、侧栏小图标同时放大到中间。
# 动画帧不过 LVGL（一帧重绘 + 转 1bpp 要 100ms+），而是拿 ui/gfx.py 直接
# 往 1bpp 缓冲里画图标，一帧只剩一次 I2C；帧时长由 ZOOM_HOLD 控制。
ZOOM_STEP = 2          # 每帧缩/放 2px：30 -> 18 共 6 帧
ZOOM_HOLD = 42         # 目标帧间隔 ms（实际耗时超过它就不额外等待）
BODY_TOP = 16          # 动画会重画的区域（图标带），底部标题条保持不动
BODY_BOT = 46


def _ease(t):
    u = 1.0 - t
    return 1.0 - u * u        # ease-out：起步快、收尾轻


def _lp(a, b, t):
    return a + (b - a) * t


class App(object):
    def __init__(self, sda=20, scl=19, key_pins=(35, 36, 37), flip=False, i2c=None, _prechecked=False):
        self.disp = Display(sda=sda, scl=scl, i2c=i2c, _prechecked=_prechecked)
        if not getattr(self.disp, 'available', True):
            raise RuntimeError("OLED Display not available")
        if flip:
            self.disp.flip(True)
        self.state = CarState()
        self.sound = Sound(pin=14)
        self.keys = GpioKeys(pins=key_pins, active_level=0, app=self) if key_pins else None
        self.src = MockSource(self.state)
        self.params = {"kp": 1.0, "ki": 0.02, "kd": 0.4, "spd": 230, "contrast": 128}

        self.q = []
        self.idx = 0
        self.focus = False
        self.mode = "menu"
        self.running = False
        self.animating = False
        self.base = None            # 动画底板（开机画好一帧后才有）
        self.title_strips = None    # 各页面标题条点阵缓存（开机后提取）
        self.menu_base = None       # 菜单静止底板（含左右邻页图标与标题条，已挖空中间大图标）
        self._idle_time = 0
        self._idle_step = 0

        self._last = time.ticks_ms()
        self._frames = 0
        self._vbat = -1
        self._src_acc = 0.0
        self._build()

    # ---------------- 构建 ----------------
    def _build(self):
        self.splash = Splash(lv.scr_act())
        self.disp.tick()

        self._build_header()

        # 菜单层：轮播图标 + 标题条
        self.menu = self._box(lv.scr_act(), 0, 0, W, H)
        self.car = self._box(self.menu, 0, 0, W, H)
        self.tbox = TitleBox(self.menu)
        self.tbox2 = TitleBox(self.menu)
        self.tbox2.hide()

        n = len(PAGE_CLASSES)
        self.pages = []
        for i, c in enumerate(PAGE_CLASSES):
            p = c(self, i, n)
            p.icon_obj = Icon(self.car, p.icon)
            self.pages.append(p)
            self.splash.frame_set(i % 3)
            self.disp.tick()

        self._rest()
        try:
            self.hdr.move_foreground()
        except Exception:
            pass
        try:
            self.splash.root.move_foreground()
        except Exception:
            pass
        self.disp.tick()

    def _box(self, parent, x, y, w, h):
        o = lv.obj(parent)
        o.set_pos(x, y)
        o.set_size(w, h)
        o.set_style_bg_opa(lv.OPA.TRANSP, 0)
        o.set_style_border_width(0, 0)
        o.set_style_pad_all(0, 0)
        o.set_style_radius(0, 0)
        o.clear_flag(lv.obj.FLAG.SCROLLABLE)
        o.clear_flag(lv.obj.FLAG.CLICKABLE)
        return o

    def _rect(self, parent, x, y, w, h, filled, radius=0):
        o = self._box(parent, x, y, w, h)
        o.set_style_bg_color(lv.color_white(), 0)
        o.set_style_bg_opa(lv.OPA.COVER if filled else lv.OPA.TRANSP, 0)
        o.set_style_border_width(0 if filled else 1, 0)
        o.set_style_border_color(lv.color_white(), 0)
        o.set_style_radius(radius, 0)
        return o

    def _label(self, parent, text, x, y, w=None):
        l = lv.label(parent)
        l.set_text(text)
        l.set_pos(x, y)
        l.set_style_text_color(lv.color_white(), 0)
        l.set_style_text_font(lv.font_montserrat_14, 0)
        l.clear_flag(lv.obj.FLAG.SCROLLABLE)
        if w is not None:
            l.set_size(w, 14)
            l.set_style_text_align(lv.TEXT_ALIGN.RIGHT, 0)
        return l

    def _build_header(self):
        """状态栏：电池 + 电压（左），当前页面名（右），下沿一条分隔线"""
        self.hdr = self._box(lv.scr_act(), 0, 0, W, 13)
        self._rect(self.hdr, 2, 3, 11, 7, False, 1)
        self._rect(self.hdr, 13, 5, 2, 3, True)
        self.bat_fill = self._rect(self.hdr, 3, 4, 8, 5, True)
        self.vlbl = self._label(self.hdr, "--.--V", 17, -4)
        self.plbl = self._label(self.hdr, "", 56, -4, 68)
        self._rect(self.hdr, 0, 12, W, 1, True)

    def set_page_title(self, text):
        self.plbl.set_text(text)

    def skip_boot(self):
        if self.splash is not None:
            self._boot_done()

    def _boot_done(self):
        sp = self.splash
        self.splash = None
        if sp is not None:
            try:
                sp.close()
            except Exception:
                pass
        self.car.add_flag(lv.obj.FLAG.HIDDEN)
        self._cache_titles()
        self.car.clear_flag(lv.obj.FLAG.HIDDEN)
        self._rest()
        try:
            self.hdr.move_foreground()
        except Exception:
            pass
        self.disp.refresh_now()
        self._make_base()

    def _cache_titles(self):
        """预先捕获各页面的标题条点阵（76 像素宽 x 3 个 Page），用于翻页时 0 耗时丝滑贴图"""
        self.title_strips = []
        W = 128
        w = gfx.TITLE_W
        fb = self.disp.frames
        for p in self.pages:
            self.tbox.set(p.title)
            self.tbox.set_x(TITLE_X)
            self.disp.refresh_now()
            s5 = bytes(fb[5 * W + TITLE_X:5 * W + TITLE_X + w])
            s6 = bytes(fb[6 * W + TITLE_X:6 * W + TITLE_X + w])
            s7 = bytes(fb[7 * W + TITLE_X:7 * W + TITLE_X + w])
            self.title_strips.append(s5 + s6 + s7)
        self.tbox.set(self.pages[self.idx].title)
        self.disp.refresh_now()

    # ---------------- 菜单静止布局 ----------------
    def _rest(self):
        n = len(self.pages)
        li = (self.idx - 1) % n
        ri = (self.idx + 1) % n
        for i, p in enumerate(self.pages):
            ic = p.icon_obj
            if i == self.idx:
                ic.place(CX, CY, CS)
                ic.show()
            elif i == li:
                ic.place(LX, LY, GS)
                ic.show()
            elif i == ri:
                ic.place(RX, LY, GS)
                ic.show()
            else:
                ic.hide()
        self.tbox.set(self.pages[self.idx].title)
        self.tbox.set_x(TITLE_X)
        self.tbox.show()
        self.disp.refresh_now()
        # 缓存菜单静止底板，并将中间大图标区域清空，供闲置微动使用
        mb = bytearray(self.disp.frames)
        gfx.clear_rect(mb, CX - 2, CY - 2, CS + 4, CS + 4)
        self.menu_base = mb
        self._idle_step = 0
        self._idle_time = time.ticks_ms()

    # ---------------- 换屏（抓旧屏 -> 画新屏 -> 滑动推入）----------------
    def goto(self, n):
        if self.mode != "menu" or self.animating:
            return
        total = len(self.pages)
        n = n % total
        if n == self.idx:
            return
        d = 1 if n == (self.idx + 1) % total else -1
        self.animating = True
        self._zoom(self.idx, n, d)
        self.idx = n
        self.focus = False
        self._rest()
        self.animating = False

    def _make_base(self):
        """动画底板：状态栏保持不动，卡片主体区（Page 2..7）清空"""
        b = bytearray(self.disp.frames)
        gfx.clear_card(b)
        self.base = b

    def _zoom(self, old, new, d):
        """缩放式翻页：无缝 4 图标环形缩放轮播 + 底部标题条同步位移。
        全部由 ui/gfx.py 直接绘制到 1bpp 缓冲，一帧仅需一次局部 I2C 事务。"""
        if self.base is None:
            self._make_base()
        n = len(self.pages)
        k_old = icons.ICONS[self.pages[old].icon]
        k_new = icons.ICONS[self.pages[new].icon]

        # 4 个图标联动轨迹：(图标规格, 起始中心x, 目标中心x, 起始尺寸, 目标尺寸)
        # 中间槽中心 64, 左槽中心 13, 右槽中心 115, 左视野外 -15, 右视野外 143
        if d > 0:
            idx_leave = (old - 1) % n
            idx_enter = (new + 1) % n
            k_leave = icons.ICONS[self.pages[idx_leave].icon]
            k_enter = icons.ICONS[self.pages[idx_enter].icon]
            traj = (
                (k_leave, 13, -15, 18, 10),
                (k_old,   64,  13, 30, 18),
                (k_new,  115,  64, 18, 30),
                (k_enter,143, 115, 10, 18),
            )
        else:
            idx_leave = (old + 1) % n
            idx_enter = (new - 1) % n
            k_leave = icons.ICONS[self.pages[idx_leave].icon]
            k_enter = icons.ICONS[self.pages[idx_enter].icon]
            traj = (
                (k_leave, 115, 143, 18, 10),
                (k_old,    64, 115, 30, 18),
                (k_new,    13,  64, 18, 30),
                (k_enter, -15,  13, 10, 18),
            )

        frames = 7
        target_ms = 22
        fb = self.disp.frames
        base = self.base
        has_titles = (self.title_strips is not None and len(self.title_strips) == n)
        strip_old = self.title_strips[old] if has_titles else None
        strip_new = self.title_strips[new] if has_titles else None

        for k in range(frames):
            t0 = time.ticks_ms()
            u = (k + 1) / float(frames)
            t = _ease(u)

            # 拷贝底板
            fb[:] = base

            # 绘制 4 个图标
            for spec, c0, c1, s0, s1 in traj:
                cx = _lp(c0, c1, t)
                sz = int(_lp(s0, s1, t) + 0.5)
                if sz < 6:
                    sz = 6
                ix = int(cx - sz / 2.0 + 0.5)
                iy = int(31 - sz / 2.0 + 0.5)
                gfx.icon(fb, spec, ix, iy, sz)

            # 绘制标题框：始终居中在 TITLE_X，绝不向左右两侧移出产生半截矩形
            if has_titles:
                strip = strip_new if t >= 0.5 else strip_old
                gfx.blit_title(fb, strip, TITLE_X)

            self.disp.body_push(2, 7)
            el = time.ticks_diff(time.ticks_ms(), t0)
            if el < target_ms:
                time.sleep_ms(target_ms - el)

    def enter_detail(self):
        if self.mode != "menu" or self.animating:
            return
        if hasattr(self, "sound"):
            self.sound.ok()
        pg = self.pages[self.idx]
        old = self.disp.capture()
        self.set_page_title(pg.title)
        self.menu.add_flag(lv.obj.FLAG.HIDDEN)
        self.disp.refresh_now()
        self.disp.body_locked = True
        pg.on_enter(push=False)
        new = self.disp.capture()
        self.animating = True
        self.disp.slide(old, new, 1)
        self.animating = False
        self.mode = "detail"

    def exit_detail(self):
        if self.mode != "detail" or self.animating:
            return
        if hasattr(self, "sound"):
            self.sound.ok()
        pg = self.pages[self.idx]
        old = self.disp.capture()
        self.disp.body_locked = False
        pg.on_exit()
        self.menu.clear_flag(lv.obj.FLAG.HIDDEN)
        self.set_page_title("")
        self._rest()
        self.disp.refresh_now()
        new = self.disp.capture()
        self.animating = True
        self.disp.slide(old, new, -1)
        self.animating = False
        self.mode = "menu"

    # ---------------- 按键与显示 ----------------
    def flip(self, inverted=True):
        if hasattr(self, "disp"):
            self.disp.flip(inverted)

    def setup_keys(self, pins=(35, 36, 37), active_level=0):
        self.keys = GpioKeys(pins=pins, active_level=active_level, app=self) if pins else None

    def key(self, ev):
        """从 REPL 注入按键：left / right / ok / ok_long / left_long"""
        self.q.append(ev)

    def on_key(self, ev):
        if self.animating:
            return
        total = len(self.pages)

        # 统一常用按键别名
        if ev == "up":
            ev = "left"
        elif ev == "down":
            ev = "right"
        elif ev == "enter":
            ev = "ok"

        if self.mode == "menu":
            if ev == "left":
                if hasattr(self, "sound"):
                    self.sound.click()
                self.goto((self.idx - 1) % total)
            elif ev == "right":
                if hasattr(self, "sound"):
                    self.sound.click()
                self.goto((self.idx + 1) % total)
            elif ev in ("ok", "ok_long"):
                self.enter_detail()
            return

        # 详情页模式 (Detail View)
        if ev in ("left_long", "esc", "back"):
            self.exit_detail()
            return

        pg = self.pages[self.idx]
        pg.on_key(ev)

    # ---------------- 主循环 ----------------
    def step(self):
        if self.keys:
            try:
                self.keys.poll()
            except Exception:
                pass

        ev = self.q.pop(0) if self.q else None
        if ev:
            try:
                self.on_key(ev)
            except Exception as e:
                print("[UI] key err", ev, e)

        now = time.ticks_ms()
        dt = time.ticks_diff(now, self._last) / 1000.0
        self._last = now
        if dt > 0.5:
            dt = 0.5
        self._src_acc += dt
        if self._src_acc >= SRC_HZ:
            self.src.update(self._src_acc)
            self._src_acc = 0.0

        if self.splash is not None:
            done = self.splash.tick(now)
            self.disp.tick()
            if done:
                self._boot_done()
                self.disp.tick()
            return

        self._header()
        if self.mode == "detail":
            self.pages[self.idx].tick(now)
        elif self.mode == "menu" and not self.animating and self.splash is None:
            if time.ticks_diff(now, self._idle_time) >= 160:
                self._idle_time = now
                self._idle_step += 1
                self._tick_idle_icon()
        self.disp.tick()

        self._frames += 1
        if self._frames % 180 == 0:
            gc.collect()

    def _tick_idle_icon(self):
        """菜单停驻时，当前中心主题图标呈现灵动跳动/转动动效"""
        if self.menu_base is None:
            return
        icon_name = self.pages[self.idx].icon
        anim_frames = icons.ANIM_ICONS.get(icon_name)
        if not anim_frames:
            return
        spec = anim_frames[self._idle_step % len(anim_frames)]
        fb = self.disp.frames
        fb[:] = self.menu_base
        gfx.icon(fb, spec, CX, CY, CS)
        self.disp.body_push(2, 5)

    def _header(self):
        v = int(self.state.vbat * 100)
        if v == self._vbat:
            return
        self._vbat = v
        self.vlbl.set_text("%.2fV" % self.state.vbat)
        w = int((self.state.vbat - 3.3) / 0.9 * 8.0 + 0.5)
        if w < 1:
            w = 1
        elif w > 8:
            w = 8
        self.bat_fill.set_size(w, 5)

    def _loop(self):
        while self.running:
            try:
                self.step()
            except Exception as e:
                print("[UI] step err", e)
            time.sleep_ms(6)

    def start(self):
        if self.running:
            return
        self.running = True
        _thread.stack_size(16 * 1024)
        _thread.start_new_thread(self._loop, ())

    def stop(self):
        self.running = False
        time.sleep_ms(50)

    # ---------------- 调试 ----------------
    def dump(self):
        for line in self.disp.ascii_lines():
            print(line)

    def info(self):
        return "%s/%s flush=%d free=%d" % (self.mode, self.pages[self.idx].title,
                                          self.disp.flush_count, gc.mem_free())

