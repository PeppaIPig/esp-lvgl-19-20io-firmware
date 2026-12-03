# -*- coding: utf-8 -*-
"""
carui.py —— UI 单例入口
=======================
main.py 开机调用 boot()；从 REPL 里也调用 boot()，重复调用不会创建第二个实例
（LVGL 只能初始化一次，双实例必崩）。
"""

import sys

app = None


def _probe_oled_i2c(sda=20, scl=19, addr=0x3C, i2c=None, Display=None):
    """仅用 I2C 参数探测 OLED 是否在线（绝不透传 key_pins/flip 等非 I2C 参数）。"""
    if Display is not None and hasattr(Display, 'probe'):
        return Display.probe(sda=sda, scl=scl, addr=addr, i2c=i2c)

    try:
        from machine import I2C, Pin
    except ImportError:
        I2C = None
        Pin = None
    try:
        from _utils import resolve_i2c_bus, scan_i2c_addr
        i2c_obj = resolve_i2c_bus(None, 0, int(sda), int(scl), i2c_cls=I2C, pin_cls=Pin, i2c_obj=i2c, freq=400000)
        devs, ok = scan_i2c_addr(i2c_obj, addr)
    except Exception:
        i2c_obj = i2c
        devs, ok = [], False
    if not ok:
        print("[OLED] I2C0 (SDA=%d, SCL=%d) scan=%s 未检测到 0x%02X，跳过初始化" % (
            int(sda), int(scl), [hex(d) for d in devs], int(addr)
        ))
    return i2c_obj, ok


def boot(sda=20, scl=19, key_pins=(35, 36, 37), flip=False, i2c=None):
    global app
    if app is not None:
        return app
    try:
        ui_mod = sys.modules.get('ui')
        Display = getattr(ui_mod, 'Display', None) if ui_mod is not None else None
        i2c_obj, ok = _probe_oled_i2c(sda=sda, scl=scl, addr=0x3C, i2c=i2c, Display=Display)
        if not ok:
            return None

        if ui_mod is None:
            import ui as ui_mod
        try:
            from ui.app import App
        except Exception:
            App = getattr(ui_mod, 'App', None)
        app = App(sda=sda, scl=scl, key_pins=key_pins, flip=flip, i2c=i2c_obj, _prechecked=(i2c_obj is not None))
        app.start()
        print("[UI] running. keys: app.key('left'|'right'|'ok'|'ok_long'|'left_long')")
    except Exception as e:
        sys.print_exception(e)
        app = None
    return app
