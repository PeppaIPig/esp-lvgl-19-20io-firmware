# -*- coding: utf-8 -*-
"""
carui.py —— UI 单例入口
=======================
main.py 开机调用 boot()；从 REPL 里也调用 boot()，重复调用不会创建第二个实例
（LVGL 只能初始化一次，双实例必崩）。
"""

import sys
import ui

app = None


def boot(sda=20, scl=19, key_pins=(35, 36, 37), flip=False):
    global app
    if app is not None:
        return app
    try:
        try:
            from ui.app import App
        except Exception:
            App = getattr(ui, 'App', None)
        app = App(sda=sda, scl=scl, key_pins=key_pins, flip=flip)
        app.start()
        print("[UI] running. keys: app.key('left'|'right'|'ok'|'ok_long'|'left_long')")
    except Exception as e:
        sys.print_exception(e)
        app = None
    return app
