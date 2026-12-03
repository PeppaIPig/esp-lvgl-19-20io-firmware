# -*- coding: utf-8 -*-
"""
oled_mixin.py —— 宇哥哥esp32robot OLED 交互与动态 UI 混入类
=============================================================
支持 SSD1306 (128x64) 动态多级卡片式菜单系统、遥测数据显示、按键导航、
用户功能触发以及与小车运动/传感器数据的无缝双向联动。
"""

from _utils import resolve_i2c_bus
import carui

try:
    from machine import I2C, Pin
except ImportError:
    I2C = None
    Pin = None


class OledMixin(object):
    """OLED 交互屏幕与动态 UI 混入类"""

    def __init__(self, *args, **kwargs):
        super(OledMixin, self).__init__(*args, **kwargs)
        self.oled = None

    def init_oled(self, sda=20, scl=19, key_pins=(35, 36, 37), flip=False, i2c=None, i2c_id=0):
        """
        初始化并启动 OLED 动态 UI 系统（先单次 scan() 确认 0x3C 在线，未检测到则跳过）
        :param sda: I2C 数据引脚（默认 20）
        :param scl: I2C 时钟引脚（默认 19）
        :param key_pins: 外部按键引脚元组 (KEY_LEFT, KEY_OK, KEY_RIGHT)，默认 (35, 36, 37)
        :param flip: 是否 180 度翻转屏幕朝向（应对倒装安装或反向接线）
        """
        sda_pin = 20 if sda is None else int(sda)
        scl_pin = 19 if scl is None else int(scl)
        bus_id = int(i2c_id)
        try:
            i2c_obj = resolve_i2c_bus(
                self, bus_id, sda_pin, scl_pin,
                i2c_cls=I2C, pin_cls=Pin, i2c_obj=i2c, freq=400000,
            )
        except Exception as e:
            print("[OLED] 创建 I2C%d 失败，跳过初始化:" % bus_id, e)
            self.oled = None
            return None

        if i2c_obj is not None and getattr(self, 'i2c', None) is None:
            self.i2c = i2c_obj
            self._i2c_id = bus_id
            self.i2c_sda = sda_pin
            self.i2c_scl = scl_pin

        self.oled = carui.boot(sda=sda_pin, scl=scl_pin, key_pins=key_pins, flip=flip, i2c=i2c_obj)
        if self.oled is None:
            return None
        if hasattr(self.oled, 'disp'):
            if hasattr(self.oled.disp, 'i2c') and self.oled.disp.i2c is not None:
                self.i2c = self.oled.disp.i2c
            if hasattr(self.oled.disp, 'sda'):
                self.i2c_sda = self.oled.disp.sda
            if hasattr(self.oled.disp, 'scl'):
                self.i2c_scl = self.oled.disp.scl
        # 初始化后首次自动拉取一次小车数据
        self.sync_oled()
        return self.oled

    def oled_flip(self, inverted=True):
        """动态 180 度翻转屏幕显示方向 (inverted: True/False)"""
        if self.oled and hasattr(self.oled, "flip"):
            self.oled.flip(inverted)

    def config_oled_keys(self, pin_left=35, pin_ok=36, pin_right=37, active_level=0):
        """配置 OLED 外部物理按键引脚与触发电平"""
        if self.oled and hasattr(self.oled, "setup_keys"):
            self.oled.setup_keys(pins=(pin_left, pin_ok, pin_right), active_level=active_level)

    def oled_key(self, key_name):
        """向 OLED 注入按键事件: 'left', 'right', 'ok', 'ok_long', 'left_long', 'esc'"""
        if self.oled:
            self.oled.key(key_name)

    def sync_oled(self, running=None, speed=None, yaw=None, color=None, voltage=None):
        """
        将小车实际运行状态同步到 OLED 仪表盘
        若不传参数，将自动从已初始化的硬件读取真实数据同步
        """
        if not self.oled:
            return
        s = self.oled.state
        if running is not None:
            s.running = bool(running)
        elif hasattr(self, "speed"):
            s.running = (self.speed != 0)

        if speed is not None:
            s.speed = int(speed)
        elif hasattr(self, "speed"):
            s.speed = abs(int(self.speed))

        if yaw is not None:
            s.yaw = float(yaw)
        elif hasattr(self, "getAngleZ"):
            try:
                s.yaw = float(self.getAngleZ())
            except Exception:
                pass
        elif hasattr(self, "get_yaw"):
            try:
                s.yaw = float(self.get_yaw())
            except Exception:
                pass

        if color is not None:
            s.color = str(color)
        elif getattr(self, "_color_inited", False) and hasattr(self, "get_color_name"):
            try:
                s.color = str(self.get_color_name())
            except Exception:
                pass

        if voltage is not None:
            s.voltage = float(voltage)
            s.vbat = float(voltage)
        elif hasattr(self, "getBatteryVoltage"):
            try:
                v = float(self.getBatteryVoltage())
                s.voltage = v
                s.vbat = v
            except Exception:
                pass
        elif hasattr(self, "get_battery_voltage"):
            try:
                v = float(self.get_battery_voltage())
                s.voltage = v
                s.vbat = v
            except Exception:
                pass

    def get_oled_drive_mode(self):
        """获取 OLED 行驶模式 (OPEN 或 CLOSED)"""
        if self.oled:
            return "CLOSED" if self.oled.state.drive_mode == 1 else "OPEN"
        return "OPEN"

    def get_oled_drive_speed(self):
        """获取 OLED 界面设置的行驶速度 (10 ~ 100)"""
        if self.oled:
            return self.oled.state.drive_speed
        return 50

    def get_oled_lock_yaw(self):
        """获取 OLED 界面设置的航向锁定状态 (True / False)"""
        if self.oled:
            return self.oled.state.lock_yaw
        return True

    def get_oled_color_target(self):
        """获取 OLED 界面设置的目标颜色名称"""
        if self.oled:
            opts = ["RED", "GREEN", "BLUE", "YELLOW", "CYAN", "PURPLE", "WHITE"]
            idx = self.oled.state.color_target
            return opts[idx] if idx < len(opts) else "RED"
        return "RED"

    def get_oled_user_action(self):
        """获取 OLED 界面触发的用户任务名称 ('LINE_TRACK', 'COLOR_TRACK', 'MAZE_MAP', 'STOP_ALL', '')"""
        if self.oled:
            return self.oled.state.user_action
        return ""

    def is_oled_user_action(self, action_name):
        """判断是否触发了指定的用户任务"""
        if self.oled:
            return self.oled.state.user_action == action_name
        return False

    def clear_oled_user_action(self):
        """清除当前的用户任务触发状态"""
        if self.oled:
            self.oled.state.user_action = ""

    def oled_rezero_yaw(self):
        """OLED 相对偏航角归零"""
        if self.oled:
            self.oled.state.yaw_offset = self.oled.state.yaw

    def set_oled_custom_line(self, line_idx, text):
        """设置 OLED 自定义展示文本行 (line_idx: 1, 2, 3)"""
        if self.oled and 1 <= line_idx <= 3:
            s = self.oled.state
            if hasattr(s, "user_lines") and len(s.user_lines) >= line_idx:
                s.user_lines[line_idx - 1] = str(text)
