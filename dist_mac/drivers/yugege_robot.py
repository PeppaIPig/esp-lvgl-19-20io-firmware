"""
🤖 宇哥哥esp32robot 顶层统一入口
生成器默认导入:
    from yugege_robot import YugegeRobot
    robot = YugegeRobot()
"""

from chassis import Robot, ESP32S3Robot, create_robot, get_robot
from codex_pad_ble import CodexPadBle
from espnow_mixin import EspnowMixin
from rtos_mixin import RtosMixin
from oled_mixin import OledMixin

# 动态别名
YugegeRobot = Robot
YugegeRobot = Robot

__all__ = [
    'Robot',
    'YugegeRobot',
    'YugegeRobot',
    'ESP32S3Robot',
    'create_robot',
    'get_robot',
    'CodexPadBle',
    'EspnowMixin',
    'RtosMixin',
    'OledMixin',
]
