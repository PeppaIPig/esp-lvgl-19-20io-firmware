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
from tof_mixin import TofMixin
from ring_mixin import RingMixin
from gyro_calib import GyroCalibMixin
from tof050c import TOF050C, VL6180X
from ws2812b import WS2812B
from motor_mixin import DRV8837Motor
from maze_car import MazeCar, wrap_deg

# 动态别名
YugegeRobot = Robot

__all__ = [
    'Robot',
    'YugegeRobot',
    'ESP32S3Robot',
    'create_robot',
    'get_robot',
    'CodexPadBle',
    'EspnowMixin',
    'RtosMixin',
    'OledMixin',
    'TofMixin',
    'RingMixin',
    'GyroCalibMixin',
    'TOF050C',
    'VL6180X',
    'WS2812B',
    'DRV8837Motor',
    'MazeCar',
    'wrap_deg',
]
