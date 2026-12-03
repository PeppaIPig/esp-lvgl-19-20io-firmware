# -*- coding: utf-8 -*-
"""
chassis.py —— 智能机器人底盘核心驱动库 (Robot 统一整合类)
========================================================================================
【架构说明】：
  本模块专为 Mixly 图形化积木库与高精度 MicroPython 自主控制设计，直接继承自：
    1. MotorMixin: AT8236 四路 PWM+DIR 驱动、ESP32-S3 硬件 PCNT 编码器驱动、100Hz 后台闭环 PID 线程、四轮同步环；
    2. MpuMixin: 六轴姿态传感器驱动 (MPU6050 400kHz Fast I2C、互补滤波姿态解算、静态零漂自动校准)。

【车型与运动模式支持】：
  全面支持《积木清单.html》全部 44 个积木项，兼容两种车型构型：
    - 4WD 麦克纳姆轮 (kind='mecanum'，默认)：
        * 基础开环运动与 8 方向全向平移；
        * 工业级高精闭环：毫米级直行（编码器四轮同步+激光锁头+主动反接脉冲制动）、
          闭环定角自转（4 级梯形减速+反接制动消除过冲）、全向横移（1.156距离标度+前后漂移对冲+姿态锁死）、斜向平移。
    - 2WD 差速轮底盘 (kind='diff')：
        * 单轮控制：开环调速、闭环 PID 调速、指定距离行进；
        * 双轮驱动：开环差速、闭环定距直行、闭环定角自转、差速转弯与航向锁定。

【出厂标定真值与三车陀螺仪/I2C档案】：
  - 三个陀螺仪实测标度系数 (gyro_scale_factor)：
    * 1号 (四驱麦轮 calib.json)          : 0.998  (正放; 单次明细=1.0134, 早期pid大样本=1.0154)
    * 2号 (两轮差速 AT8236 calib_diff.json): 1.0091 (倒置 mpu_upside_down=True)
    * 3号 (迷宫 DRV8837 maze_calib.json)  : 1.0    (正放默认占位，待实测写入)
  - 全车 I2C 总线端口与地址：
    * AT8236 主板 I2C0 (SDA=20, SCL=19 自适应 400kHz): MPU6050(0x68), OLED(0x3C), TCS34725(0x29)
    * DRV8837 迷宫板 I2C0 (SCL=1, SDA=2): MPU6050(0x68); I2C1 (SCL=8, SDA=9): TOF050C(0x29可改址)
  - 迷宫 5 路按键：KEY1=IO35, KEY2=IO36, KEY3=IO37, KEY4=IO38, KEY5=IO39
  - 50mm 麦轮带载展开周长：154.0 mm (TICKS_PER_MM ≈ 6.888 ticks/mm)
  - 2WD 差速橡胶轮周长：300.0 mm，轮距 160.0 mm，TICKS_PER_REV = 680
========================================================================================
"""

import time
import json
import math

try:
    import machine
    from machine import Pin, PWM, I2C
    _HAS_MACHINE = True
except ImportError:
    _HAS_MACHINE = False

from _utils import _clamp, _now, _elapsed, _wrap_deg, sleep_ms
from motor_mixin import MotorMixin, DRV8837Motor, _Encoder
from mpu6050 import MpuMixin
from espnow_mixin import EspnowMixin
from rtos_mixin import RtosMixin
from color_mixin import ColorMixin
from oled_mixin import OledMixin
from tof_mixin import TofMixin
from ring_mixin import RingMixin
from gyro_calib import GyroCalibMixin
from peripherals import StatusRGB, KeyManager, Buzzer
try:
    from maze_car import MazeCar, wrap_deg as _maze_wrap_deg
except ImportError:
    MazeCar = None
    _maze_wrap_deg = _wrap_deg
from config import (
    M1_IN1, M1_IN2, M2_IN1, M2_IN2,
    M3_IN1, M3_IN2, M4_IN1, M4_IN2,
    M1_ENC_A, M1_ENC_B, M2_ENC_A, M2_ENC_B,
    M3_ENC_A, M3_ENC_B, M4_ENC_A, M4_ENC_B,
    ENCODER_MOTOR_PWM, PWM_FREQ, PWM_RES,
    SPEED_MAX, MIN_START_SPEED, CONFIG_MIN_RUN_SPEED,
    CONFIG_STRAIGHT_SPEED, CONFIG_SPIN_SPEED,
    CONFIG_STRAFE_SPEED, CONFIG_DIAG_SPEED,
    CONFIG_TURN_TOLERANCE_DEG, MPU6050_UPSIDE_DOWN,
    MECANUM_LF_MOTOR, MECANUM_RF_MOTOR,
    MECANUM_LR_MOTOR, MECANUM_RR_MOTOR,
    MECANUM_TRACK, MECANUM_BASE,
    TICKS_PER_REV, WHEEL_CIRCUMFERENCE, TICKS_PER_MM,
    MOTOR_DIR, ENCODER_INVERT, I2C_SDA_PIN, I2C_SCL_PIN,
    DIFF_LEFT_MOTOR, DIFF_RIGHT_MOTOR, DIFF_MOTOR_DIR,
    DIFF_ENCODER_INVERT, DIFF_WHEEL_CIRCUMFERENCE,
    DIFF_TICKS_PER_REV, DIFF_WHEEL_TRACK,
    SKID_LF_MOTOR, SKID_RF_MOTOR, SKID_LR_MOTOR, SKID_RR_MOTOR,
    SKID_WHEEL_CIRCUMFERENCE, SKID_TICKS_PER_REV,
    SKID_WHEEL_TRACK, SKID_WHEEL_BASE,
    DRV8837_LEFT_IN1, DRV8837_LEFT_IN2, DRV8837_LEFT_DIR,
    DRV8837_RIGHT_IN1, DRV8837_RIGHT_IN2, DRV8837_RIGHT_DIR,
    DRV8837_MPU_I2C_ID, DRV8837_MPU_SDA, DRV8837_MPU_SCL,
    DRV8837_WHEEL_CIRCUMFERENCE, DRV8837_WHEEL_TRACK,
    MECANUM_CALIB_FILE, SKID_CALIB_FILE, DIFF_CALIB_FILE, MAZE_CALIB_FILE,
    GYRO_SCALE_MECANUM, GYRO_SCALE_SKID, GYRO_SCALE_DIFF_2WD, GYRO_SCALE_MAZE_DRV8837,
    KEY1_PIN, KEY2_PIN, KEY3_PIN, KEY4_PIN, KEY5_PIN, KEY_PINS, MAZE_KEY_PINS,
    CONFIG_STRAFE_SCALE_M, CONFIG_STRAFE_SCALE_C,
    CONFIG_STRAFE_COMP_LEFT, CONFIG_STRAFE_COMP_RIGHT,
    CONFIG_FORWARD_LATERAL_TRIM, CONFIG_REVERSE_LATERAL_TRIM,
    SYNC_KP, SYNC_KI, SYNC_KD, SYNC_MAX_CORR_RATIO,
    DIAG_SYNC_KP, DIAG_SYNC_MAX_RATIO,
    YAW_ADAPTIVE_RATIO, YAW_MIN_LIMIT
)


DEFAULT_AT8236_PINS = {
    1: (M1_IN1, M1_IN2, M1_ENC_A, M1_ENC_B),
    2: (M2_IN1, M2_IN2, M2_ENC_A, M2_ENC_B),
    3: (M3_IN1, M3_IN2, M3_ENC_A, M3_ENC_B),
    4: (M4_IN1, M4_IN2, M4_ENC_A, M4_ENC_B),
}

CHASSIS_PROFILES = {
    'mecanum': {
        'kind': 'mecanum',
        'driver_chip': 'at8236',
        'calib_file': MECANUM_CALIB_FILE,
        'motors': (1, 2, 3, 4),
        'layout': {'lf': MECANUM_LF_MOTOR, 'rf': MECANUM_RF_MOTOR, 'lr': MECANUM_LR_MOTOR, 'rr': MECANUM_RR_MOTOR},
        'motor_dir': dict(MOTOR_DIR),
        'encoder_invert': dict(ENCODER_INVERT),
        'wheel_circumference': WHEEL_CIRCUMFERENCE,
        'wheel_track': MECANUM_TRACK,
        'wheel_base': MECANUM_BASE,
        'ticks_per_rev': TICKS_PER_REV,
        'min_run': CONFIG_MIN_RUN_SPEED,
        'min_run_per_motor': {1: 90, 2: 60, 3: 60, 4: 60},
        'motor_comp_fwd': {1: 30, 2: 0, 3: 0, 4: 0},
        'gyro_scale_factor': GYRO_SCALE_MECANUM,  # 1号陀螺仪：麦轮主板 calib.json (0.998; 历史记录 1.0154/1.0134)
        'mpu_upside_down': False,
        'i2c_id': 0,
        'sda': I2C_SDA_PIN,
        'scl': I2C_SCL_PIN,
    },
    'skid': {
        'kind': 'skid',
        'driver_chip': 'at8236',
        'calib_file': SKID_CALIB_FILE,
        'motors': (1, 2, 3, 4),
        'layout': {'lf': SKID_LF_MOTOR, 'rf': SKID_RF_MOTOR, 'lr': SKID_LR_MOTOR, 'rr': SKID_RR_MOTOR},
        'motor_dir': dict(MOTOR_DIR),
        'encoder_invert': dict(ENCODER_INVERT),
        'wheel_circumference': SKID_WHEEL_CIRCUMFERENCE,
        'wheel_track': SKID_WHEEL_TRACK,
        'wheel_base': SKID_WHEEL_BASE,
        'ticks_per_rev': SKID_TICKS_PER_REV,
        'min_run': CONFIG_MIN_RUN_SPEED,
        'min_run_per_motor': {1: 90, 2: 90, 3: 90, 4: 90},
        'motor_comp_fwd': {1: 0, 2: 0, 3: 0, 4: 0},
        'gyro_scale_factor': GYRO_SCALE_SKID,
        'mpu_upside_down': False,
        'i2c_id': 0,
        'sda': I2C_SDA_PIN,
        'scl': I2C_SCL_PIN,
    },
    'diff': {
        'kind': 'diff',
        'driver_chip': 'at8236',
        'calib_file': DIFF_CALIB_FILE,
        'motors': (DIFF_LEFT_MOTOR, DIFF_RIGHT_MOTOR),
        'layout': {'left': DIFF_LEFT_MOTOR, 'right': DIFF_RIGHT_MOTOR},
        'motor_dir': dict(DIFF_MOTOR_DIR),
        'encoder_invert': dict(DIFF_ENCODER_INVERT),
        'wheel_circumference': DIFF_WHEEL_CIRCUMFERENCE,
        'wheel_track': DIFF_WHEEL_TRACK,
        'wheel_base': 0.0,
        'ticks_per_rev': DIFF_TICKS_PER_REV,
        'min_run': 90,
        'min_run_per_motor': {1: 90, 2: 90},
        'motor_comp_fwd': {1: 0, 2: 0},
        'gyro_scale_factor': GYRO_SCALE_DIFF_2WD,  # 2号陀螺仪：两轮差速 AT8236 实测 1.0091 (倒置)
        'mpu_upside_down': True,
        'i2c_id': 0,
        'sda': I2C_SDA_PIN,
        'scl': I2C_SCL_PIN,
    },
    'diff_drv8837': {
        'kind': 'diff',
        'driver_chip': 'drv8837',
        'calib_file': MAZE_CALIB_FILE,
        'motors': (1, 2),
        'layout': {'left': 1, 'right': 2},
        'left_pins': (DRV8837_LEFT_IN1, DRV8837_LEFT_IN2),
        'right_pins': (DRV8837_RIGHT_IN1, DRV8837_RIGHT_IN2),
        'slow_decay': True,
        'motor_dir': {1: DRV8837_LEFT_DIR, 2: DRV8837_RIGHT_DIR},
        'encoder_invert': {1: 1, 2: 1},
        'wheel_circumference': DRV8837_WHEEL_CIRCUMFERENCE,
        'wheel_track': DRV8837_WHEEL_TRACK,
        'wheel_base': 0.0,
        'ticks_per_rev': 0,
        'min_run': 620,
        'min_run_per_motor': {1: 620, 2: 620},
        'motor_comp_fwd': {1: 0, 2: 0},
        'gyro_scale_factor': GYRO_SCALE_MAZE_DRV8837,  # 3号陀螺仪：迷宫 DRV8837 默认 1.0 (待实测替换)
        'mpu_upside_down': False,
        'i2c_id': DRV8837_MPU_I2C_ID,
        'sda': DRV8837_MPU_SDA,
        'scl': DRV8837_MPU_SCL,
    },
}


def _normalize_kind(kind):
    _k = str(kind).lower().strip() if kind else 'mecanum'
    if _k in ('diff', 'differential', '2wd', 'two', '2', '两轮', '双轮', 'maze', 'drv8837'):
        return 'diff'
    if _k in ('skid', '4wd_skid', '4wd_normal', '4wd', 'four', '4', '四轮普通', '四轮'):
        return 'skid'
    return 'mecanum'


def _normalize_driver_chip(driver_chip):
    _d = str(driver_chip).lower().strip() if driver_chip else 'at8236'
    if _d in ('drv8837', '8837', 'maze', 'expansion', 'ext'):
        return 'drv8837'
    return 'at8236'


def _parse_motor_idx(val, default=1):
    if isinstance(val, int):
        return val
    s = str(val).upper().strip()
    if not s:
        return default
    for prefix in ('M', 'MOTOR'):
        if s.startswith(prefix):
            s = s[len(prefix):]
    try:
        return int(s)
    except Exception:
        return default


def _parse_dir(val, default=1):
    if isinstance(val, bool):
        return -1 if val else 1
    if isinstance(val, (int, float)):
        return -1 if val < 0 else 1
    s = str(val).lower().strip()
    if any(k in s for k in ('反', 'neg', '-1', 'rev', 'invert', 'true', '倒')):
        return -1
    return 1 if s else default


def _parse_rotate_id(val, default=1):
    """解析旋转配置编号 (1~6)。"""
    try:
        pid = int(float(str(val).strip()))
    except Exception:
        pid = int(default)
    return int(_clamp(pid, 1, 6))


# ============================================================================
# 辅助函数：麦轮运动学与梯形规划
# ============================================================================
def mecanum_inverse_kinematics(vy, vx, vw):
    """
    四麦轮逆运动学解算:
      - vy: 纵向线速度 (前进 > 0, 倒车 < 0)
      - vx: 横向平移线速度 (向右 > 0, 向左 < 0)
      - vw: 原地自转角速度 (逆时针 CCW > 0, 顺时针 CW < 0)
    输出各轮指令 PWM: (LF, RF, LR, RR)
    """
    lf = int(vy + vx + vw)
    rf = int(vy - vx - vw)
    lr = int(vy - vx + vw)
    rr = int(vy + vx - vw)
    return (_clamp(lf, -SPEED_MAX, SPEED_MAX),
            _clamp(rf, -SPEED_MAX, SPEED_MAX),
            _clamp(lr, -SPEED_MAX, SPEED_MAX),
            _clamp(rr, -SPEED_MAX, SPEED_MAX))


def compute_profile_speed(
    cur_mm, remain_mm, total_mm, v_cruise, v_min=CONFIG_MIN_RUN_SPEED,
    accel_dist=35.0, decel_pct=None, decel_dist=50.0, linear_decel=True, v_decel_start=0
):
    """
    统一定距平滑速度规划器：
      - 支持起步平滑加速 (accel_dist mm，短距离自动压缩不与减速段重叠)
      - 支持末端按比例 (decel_pct%) 或固定距离 (decel_dist mm) 从巡航/减速初速 (v_decel_start) 线性降速到物理最低速 v_min
      - 支持关闭线性加减速 (linear_decel=False)，以恒定巡航速度直接行驶
    """
    total_mm = float(max(1.0, total_mm))
    cur_mm = float(max(0.0, cur_mm))
    remain_mm = float(max(0.0, remain_mm))
    v_cruise = float(max(1.0, v_cruise))
    v_min = float(_clamp(float(v_min), 1.0, v_cruise))

    if not linear_decel:
        return int(round(_clamp(v_cruise, v_min, float(SPEED_MAX))))

    if decel_pct is not None and float(decel_pct) >= 0.0:
        dp = _clamp(float(decel_pct), 0.0, 90.0)
        eff_decel = total_mm * (dp / 100.0)
    else:
        eff_decel = float(max(0.0, decel_dist))

    eff_accel = min(float(max(0.0, accel_dist)), max(0.0, total_mm - eff_decel))

    # 1. 起步平滑加速段
    if eff_accel > 0.0 and cur_mm < eff_accel:
        eff = _clamp(cur_mm / eff_accel, 0.0, 1.0)
        v_accel = v_min + (v_cruise - v_min) * (eff ** 0.5)
    else:
        v_accel = v_cruise

    # 2. 末端线性减速段
    if eff_decel > 0.0 and remain_mm <= eff_decel:
        v_start = float(_clamp(float(v_decel_start), v_min, v_cruise)) if (v_decel_start and float(v_decel_start) > 0.0) else v_cruise
        eff = _clamp(remain_mm / eff_decel, 0.0, 1.0)
        v_decel = v_min + (v_start - v_min) * eff
    else:
        v_decel = v_cruise

    return int(round(_clamp(min(v_accel, v_decel), v_min, v_cruise)))


# ============================================================================
# Robot 统一主控类 (继承 MotorMixin + MpuMixin)
# ============================================================================
_ACTIVE_ROBOT = None


class Robot(MotorMixin, MpuMixin, EspnowMixin, RtosMixin, ColorMixin, OledMixin, TofMixin, RingMixin, GyroCalibMixin):
    """ESP32-S3 机器人统一主控类，兼容麦轮 / 四驱普通 / AT8236 双轮 / DRV8837 迷宫双轮及全套外设"""

    def __init__(self, calib_file=None, kind=None, driver_chip=None):
        self._init_base_state()
        self._init_motor_state()
        self._init_mpu_state()
        self._init_espnow_state()
        self._init_rtos_state()
        self._init_color_state()
        self._init_tof_state()
        self._init_ring_state()

        # 平滑加减速 (缓起缓停)
        self._smooth_drive_enabled = True
        self._smooth_accel = 25
        self._current_wheel_pwm = {1: 0, 2: 0, 3: 0, 4: 0, 5: 0, 6: 0}
        self._brake_mode = "coast"

        # 电池保护
        self._battery_guard_enabled = False
        self._battery_threshold = 6.8

        # 麦轮专用参数
        self.strafe_scale_m = CONFIG_STRAFE_SCALE_M
        self.strafe_comp_left = CONFIG_STRAFE_COMP_LEFT
        self.strafe_comp_right = CONFIG_STRAFE_COMP_RIGHT
        self.fwd_lateral_trim = CONFIG_FORWARD_LATERAL_TRIM
        self.rev_lateral_trim = CONFIG_REVERSE_LATERAL_TRIM

        # 按 ID 管理的旋转与平移加减速参数档案 (ID 1~6)
        self._rotate_profiles = {}
        self._move_profiles = {}
        self._raw_motor_bypass = False

        # DRV8837 驱动对象与自定义引脚表
        self._drv_left = None
        self._drv_right = None
        self._drv8837_left_pins = (DRV8837_LEFT_IN1, DRV8837_LEFT_IN2)
        self._drv8837_right_pins = (DRV8837_RIGHT_IN1, DRV8837_RIGHT_IN2)
        self._drv8837_slow_decay = True
        self._motor_pins = dict(DEFAULT_AT8236_PINS)
        self._diff_base_yaw = None
        self._boot_cfg_cache = None
        self._maze_car = None

        init_kind = _normalize_kind(kind)
        init_chip = _normalize_driver_chip(driver_chip)
        self._profile_key_cur = None
        self._apply_profile(init_kind, init_chip, calib_file=calib_file, load_calib=True)

    def _init_base_state(self):
        self._inited = False
        self._hw_allocated = False
        self._pwm = {}
        self.encoders = [None] * 5
        self.i2c = None
        self._i2c_id = 0
        self.i2c_sda = I2C_SDA_PIN
        self.i2c_scl = I2C_SCL_PIN
        self._i2c_buses = {}
        self.mpu = None
        self._mpu_init = False
        self._mpu_upside_down = MPU6050_UPSIDE_DOWN
        self._yaw_offset = 0.0
        self.keys = KeyManager()
        self.rgb = StatusRGB()
        self.buzzer = Buzzer()

    def _apply_profile(self, kind, driver_chip='at8236', calib_file=None, load_calib=True):
        """按车型与驱动芯片切换对应底盘档案与出厂标定参数。"""
        kind = _normalize_kind(kind)
        driver_chip = _normalize_driver_chip(driver_chip)
        if driver_chip == 'drv8837':
            kind = 'diff'
            pkey = 'diff_drv8837'
        else:
            pkey = kind

        prof = CHASSIS_PROFILES.get(pkey, CHASSIS_PROFILES['mecanum'])
        self._profile_key_cur = pkey
        self.kind = prof['kind']
        self.driver_chip = prof['driver_chip']
        self.motors = tuple(prof['motors'])
        self.calib_file = calib_file or prof['calib_file']

        layout = prof.get('layout', {})
        self._left_motor = int(layout.get('left', DIFF_LEFT_MOTOR))
        self._right_motor = int(layout.get('right', DIFF_RIGHT_MOTOR))
        self._lf_motor = int(layout.get('lf', MECANUM_LF_MOTOR))
        self._rf_motor = int(layout.get('rf', MECANUM_RF_MOTOR))
        self._lr_motor = int(layout.get('lr', MECANUM_LR_MOTOR))
        self._rr_motor = int(layout.get('rr', MECANUM_RR_MOTOR))

        dirs = prof.get('motor_dir', {})
        invs = prof.get('encoder_invert', {})
        for idx in (1, 2, 3, 4):
            self.motorDir[idx] = int(dirs.get(idx, 1))
            self._encoder_invert[idx] = int(invs.get(idx, 1))

        self._wheel_track = float(prof.get('wheel_track', 174.0))
        self._wheel_base = float(prof.get('wheel_base', 0.0))
        self._wheel_circ = float(prof.get('wheel_circumference', 154.0))
        self.wheel_circumference = self._wheel_circ
        self.ticks_per_rev = float(prof.get('ticks_per_rev', 1060.8))
        for idx in (1, 2, 3, 4):
            self.ticksPerRev[idx] = int(round(self.ticks_per_rev))
        self.ticks_per_mm = (self.ticks_per_rev / self.wheel_circumference) if self.wheel_circumference > 0 else 0.0
        self._mecanum_k = (self._wheel_track + self._wheel_base) / 2.0

        self.min_run = int(prof.get('min_run', CONFIG_MIN_RUN_SPEED))
        self.min_run_per_motor = dict(prof.get('min_run_per_motor', {1: 90, 2: 90, 3: 90, 4: 90}))
        self.motor_comp_fwd = dict(prof.get('motor_comp_fwd', {1: 0, 2: 0, 3: 0, 4: 0}))
        self.motor_comp_bwd = {1: 0, 2: 0, 3: 0, 4: 0}
        self.deadzone_comp = {'left': 0, 'right': 0}

        self.gyro_scale_factor = float(prof.get('gyro_scale_factor', 1.0))
        self.setMPU6050UpsideDown(bool(prof.get('mpu_upside_down', False)))

        self._i2c_id = int(prof.get('i2c_id', 0))
        self.i2c_sda = int(prof.get('sda', I2C_SDA_PIN))
        self.i2c_scl = int(prof.get('scl', I2C_SCL_PIN))

        if 'left_pins' in prof:
            self._drv8837_left_pins = tuple(prof['left_pins'])
        if 'right_pins' in prof:
            self._drv8837_right_pins = tuple(prof['right_pins'])
        if 'slow_decay' in prof:
            self._drv8837_slow_decay = bool(prof['slow_decay'])

        if load_calib:
            self.load_calibration(self.calib_file)

    def _sync_geometry_derived(self):
        """同步轮周长/脉冲比与四轮/差速共享几何属性。"""
        self._wheel_circ = float(self.wheel_circumference)
        if self.wheel_circumference > 0 and self.ticks_per_rev > 0:
            self.ticks_per_mm = float(self.ticks_per_rev) / float(self.wheel_circumference)
        else:
            self.ticks_per_mm = 0.0
        self._mecanum_k = (float(self._wheel_track) + float(self._wheel_base)) / 2.0

    def load_calibration(self, filename=None):
        """加载指定标定文件真值 (calib.json / calib_diff.json / calib_skid.json / maze_calib.json)。"""
        target = filename or self.calib_file or "calib.json"
        try:
            with open(target, "r") as f:
                calib = json.loads(f.read())
                if not isinstance(calib, dict):
                    return False

                md = calib.get("motor_dir", {})
                for k, v in md.items():
                    self.motorDir[int(k)] = int(v)
                enc_inv = calib.get("encoder_invert", {})
                for k, v in enc_inv.items():
                    self._encoder_invert[int(k)] = -1 if int(v) < 0 else 1

                self.min_run = calib.get("min_run_ground", self.min_run)
                m_min = calib.get("min_run_per_motor", {})
                if m_min:
                    self.min_run_per_motor = {int(k): int(v) for k, v in m_min.items()}
                cf = calib.get("motor_comp_fwd", {})
                if cf:
                    self.motor_comp_fwd = {int(k): int(v) for k, v in cf.items()}
                cb = calib.get("motor_comp_bwd", {})
                if cb:
                    self.motor_comp_bwd = {int(k): int(v) for k, v in cb.items()}

                if "gyro_scale_factor" in calib:
                    self.gyro_scale_factor = float(calib["gyro_scale_factor"])
                if "mpu_upside_down" in calib:
                    self.setMPU6050UpsideDown(bool(calib["mpu_upside_down"]))

                if "wheel_circumference_mm" in calib:
                    self.wheel_circumference = float(calib["wheel_circumference_mm"])
                if "wheel_track_mm" in calib:
                    self._wheel_track = float(calib["wheel_track_mm"])
                if "wheel_base_mm" in calib:
                    self._wheel_base = float(calib["wheel_base_mm"])
                if "ticks_per_rev" in calib:
                    self.ticks_per_rev = float(calib["ticks_per_rev"])
                    for idx in (1, 2, 3, 4):
                        self.ticksPerRev[idx] = int(round(self.ticks_per_rev))

                layout = calib.get("chassis_layout", {})
                if isinstance(layout, dict) and layout:
                    if "left" in layout:
                        self._left_motor = int(layout["left"])
                    if "right" in layout:
                        self._right_motor = int(layout["right"])
                    if self.kind == 'diff' and ("left" in layout or "right" in layout):
                        self.motors = (self._left_motor, self._right_motor)
                    if "lf" in layout:
                        self._lf_motor = int(layout["lf"])
                    if "rf" in layout:
                        self._rf_motor = int(layout["rf"])
                    if "lr" in layout:
                        self._lr_motor = int(layout["lr"])
                    if "rr" in layout:
                        self._rr_motor = int(layout["rr"])

                if "left_pins" in calib and isinstance(calib["left_pins"], (list, tuple)) and len(calib["left_pins"]) >= 2:
                    self._drv8837_left_pins = (int(calib["left_pins"][0]), int(calib["left_pins"][1]))
                if "right_pins" in calib and isinstance(calib["right_pins"], (list, tuple)) and len(calib["right_pins"]) >= 2:
                    self._drv8837_right_pins = (int(calib["right_pins"][0]), int(calib["right_pins"][1]))
                if "slow_decay" in calib:
                    self._drv8837_slow_decay = bool(calib["slow_decay"])

                sc = calib.get("strafe_calib", {})
                if sc:
                    self.strafe_scale_m = float(sc.get("scale_m", self.strafe_scale_m))

                self._sync_geometry_derived()
                return True
        except Exception:
            return False

    def save_calibration(self, filename=None, extra=None):
        """将当前底盘几何/方向/陀螺仪标定参数合并写入 JSON 文件。"""
        target = filename or self.calib_file or "calib.json"
        data = {}
        try:
            with open(target, "r") as f:
                loaded = json.loads(f.read())
                if isinstance(loaded, dict):
                    data = loaded
        except Exception:
            data = {}

        data["wheel_circumference_mm"] = round(float(self.wheel_circumference), 3)
        data["wheel_track_mm"] = round(float(self._wheel_track), 3)
        data["wheel_base_mm"] = round(float(self._wheel_base), 3)
        data["ticks_per_rev"] = float(self.ticks_per_rev)
        data["min_run_ground"] = int(self.min_run)
        data["min_run_per_motor"] = {str(k): int(v) for k, v in sorted(self.min_run_per_motor.items())}
        data["gyro_scale_factor"] = round(float(self.gyro_scale_factor), 6)
        data["mpu_upside_down"] = bool(self._mpu_upside_down)

        if self.driver_chip == 'drv8837':
            data["calib_type"] = "2wd_drv8837"
            data["driver_chip"] = "drv8837"
            data["left_pins"] = list(self._drv8837_left_pins)
            data["right_pins"] = list(self._drv8837_right_pins)
            data["slow_decay"] = bool(self._drv8837_slow_decay)
            data["motor_dir"] = {"1": int(self.motorDir[1]), "2": int(self.motorDir[2])}
        elif self.kind == 'diff':
            data["calib_type"] = "2wd_diff"
            data["chassis_layout"] = {"left": int(self._left_motor), "right": int(self._right_motor)}
            data["motor_dir"] = {str(k): int(self.motorDir[k]) for k in (1, 2)}
            data["encoder_invert"] = {str(k): int(self._encoder_invert[k]) for k in (1, 2)}
        else:
            data["calib_type"] = "4wd_skid" if self.kind == 'skid' else "4wd_mecanum"
            data["chassis_layout"] = {
                "lf": int(self._lf_motor), "rf": int(self._rf_motor),
                "lr": int(self._lr_motor), "rr": int(self._rr_motor),
            }
            data["motor_dir"] = {str(k): int(self.motorDir[k]) for k in (1, 2, 3, 4)}
            data["encoder_invert"] = {str(k): int(self._encoder_invert[k]) for k in (1, 2, 3, 4)}
            if self.kind == 'mecanum':
                sc = data.get("strafe_calib", {})
                sc["scale_m"] = float(self.strafe_scale_m)
                data["strafe_calib"] = sc

        if isinstance(extra, dict):
            data.update(extra)

        try:
            with open(target, "w") as f:
                f.write(json.dumps(data))
            print("[Robot] 标定配置已保存至 %s" % target)
            return True
        except Exception as e:
            print("[Robot] 保存标定配置失败 (%s): %s" % (target, e))
            return False

    def configure_mecanum_calib(self, wheel_circ=154.0, wheel_track=174.0, wheel_base=144.5,
                                ticks_per_rev=1060.8, strafe_scale_m=1.156, min_run=90,
                                gyro_scale=0.998, save=True):
        """配置四轮麦轮标定参数 (calib.json) 并可选保存。"""
        self.wheel_circumference = float(wheel_circ)
        self._wheel_track = float(wheel_track)
        self._wheel_base = float(wheel_base)
        self.ticks_per_rev = float(ticks_per_rev)
        for idx in (1, 2, 3, 4):
            self.ticksPerRev[idx] = int(round(self.ticks_per_rev))
        self.strafe_scale_m = float(strafe_scale_m)
        self.min_run = int(min_run)
        self.gyro_scale_factor = float(gyro_scale)
        self._sync_geometry_derived()
        if save:
            self.save_calibration(MECANUM_CALIB_FILE, extra={"calib_type": "4wd_mecanum"})

    def configure_diff_calib(self, wheel_circ=300.0, wheel_track=160.0, ticks_per_rev=680,
                             min_run=90, gyro_scale=1.0091, mpu_upside_down=True, save=True):
        """配置双轮 AT8236 差速标定参数 (calib_diff.json) 并可选保存。"""
        self.wheel_circumference = float(wheel_circ)
        self._wheel_track = float(wheel_track)
        self._wheel_base = 0.0
        self.ticks_per_rev = float(ticks_per_rev)
        for idx in (1, 2, 3, 4):
            self.ticksPerRev[idx] = int(round(self.ticks_per_rev))
        self.min_run = int(min_run)
        self.gyro_scale_factor = float(gyro_scale)
        self.setMPU6050UpsideDown(bool(mpu_upside_down))
        self._sync_geometry_derived()
        if save:
            self.save_calibration(DIFF_CALIB_FILE, extra={"calib_type": "2wd_diff"})

    def configure_skid_calib(self, wheel_circ=154.0, wheel_track=174.0, wheel_base=144.5,
                             ticks_per_rev=1060.8, min_run=160, gyro_scale=1.0,
                             mpu_upside_down=False, save=True):
        """配置四轮普通驱动标定参数 (calib_skid.json) 并可选保存。"""
        self.wheel_circumference = float(wheel_circ)
        self._wheel_track = float(wheel_track)
        self._wheel_base = float(wheel_base)
        self.ticks_per_rev = float(ticks_per_rev)
        for idx in (1, 2, 3, 4):
            self.ticksPerRev[idx] = int(round(self.ticks_per_rev))
        self.min_run = int(min_run)
        self.gyro_scale_factor = float(gyro_scale)
        self.setMPU6050UpsideDown(bool(mpu_upside_down))
        self._sync_geometry_derived()
        if save:
            self.save_calibration(SKID_CALIB_FILE, extra={"calib_type": "4wd_skid"})

    def configure_maze_calib(self, wheel_circ=200.0, wheel_track=120.0, left_dir=-1, right_dir=1,
                             gyro_scale=1.0, mpu_upside_down=False, save=True):
        """配置 DRV8837 迷宫双轮扩展板标定参数 (maze_calib.json) 并可选保存。"""
        self.wheel_circumference = float(wheel_circ)
        self._wheel_track = float(wheel_track)
        self._wheel_base = 0.0
        self.motorDir[1] = _parse_dir(left_dir, -1)
        self.motorDir[2] = _parse_dir(right_dir, 1)
        if self._drv_left is not None:
            self._drv_left.direction = self.motorDir[1]
        if self._drv_right is not None:
            self._drv_right.direction = self.motorDir[2]
        self.gyro_scale_factor = float(gyro_scale)
        self.setMPU6050UpsideDown(bool(mpu_upside_down))
        self._sync_geometry_derived()
        if save:
            self.save_calibration(MAZE_CALIB_FILE, extra={"calib_type": "2wd_drv8837", "driver_chip": "drv8837"})

    def _new_pwm(self, pin, freq=PWM_FREQ):
        p = PWM(Pin(pin))
        p.freq(freq)
        p.duty_u16(0)
        return p

    def _stop_background_workers(self):
        """清理后台软件定时器/线程标志及运动状态，防止多实例并发残留。"""
        if hasattr(self, '_deinit_rtos_state'):
            try:
                self._deinit_rtos_state()
            except Exception:
                pass
        for attr in ('_is_moving', '_pos_control', '_speed_control'):
            arr = getattr(self, attr, None)
            if isinstance(arr, list):
                for i in range(len(arr)):
                    arr[i] = False
        self._navigating = False
        if hasattr(self, '_current_wheel_pwm') and isinstance(self._current_wheel_pwm, dict):
            for k in list(self._current_wheel_pwm.keys()):
                self._current_wheel_pwm[k] = 0

    def _deinit_drive_hardware(self):
        """释放当前已初始化的 AT8236 或 DRV8837 PWM/编码器资源，便于切换芯片或重配引脚。"""
        for drv in (self._drv_left, self._drv_right):
            if drv is not None:
                try:
                    drv.deinit()
                except Exception:
                    pass
        self._drv_left = None
        self._drv_right = None
        self._maze_car = None

        for idx, pair in list(self._pwm.items()):
            if pair:
                for p in pair:
                    if p is not None:
                        try:
                            p.deinit()
                        except Exception:
                            pass
        self._pwm = {}

        for idx in range(1, 5):
            enc = self.encoders[idx]
            if enc is not None:
                try:
                    enc.deinit()
                except Exception:
                    pass
                self.encoders[idx] = None
        self._hw_allocated = False

    def deinit(self):
        """显式释放机器人占用硬件（PWM、PCNT 编码器）及后台定时器/任务状态。"""
        global _ACTIVE_ROBOT
        self._stop_background_workers()
        self._deinit_drive_hardware()
        self._inited = False
        if _ACTIVE_ROBOT is self:
            _ACTIVE_ROBOT = None

    def __del__(self):
        try:
            self.deinit()
        except Exception:
            pass

    def _init_at8236_channel(self, idx):
        """初始化单个 AT8236 电机通道 PWM 与硬件 PCNT 编码器。"""
        idx = int(idx)
        if not _HAS_MACHINE or self.driver_chip != 'at8236' or idx < 1 or idx > 4:
            return
        in1, in2, enc_a, enc_b = self._motor_pins.get(idx, DEFAULT_AT8236_PINS[idx])
        if idx in self._pwm and self._pwm[idx]:
            for p in self._pwm[idx]:
                if p is not None:
                    try:
                        p.deinit()
                    except Exception:
                        pass
        self._pwm[idx] = (self._new_pwm(in1), self._new_pwm(in2))
        if self.encoders[idx] is not None:
            try:
                self.encoders[idx].deinit()
            except Exception:
                pass
            self.encoders[idx] = None
        if enc_a is not None and enc_b is not None:
            self.encoders[idx] = _Encoder(enc_a, enc_b, unit=idx - 1)
        self._hw_allocated = True

    def _ensure_at8236_channel(self, idx):
        """按需初始化尚未启用的 AT8236 单电机通道（支持 diff 模式临时单轮调试）。"""
        idx = int(idx)
        if not _HAS_MACHINE or self.driver_chip != 'at8236' or not self._inited or idx < 1 or idx > 4:
            return
        if idx not in self._pwm:
            self._init_at8236_channel(idx)

    def _sync_active_at8236_channels(self):
        """按当前 self.motors 同步在用 AT8236 通道：释放未用通道 PWM/PCNT，补齐新增通道。"""
        if not (_HAS_MACHINE and self._inited and self.driver_chip == 'at8236'):
            return
        active = set(int(m) for m in (self.motors or ()) if 1 <= int(m) <= 4)
        for idx in (1, 2, 3, 4):
            if idx not in active:
                pair = self._pwm.pop(idx, None)
                if pair:
                    for p in pair:
                        if p is not None:
                            try:
                                p.deinit()
                            except Exception:
                                pass
                enc = self.encoders[idx]
                if enc is not None:
                    try:
                        enc.deinit()
                    except Exception:
                        pass
                    self.encoders[idx] = None
        for idx in (1, 2, 3, 4):
            if idx in active and idx not in self._pwm:
                self._init_at8236_channel(idx)

    # ------------------------------------------------------------------------
    # 第一页：基础与传感器 (Base & Sensor Blocks)
    # ------------------------------------------------------------------------
    def init(self, chassis_type=None, driver_chip=None, i2c_id=None, sda=None, scl=None, motor_pins=None, load_calib=True):
        """
        初始化智能机器人硬件系统（车型选择、驱动芯片 AT8236/DRV8837、I2C/MPU6050、电机与编码器）
        """
        global _ACTIVE_ROBOT
        if _ACTIVE_ROBOT is not None and _ACTIVE_ROBOT is not self:
            prev = _ACTIVE_ROBOT
            try:
                prev._stop_background_workers()
            except Exception:
                pass
            if _HAS_MACHINE or getattr(prev, '_hw_allocated', False):
                try:
                    prev._deinit_drive_hardware()
                except Exception:
                    pass
                prev._inited = False
            _ACTIVE_ROBOT = None

        target_kind = _normalize_kind(chassis_type) if chassis_type else self.kind
        target_chip = _normalize_driver_chip(driver_chip) if driver_chip else self.driver_chip
        target_pkey = 'diff_drv8837' if target_chip == 'drv8837' else target_kind

        need_reinit = (not self._inited) or (target_pkey != self._profile_key_cur) or (motor_pins is not None)
        if target_pkey != self._profile_key_cur:
            if self._inited:
                self._stop_background_workers()
                self._deinit_drive_hardware()
            self._apply_profile(target_kind, target_chip, load_calib=load_calib)

        if motor_pins is not None:
            for k, pins in motor_pins.items():
                idx = _parse_motor_idx(k, 1)
                if 1 <= idx <= 4 and isinstance(pins, (list, tuple)) and len(pins) >= 2:
                    cur = self._motor_pins.get(idx, DEFAULT_AT8236_PINS[idx])
                    ea = int(pins[2]) if len(pins) >= 4 else cur[2]
                    eb = int(pins[3]) if len(pins) >= 4 else cur[3]
                    self._motor_pins[idx] = (int(pins[0]), int(pins[1]), ea, eb)

        if self._inited and not need_reinit:
            if i2c_id is not None or sda is not None or scl is not None:
                self.initMPU6050(
                    sda=int(sda) if sda is not None else self.i2c_sda,
                    scl=int(scl) if scl is not None else self.i2c_scl,
                    i2c_id=int(i2c_id) if i2c_id is not None else self._i2c_id,
                )
            _ACTIVE_ROBOT = self
            return

        if self._inited and need_reinit:
            self._stop_background_workers()
            self._deinit_drive_hardware()

        self._inited = True

        if self.driver_chip == 'drv8837':
            try:
                self._drv_left = DRV8837Motor(
                    self._drv8837_left_pins[0], self._drv8837_left_pins[1],
                    direction=self.motorDir[1], slow_decay=self._drv8837_slow_decay
                )
                self._drv_right = DRV8837Motor(
                    self._drv8837_right_pins[0], self._drv8837_right_pins[1],
                    direction=self.motorDir[2], slow_decay=self._drv8837_slow_decay
                )
                self._hw_allocated = True
                print("[Robot] DRV8837 双轮驱动初始化成功 (L=%s, R=%s)" % (
                    self._drv8837_left_pins, self._drv8837_right_pins
                ))
            except Exception as e:
                print("[Robot] DRV8837 硬件初始化失败:", e)
        elif not _HAS_MACHINE:
            print("[Robot] 仿真/离线环境：虚拟硬件初始化完毕 (%s / %s)" % (self.kind, self.driver_chip))
        else:
            try:
                # 仅按当前车型实际启用通道申请 PWM 与 PCNT Unit (diff 仅 M1/M2 两路，4WD 四路)
                active_motors = tuple(self.motors) if self.motors else ENCODER_MOTOR_PWM
                for idx in (1, 2, 3, 4):
                    if idx in active_motors:
                        self._init_at8236_channel(idx)
                print("[Robot] AT8236 电机 PWM 与硬件 PCNT 编码器初始化成功 (已启用电机: %s)" % list(self._pwm.keys()))
            except Exception as e:
                print("[Robot] 电机硬件初始化失败:", e)

        bus_id = int(i2c_id) if i2c_id is not None else self._i2c_id
        sda_pin = int(sda) if sda is not None else self.i2c_sda
        scl_pin = int(scl) if scl is not None else self.i2c_scl
        self._i2c_id = bus_id
        self.i2c_sda = sda_pin
        self.i2c_scl = scl_pin
        self.initMPU6050(sda=sda_pin, scl=scl_pin, i2c_id=bus_id)
        if self.driver_chip == 'drv8837':
            self.keys.set_pins(key_pins=MAZE_KEY_PINS)
        else:
            self.keys.set_pins(key_pins=KEY_PINS)
        self._sync_boot_cfg()
        _ACTIVE_ROBOT = self

    def configKeys(self, k1=KEY1_PIN, k2=KEY2_PIN, k3=KEY3_PIN, k4=None, k5=None, preset=None):
        """配置板载按键引脚（支持 'maze' 预设 5 键 IO35~IO39 或分别指定 k1~k5）。"""
        if preset and str(preset).lower().strip() in ('maze', 'drv8837', '5', 'all'):
            self.keys.set_pins(key_pins=MAZE_KEY_PINS)
        elif preset and str(preset).lower().strip() in ('at8236', 'default', '3'):
            self.keys.set_pins(key_pins=KEY_PINS)
        else:
            self.keys.set_pins(k1=k1, k2=k2, k3=k3, k4=k4, k5=k5)

    config_keys = configKeys

    def _sync_boot_cfg(self, cfg_path='boot_cfg.json', force_write=False):
        """按当前生效硬件构型按需同步 boot_cfg.json（仅在内容变化且在板载/强制模式写入）。"""
        motor_pins = []
        if self.driver_chip == 'drv8837':
            for p in tuple(self._drv8837_left_pins) + tuple(self._drv8837_right_pins):
                if p is not None and int(p) not in motor_pins:
                    motor_pins.append(int(p))
        else:
            active_motors = set(int(m) for m in (self.motors or ())) | set(int(k) for k in self._pwm.keys())
            if not active_motors:
                active_motors = set(ENCODER_MOTOR_PWM)
            for idx in (1, 2, 3, 4):
                if idx in active_motors:
                    in1, in2 = self._motor_pins.get(idx, DEFAULT_AT8236_PINS[idx])[:2]
                    for p in (in1, in2):
                        if p is not None and int(p) not in motor_pins:
                            motor_pins.append(int(p))

        payload = {
            "driver_chip": self.driver_chip,
            "chassis_type": self.kind,
            "motor_pins": motor_pins,
            "ring_pin": getattr(self, "_ring_pin_active", None),
            "ring_leds": int(getattr(self, "_ring_leds_active", 0) or 0),
            "color_led_pin": getattr(self, "_color_led_pin", None),
        }
        self._boot_cfg_cache = payload
        if not (_HAS_MACHINE or force_write):
            return False
        try:
            with open(cfg_path, 'r') as f:
                if json.load(f) == payload:
                    return False
        except Exception:
            pass
        try:
            with open(cfg_path, 'w') as f:
                json.dump(payload, f)
            return True
        except Exception:
            return False

    def configChassisGeometry(self, wheel_circumference=None, wheel_track=None, wheel_base=None, ticks_per_rev=None, chassis_type=None):
        """
        配置任意底盘的轮子周长、轮间距、前后轴距与每圈脉冲数
        """
        if chassis_type and str(chassis_type).lower().strip() not in ('', 'current', '当前'):
            target_kind = _normalize_kind(chassis_type)
            if target_kind != self.kind:
                self.kind = target_kind
        if wheel_circumference not in (None, '填入默认值', ''):
            self.wheel_circumference = abs(float(wheel_circumference))
        if wheel_track not in (None, '填入默认值', ''):
            self._wheel_track = abs(float(wheel_track))
        if wheel_base not in (None, '填入默认值', ''):
            self._wheel_base = abs(float(wheel_base))
        if ticks_per_rev not in (None, '填入默认值', ''):
            tpr = float(ticks_per_rev)
            if tpr >= 0:
                self.ticks_per_rev = tpr
                for idx in (1, 2, 3, 4):
                    self.ticksPerRev[idx] = int(round(tpr))
        self._sync_geometry_derived()

    def configDiffWiring(self, left_motor=DIFF_LEFT_MOTOR, right_motor=DIFF_RIGHT_MOTOR,
                         left_dir=None, right_dir=None, left_enc_inv=None, right_enc_inv=None):
        """配置 AT8236 双轮差速电机轮位与可选正反转/编码器方向。"""
        lm = _parse_motor_idx(left_motor, DIFF_LEFT_MOTOR)
        rm = _parse_motor_idx(right_motor, DIFF_RIGHT_MOTOR)
        self._left_motor = lm
        self._right_motor = rm
        self.motors = (lm, rm)
        if left_dir is not None:
            self.motorDir[lm] = _parse_dir(left_dir, 1)
        if right_dir is not None:
            self.motorDir[rm] = _parse_dir(right_dir, 1)
        if left_enc_inv is not None:
            self._encoder_invert[lm] = _parse_dir(left_enc_inv, 1)
        if right_enc_inv is not None:
            self._encoder_invert[rm] = _parse_dir(right_enc_inv, 1)
        self._sync_active_at8236_channels()
        self._sync_boot_cfg()

    def config4wdWiring(self, lf=MECANUM_LF_MOTOR, rf=MECANUM_RF_MOTOR,
                        lr=MECANUM_LR_MOTOR, rr=MECANUM_RR_MOTOR):
        """配置四轮底盘 (麦轮 / 普通四驱) 四个轮位对应的电机通道 M1~M4。"""
        self._lf_motor = _parse_motor_idx(lf, MECANUM_LF_MOTOR)
        self._rf_motor = _parse_motor_idx(rf, MECANUM_RF_MOTOR)
        self._lr_motor = _parse_motor_idx(lr, MECANUM_LR_MOTOR)
        self._rr_motor = _parse_motor_idx(rr, MECANUM_RR_MOTOR)
        self.motors = (self._lf_motor, self._rf_motor, self._lr_motor, self._rr_motor)
        self._sync_active_at8236_channels()

    def configDrv8837Pins(self, left_in1=DRV8837_LEFT_IN1, left_in2=DRV8837_LEFT_IN2,
                          right_in1=DRV8837_RIGHT_IN1, right_in2=DRV8837_RIGHT_IN2,
                          left_dir=DRV8837_LEFT_DIR, right_dir=DRV8837_RIGHT_DIR, slow_decay=True):
        """配置 DRV8837 双轮扩展板实际接线引脚、方向与衰减模式。"""
        self._drv8837_left_pins = (int(left_in1), int(left_in2))
        self._drv8837_right_pins = (int(right_in1), int(right_in2))
        self._drv8837_slow_decay = bool(slow_decay)
        self.motorDir[1] = _parse_dir(left_dir, DRV8837_LEFT_DIR)
        self.motorDir[2] = _parse_dir(right_dir, DRV8837_RIGHT_DIR)

        if self.driver_chip == 'drv8837':
            for drv in (self._drv_left, self._drv_right):
                if drv is not None:
                    drv.deinit()
            self._drv_left = DRV8837Motor(
                self._drv8837_left_pins[0], self._drv8837_left_pins[1],
                direction=self.motorDir[1], slow_decay=self._drv8837_slow_decay
            )
            self._drv_right = DRV8837Motor(
                self._drv8837_right_pins[0], self._drv8837_right_pins[1],
                direction=self.motorDir[2], slow_decay=self._drv8837_slow_decay
            )
            self._maze_car = None
            self._hw_allocated = True
        self._sync_boot_cfg()

    def configAllMotorDirs(self, m1_dir=1, m2_dir=-1, m3_dir=-1, m4_dir=1,
                           e1_inv=1, e2_inv=1, e3_inv=1, e4_inv=1):
        """批量设置 M1~M4 电机正反转与编码器正反。"""
        dirs = (m1_dir, m2_dir, m3_dir, m4_dir)
        invs = (e1_inv, e2_inv, e3_inv, e4_inv)
        for i in range(4):
            self.motorDir[i + 1] = _parse_dir(dirs[i], 1)
            self._encoder_invert[i + 1] = _parse_dir(invs[i], 1)
        if self.driver_chip == 'drv8837':
            if self._drv_left is not None:
                self._drv_left.direction = self.motorDir[1]
            if self._drv_right is not None:
                self._drv_right.direction = self.motorDir[2]

    def configDiffMotorDirs(self, left_dir=1, right_dir=-1, left_enc_inv=1, right_enc_inv=1):
        """批量设置当前双轮底盘左右轮电机正反转与编码器正反。"""
        ld = _parse_dir(left_dir, 1)
        rd = _parse_dir(right_dir, -1)
        le = _parse_dir(left_enc_inv, 1)
        re = _parse_dir(right_enc_inv, 1)
        if self.driver_chip == 'drv8837':
            self.motorDir[1] = ld
            self.motorDir[2] = rd
            if self._drv_left is not None:
                self._drv_left.direction = ld
            if self._drv_right is not None:
                self._drv_right.direction = rd
        else:
            self.motorDir[self._left_motor] = ld
            self.motorDir[self._right_motor] = rd
            self._encoder_invert[self._left_motor] = le
            self._encoder_invert[self._right_motor] = re

    def initMotor(self, idx, direction=1, ppr=13, ratio=20.4, invert_encoder=False):
        """
        初始化指定电机参数
        对应积木：配置电机参数 [电机, 方向, 码盘对极, 减速比, 倒置编码]
        """
        self._ensure()
        idx = _parse_motor_idx(idx, 1)
        if idx < 1 or idx > 4:
            return
        self.motorDir[idx] = _parse_dir(direction, 1)
        if isinstance(invert_encoder, str):
            inv_flag = ('倒' in invert_encoder or 'true' in invert_encoder.lower() or '-1' in invert_encoder or invert_encoder.strip() == '1')
        elif isinstance(invert_encoder, (int, float)) and not isinstance(invert_encoder, bool):
            inv_flag = (invert_encoder < 0)
        else:
            inv_flag = bool(invert_encoder)
        self._encoder_invert[idx] = -1 if inv_flag else 1
        ppr = float(ppr) if ppr not in (None, '填入默认值', '') else 13.0
        ratio = float(ratio) if ratio not in (None, '填入默认值', '') else 20.4
        tpr = int(round(ppr * ratio * 4.0))
        if self.ticksPerRev[idx] != tpr:
            self.ticksPerRev[idx] = tpr
        self.ticks_per_rev = float(tpr)
        self._ensure_at8236_channel(idx)
        self._sync_geometry_derived()

    def initChassis(self, left_motor=DIFF_LEFT_MOTOR, right_motor=DIFF_RIGHT_MOTOR,
                    wheel_track=DIFF_WHEEL_TRACK, wheel_circumference=DIFF_WHEEL_CIRCUMFERENCE):
        """
        初始化两轮差速驱动底盘几何尺寸与电机映射
        对应积木：双轮底盘几何配置
        """
        self._ensure()
        lm = _parse_motor_idx(left_motor, DIFF_LEFT_MOTOR)
        rm = _parse_motor_idx(right_motor, DIFF_RIGHT_MOTOR)
        self._left_motor = lm
        self._right_motor = rm
        self.motors = (self._left_motor, self._right_motor)
        self.kind = 'diff'
        if wheel_track not in (None, '填入默认值', ''):
            self._wheel_track = abs(float(wheel_track))
        if wheel_circumference not in (None, '填入默认值', ''):
            self.wheel_circumference = abs(float(wheel_circumference))
        self._sync_active_at8236_channels()
        self._sync_geometry_derived()

    def getBatteryVoltage(self):
        """
        读取电源动力电池电压 (V)
        对应积木：读取电源电压
        """
        return 8.2

    def key_is_pressed(self, key_id=1):
        """按键是否被按下"""
        return self.keys.is_down(key_id)

    def any_key_pressed(self):
        """任意按键是否被按下"""
        return self.keys.is_any_down()

    def wait_press(self, key_id=1, timeout_ms=None):
        """等待按键按下"""
        return self.keys.wait_press(key_id, timeout_ms)

    def checkKeyEvent(self, key=1, event=1):
        """检测按键事件"""
        return self.keys.is_down(key)

    def calibrateButtons(self):
        """按键校准"""
        pass

    def playTone(self, freq=1000, duration=200, count=1, interval=50):
        """蜂鸣器播放音调"""
        self.buzzer.play_tone(int(freq), int(duration), int(count), int(interval))

    def set_rgb_color(self, r, g, b, brightness=None):
        """设置全彩 RGB 颜色"""
        self.rgb.set_color(int(r), int(g), int(b), brightness)

    def set_preset(self, color_name):
        """设置全彩 RGB 预设颜色"""
        self.rgb.set_preset(color_name)

    def setLED(self, brightness=255, duration=200, count=1, interval=200):
        """板载 LED / RGB 提示灯控制"""
        b = int(brightness)
        self.rgb.set_color(b, b, b)
        sleep_ms(int(duration))
        self.rgb.off()

    def getEncoderCount(self, idx):
        """
        获取指定电机的编码器累计脉冲数 (含正反向与倒置修正)
        对应积木：获取编码器计数 [电机]
        """
        if isinstance(idx, str):
            idx = int(idx.upper().replace('M', '').strip())
        idx = int(idx)
        if idx < 1 or idx > 4:
            return 0
        enc = self.encoders[idx]
        if enc is None:
            return 0
        return int(enc.count * self.motorDir[idx] * self._encoder_invert[idx])

    def clearEncoderCount(self, idx):
        """
        清零指定电机的编码器计数
        对应积木：清零编码器 [电机]
        """
        if isinstance(idx, str):
            idx = int(idx.upper().replace('M', '').strip())
        idx = int(idx)
        if 1 <= idx <= 4 and self.encoders[idx] is not None:
            self.encoders[idx].clear()

    def resetEncoder(self):
        """清零所有启用的电机编码器脉冲"""
        for i in (1, 2, 3, 4):
            self.clearEncoderCount(i)

    def initMPU6050(self, sda=None, scl=None, i2c_id=None, i2c=None):
        """
        初始化 MPU6050 姿态传感器
        对应积木：初始化 MPU6050 [SDA引脚, SCL引脚]
        """
        bus_id = int(i2c_id) if i2c_id is not None else int(getattr(self, '_i2c_id', 0))
        sda_pin = int(sda) if sda is not None else int(self.i2c_sda)
        scl_pin = int(scl) if scl is not None else int(self.i2c_scl)
        self._i2c_id = bus_id
        self.i2c_sda = sda_pin
        self.i2c_scl = scl_pin
        return super(Robot, self).initMPU6050(sda=sda_pin, scl=scl_pin, i2c_id=bus_id, i2c=i2c)

    def calibrateMPU6050(self):
        """
        校准 MPU6050 零偏 (保持静止)
        对应积木：校准 MPU6050
        """
        super(Robot, self).calibrateMPU6050(calib_gyro=True, calib_acc=True, settle_ms=500)

    def updateMPU6050(self):
        """
        更新 MPU6050 姿态数据 (在循环或运动内调用)
        对应积木：更新 MPU6050 数据
        """
        super(Robot, self).updateMPU6050()

    def getAngleZ(self):
        """读取物理补偿后的真实航向角 (Yaw)"""
        if self._mpu_init and self.mpu is not None:
            return (self.mpu.angle_z * self.gyro_scale_factor) + self._yaw_offset
        return 0.0

    def resetYaw(self, val=0.0):
        """重置姿态航向角基准偏置 (保留陀螺仪比例系数并同步 MazeCar)"""
        self._diff_base_yaw = None
        self._skid_base_yaw = None
        self._base_yaw_hold = None
        if self._mpu_init and self.mpu is not None:
            self.updateMPU6050()
            self._yaw_offset = float(val) - (self.mpu.angle_z * self.gyro_scale_factor)
        else:
            self._yaw_offset = float(val)
        if getattr(self, '_maze_car', None) is not None:
            self._maze_car._yaw_offset = self._yaw_offset

    def getMPU6050Data(self, data_type="yaw"):
        """
        获取 MPU6050 指定类型的数据
        对应积木：获取 MPU6050 数据 [数据类型]
        """
        t = str(data_type).lower().strip()
        if 'roll' in t or 'x轴角度' in t or t == 'x':
            return self.getAngleX()
        elif 'pitch' in t or 'y轴角度' in t or t == 'y':
            return self.getAngleY()
        elif 'yaw' in t or 'z轴角度' in t or '航向' in t or t == 'z':
            return self.getAngleZ()
        elif 'gyrox' in t or 'x轴角速度' in t:
            return self.getGyroX()
        elif 'gyroy' in t or 'y轴角速度' in t:
            return self.getGyroY()
        elif 'gyroz' in t or 'gz' in t or '角速度' in t or 'z轴角速度' in t:
            return self.getGyroZ()
        elif 'accx' in t or 'x轴加速度' in t:
            return self.getAccX()
        elif 'accy' in t or 'y轴加速度' in t:
            return self.getAccY()
        elif 'accz' in t or 'z轴加速度' in t:
            return self.getAccZ()
        return self.getAngleZ()

    def setMPU6050UpsideDown(self, state='auto'):
        """
        设置 MPU6050 安装方向 ('False'/正常朝上, 'True'/倒置安装, 'auto'/按当前车型默认)。
        配对后固定保证 逆时针左转=+Yaw / 顺时针右转=-Yaw，并在切换时同步校正零偏符号与 MazeCar。
        """
        if state is None or (isinstance(state, str) and state.lower().strip() in ('', 'auto', 'default', '当前', '车型默认')):
            prof = CHASSIS_PROFILES.get(getattr(self, '_profile_key_cur', self.kind), {})
            new_ud = bool(prof.get('mpu_upside_down', False))
        elif isinstance(state, str):
            new_ud = state.lower().strip() in ('true', '1', 'yes', 'on', '倒置', '反装')
        else:
            new_ud = bool(state)
        super(Robot, self).setMPU6050UpsideDown(new_ud)
        if getattr(self, '_maze_car', None) is not None and getattr(self._maze_car, 'mpu', None) is not None:
            self._maze_car.mpu.upside_down = new_ud

    # ------------------------------------------------------------------------
    # 第二页：电机控制 (普通轮子 / 差速驱动)
    # ------------------------------------------------------------------------
    def setStopMode(self, mode="coast"):
        """
        设置电机停止模式为滑行(Coast)或刹车(Brake)
        对应积木：设置电机停止模式为__
        """
        m = str(mode).lower()
        if 'brake' in m or '刹车' in m or '保持' in m:
            self._brake_mode = "brake"
            self.setStopLock(True)
        else:
            self._brake_mode = "coast"
            self.setStopLock(False)

    set_stop_mode = setStopMode

    def setDeadzoneComp(self, left=0, right=0):
        """
        设置左右轮起转死区补偿
        对应积木：设置死区补偿 左轮__ 右轮__
        """
        self._deadzone_comp_left = int(left)
        self._deadzone_comp_right = int(right)
        self.deadzone_comp['left'] = int(left)
        self.deadzone_comp['right'] = int(right)
        if self._left_motor in self.min_run_per_motor:
            self.min_run_per_motor[self._left_motor] += int(left)
        if self._right_motor in self.min_run_per_motor:
            self.min_run_per_motor[self._right_motor] += int(right)

    set_deadzone_comp = setDeadzoneComp

    def _parse_speed_target(self, target='chassis'):
        """解析最低速度标定对象 ('chassis' 或电机通道 '1'~'4'/'M1'~'M4')。"""
        s = str(target).strip().lower()
        if s in ('chassis', 'all', 'car', 'auto', '底盘', '整车', '当前底盘'):
            if self.kind == 'diff':
                return 'chassis', (self._left_motor, self._right_motor)
            return 'chassis', (self._lf_motor, self._rf_motor, self._lr_motor, self._rr_motor)
        m_str = s.replace('m', '').strip()
        try:
            idx = int(m_str)
        except Exception:
            idx = 1
        idx = int(_clamp(idx, 1, 4))
        return idx, (idx,)

    def _probe_min_speed_once(
        self, motors, pct, is_chassis=False,
        min_ticks=15, hold_ms=320, settle_ms=140, loop_wait=True
    ):
        """以原始底层 PWM 单步试探目标电机/底盘在指定百分比速度下是否稳定克服静摩擦连续转动。"""
        left_set = {self._left_motor} if self.kind == 'diff' else {self._lf_motor, self._lr_motor}
        pwm = max(1, int(round(float(pct) * 10.0)))
        half = max(0, int(hold_ms) // 2)
        rest = max(0, int(hold_ms) - half)
        min_req = max(1, int(min_ticks))

        self._raw_motor_bypass = True
        try:
            for m in motors:
                self.motorRun(m, 0)
            if loop_wait and settle_ms > 0:
                time.sleep_ms(int(settle_ms))
            start = {m: self.getEncoderCount(m) for m in motors}
            for m in motors:
                s_pwm = (-pwm if (is_chassis and m in left_set) else pwm)
                self.motorRun(m, s_pwm)
            if loop_wait and half > 0:
                time.sleep_ms(half)
            mid_d = {m: abs(self.getEncoderCount(m) - start[m]) for m in motors}
            if loop_wait and rest > 0:
                time.sleep_ms(rest)
            end_d = {m: abs(self.getEncoderCount(m) - start[m]) for m in motors}
        finally:
            for m in motors:
                self.motorRun(m, 0)
            self._raw_motor_bypass = False

        passed = True
        for m in motors:
            if end_d[m] < min_req:
                passed = False
                break
            if loop_wait and half > 0 and end_d[m] <= mid_d[m] and end_d[m] < min_req * 2:
                passed = False
                break
        return passed, end_d

    def set_min_run_speed(self, target='chassis', speed_pct=9.0, save=False):
        """手动设置当前底盘或指定电机的物理最低运行速度 (%)，支持低至 0.1%，无编码器车型专用。"""
        tgt, motors = self._parse_speed_target(target)
        pct = round(_clamp(abs(float(speed_pct)), 0.1, 100.0), 1)
        pwm = max(1, int(round(pct * 10.0)))
        if tgt == 'chassis':
            self.min_run = pwm
            for m in motors:
                self.min_run_per_motor[m] = pwm
            self._min_start_speed = float(pwm)
        else:
            self.min_run_per_motor[tgt] = pwm
        if save:
            self.save_calibration()
        return pct

    def get_min_run_speed(self, target='chassis'):
        """读取当前底盘或指定电机的物理最低运行速度 (%)，精度 0.1%。"""
        tgt, _ = self._parse_speed_target(target)
        if tgt == 'chassis':
            val = float(getattr(self, 'min_run', CONFIG_MIN_RUN_SPEED))
        else:
            val = float(self.min_run_per_motor.get(tgt, getattr(self, 'min_run', CONFIG_MIN_RUN_SPEED)))
        return round(_clamp(val / 10.0, 0.1, 100.0), 1)

    def auto_calibrate_min_speed(
        self, target='chassis', bind='wheels', save=False,
        max_pct=35.0, min_ticks=15, hold_ms=320, settle_ms=140,
        speeds=None, loop_wait=True
    ):
        """
        编码器自动测定最低移动速度 (%):
          - 默认采用「0.1% 起粗探 + 0.1% 回扫精测」策略，一旦持续脉冲达到门槛立即刹车停止
          - 可选自动绑定到对应轮子 (min_run / min_run_per_motor) 与旋转/平移配置 ID 1~6，并可选写盘保存
          - 无编码器通道（如 DRV8837）安全提示人工测定并直接返回 0.0，绝不损坏原有参数
        """
        tgt, motors = self._parse_speed_target(target)
        is_chassis = (tgt == 'chassis')
        if getattr(self, 'driver_chip', 'at8236') == 'drv8837':
            print("[测速] DRV8837 迷宫板无编码器，请人工实测后使用【手动设置最低速度】积木。")
            return 0.0

        has_all_enc = all(self.encoders[m] is not None for m in motors)
        if not has_all_enc:
            print("[测速] 电机 %s 未接入编码器（无编码器通道请人工确定），已跳过测速。" % (motors,))
            return 0.0

        ceil_pct = round(_clamp(float(max_pct), 0.1, 100.0), 1)
        result_pct = 0.0

        if speeds is not None:
            if isinstance(speeds, str):
                raw_items = [x.strip() for x in speeds.replace('，', ',').replace(';', ',').split(',') if x.strip()]
                cand = [round(_clamp(float(x), 0.1, 100.0), 1) for x in raw_items]
            else:
                cand = [round(_clamp(float(x), 0.1, 100.0), 1) for x in speeds]
            cand = sorted(set(cand))
            for pct in cand:
                ok, deltas = self._probe_min_speed_once(
                    motors, pct, is_chassis=is_chassis,
                    min_ticks=min_ticks, hold_ms=hold_ms, settle_ms=settle_ms, loop_wait=loop_wait
                )
                print("[测速] %.1f%% (PWM=%d) -> 脉冲=%s -> %s" % (
                    pct, max(1, int(round(pct * 10.0))), deltas, "达标" if ok else "不足"
                ))
                if ok:
                    result_pct = pct
                    break
        else:
            coarse_base = (
                0.1, 0.5, 1.0, 2.0, 3.0, 4.0, 5.0, 6.5, 8.0, 10.0,
                12.0, 14.0, 16.0, 19.0, 22.0, 26.0, 30.0, 35.0, 40.0, 50.0, 65.0, 80.0, 100.0
            )
            coarse = [s for s in coarse_base if s <= ceil_pct]
            if not coarse or coarse[0] > 0.1:
                coarse.insert(0, 0.1)
            if coarse[-1] < ceil_pct:
                coarse.append(ceil_pct)

            last_fail = 0.0
            hit = None
            for pct in coarse:
                ok, deltas = self._probe_min_speed_once(
                    motors, pct, is_chassis=is_chassis,
                    min_ticks=min_ticks, hold_ms=hold_ms, settle_ms=settle_ms, loop_wait=loop_wait
                )
                print("[测速-粗探] %.1f%% (PWM=%d) -> 脉冲=%s -> %s" % (
                    pct, max(1, int(round(pct * 10.0))), deltas, "达标" if ok else "未达标"
                ))
                if ok:
                    hit = pct
                    break
                last_fail = pct

            if hit is not None:
                if hit <= 0.1 or last_fail <= 0.0:
                    result_pct = round(hit, 1)
                else:
                    result_pct = round(hit, 1)
                    cur = round(last_fail + 0.1, 1)
                    while cur < hit - 1e-6:
                        ok, deltas = self._probe_min_speed_once(
                            motors, cur, is_chassis=is_chassis,
                            min_ticks=min_ticks, hold_ms=hold_ms, settle_ms=settle_ms, loop_wait=loop_wait
                        )
                        print("[测速-精扫] %.1f%% (PWM=%d) -> 脉冲=%s -> %s" % (
                            cur, max(1, int(round(cur * 10.0))), deltas, "命中!" if ok else "不足"
                        ))
                        if ok:
                            result_pct = round(cur, 1)
                            break
                        cur = round(cur + 0.1, 1)

        if result_pct <= 0.0:
            print("[测速] 直至上限 %.1f%% 仍未满足持续转动门槛 (%d ticks)" % (ceil_pct, int(min_ticks)))
            return 0.0

        print("[测速] 测得 %s 最低稳定移动速度 = %.1f%% (PWM=%d)" % (
            '底盘整体' if is_chassis else ('M%d' % tgt), result_pct, max(1, int(round(result_pct * 10.0)))
        ))

        b = str(bind or 'wheels').lower().strip()
        if b not in ('none', 'false', '0', 'off', '不绑定', '仅测试不绑定'):
            self.set_min_run_speed(tgt, result_pct, save=False)
            bind_rot = None
            bind_mov = None
            if b.startswith('rotate_'):
                bind_rot = _parse_rotate_id(b.split('_', 1)[1], 1)
            elif b.startswith('move_'):
                bind_mov = _parse_rotate_id(b.split('_', 1)[1], 1)
            elif b.startswith('all_') or b.startswith('both_'):
                pid = _parse_rotate_id(b.split('_', 1)[1], 1)
                bind_rot = pid
                bind_mov = pid
            if bind_rot is not None:
                cur_r = self.get_rotate_profile(bind_rot)
                self.set_rotate_profile(
                    bind_rot, mode=cur_r['mode'],
                    max_pct=max(cur_r['max_pct'], result_pct),
                    min_pct=max(cur_r['min_pct'], result_pct),
                    decel_pct=cur_r['decel_pct'], tol_deg=cur_r['tol_deg'],
                    linear_decel=cur_r['linear_decel'], end_min_pct=result_pct,
                )
            if bind_mov is not None:
                cur_m = self.get_move_profile(bind_mov)
                self.set_move_profile(
                    bind_mov, linear_decel=cur_m['linear_decel'],
                    accel_mm=cur_m['accel_mm'], decel_pct=cur_m['decel_pct'],
                    decel_start_pct=cur_m['decel_start_pct'],
                    end_min_pct=result_pct, brake_mode=cur_m['brake_mode'],
                )
            if save:
                self.save_calibration()

        return round(float(result_pct), 1)

    setMinRunSpeed = set_min_run_speed
    getMinRunSpeed = get_min_run_speed
    autoCalibrateMinSpeed = auto_calibrate_min_speed
    calibrateMinSpeed = auto_calibrate_min_speed

    def motorRun(self, idx, speed):
        """底层开环下发单轮动力 (自动适配 AT8236 与 DRV8837)"""
        idx = int(idx)
        if getattr(self, 'driver_chip', 'at8236') == 'drv8837':
            pct = _clamp(float(speed) * 100.0 / float(SPEED_MAX), -100.0, 100.0)
            if idx == self._left_motor or idx == 1:
                if self._drv_left is not None:
                    self._drv_left.set_speed(pct)
            elif idx == self._right_motor or idx == 2:
                if self._drv_right is not None:
                    self._drv_right.set_speed(pct)
            return

        if 1 <= idx <= 4:
            self._ensure_at8236_channel(idx)
        if speed == 0:
            super(Robot, self).motorRun(idx, 0)
            return
        if not getattr(self, '_raw_motor_bypass', False):
            if speed > 0:
                comp = self.motor_comp_fwd.get(idx, 0)
                comp_spd = min(SPEED_MAX, speed + comp)
            else:
                comp = self.motor_comp_bwd.get(idx, 0)
                comp_spd = max(-SPEED_MAX, speed - comp)
        else:
            comp_spd = speed
        super(Robot, self).motorRun(idx, comp_spd)

    def motorStop(self, idx):
        """停止单个电机（根据停止模式选择刹车或滑行）"""
        idx = int(idx)
        if getattr(self, 'driver_chip', 'at8236') == 'drv8837':
            use_brake = (getattr(self, '_brake_mode', 'coast') == 'brake') or getattr(self, '_stop_lock', False)
            drv = self._drv_left if (idx == self._left_motor or idx == 1) else (
                self._drv_right if (idx == self._right_motor or idx == 2) else None
            )
            if drv is not None:
                drv.brake() if use_brake else drv.coast()
            return
        super(Robot, self).motorStop(idx)

    def _apply_smooth_speeds(self, target_speeds):
        """平滑更新多电机输出 (梯形加减速斜率限制)"""
        if not getattr(self, '_smooth_drive_enabled', True):
            for i, spd in target_speeds.items():
                self.motorRun(i, spd)
                self._current_wheel_pwm[i] = spd
            return

        max_diff = 0
        for i, tgt in target_speeds.items():
            cur = self._current_wheel_pwm.get(i, 0)
            diff = abs(tgt - cur)
            if diff > max_diff:
                max_diff = diff

        if max_diff <= 0:
            return

        step_limit = getattr(self, '_smooth_accel', 25)
        steps = min(10, max(1, int(max_diff / step_limit)))
        for s in range(1, steps + 1):
            for i, tgt in target_speeds.items():
                cur = self._current_wheel_pwm.get(i, 0)
                v = int(cur + (tgt - cur) * s / steps)
                self.motorRun(i, v)
            if steps > 1:
                time.sleep_ms(10)

        for i, tgt in target_speeds.items():
            self.motorRun(i, tgt)
            self._current_wheel_pwm[i] = tgt

    def set_smooth_drive(self, enable=True, accel=25):
        """设置底盘平滑加减速模式"""
        self._smooth_drive_enabled = bool(enable)
        self._smooth_accel = max(5, int(accel))

    def emergency_stop(self):
        """底盘紧急制动：立即断电抱闸 (不经过缓停)"""
        self._diff_base_yaw = None
        self._skid_base_yaw = None
        self._base_yaw_hold = None
        if getattr(self, 'driver_chip', 'at8236') == 'drv8837':
            if self._drv_left is not None:
                self._drv_left.brake()
            if self._drv_right is not None:
                self._drv_right.brake()
        else:
            for i in range(1, 7):
                self.motorStop(i)
                self._is_moving[i] = False
                self._pos_control[i] = False
                self._speed_control[i] = False
        if hasattr(self, '_current_wheel_pwm'):
            for i in self._current_wheel_pwm:
                self._current_wheel_pwm[i] = 0
        if hasattr(self, 'rgb') and self.rgb:
            self.rgb.red()

    def allStop(self, immediate=False):
        """停止全部电机 (默认平滑缓停，immediate=True 时急停；兼容 AT8236 与 DRV8837)"""
        self._diff_base_yaw = None
        self._skid_base_yaw = None
        self._base_yaw_hold = None
        if getattr(self, 'driver_chip', 'at8236') == 'drv8837':
            use_brake = immediate or (getattr(self, '_brake_mode', 'coast') == 'brake') or getattr(self, '_stop_lock', False)
            for drv in (self._drv_left, self._drv_right):
                if drv is not None:
                    drv.brake() if use_brake else drv.coast()
            if hasattr(self, '_current_wheel_pwm'):
                for i in self._current_wheel_pwm:
                    self._current_wheel_pwm[i] = 0
            return

        if not immediate and getattr(self, '_smooth_drive_enabled', True):
            active = {i: 0 for i in (1, 2, 3, 4) if getattr(self, '_current_wheel_pwm', {}).get(i, 0) != 0}
            if active:
                self._apply_smooth_speeds(active)
        super(Robot, self).allStop()
        if hasattr(self, '_current_wheel_pwm'):
            for i in self._current_wheel_pwm:
                self._current_wheel_pwm[i] = 0

    def drive_straight_heading(self, speed_pct=40):
        """锁定当前偏航角闭环直线巡航（自动适配当前底盘车型）"""
        if self.kind == 'diff':
            self.diffDrive(speed_pct, speed_pct, closed_loop=True, lock_heading=True)
        elif self.kind == 'skid':
            self.skidDrive(speed_pct, speed_pct, closed_loop=True, lock_heading=True)
        else:
            self.mecanumMove("前进", speed_pct=speed_pct, closed_loop=True)

    def configMotorPins(self, idx, in1, in2, enc_a=None, enc_b=None, invert=None, motor_dir=None, enc_invert=None):
        """自定义配置指定电机 PWM 引脚、编码器引脚与方向极性"""
        idx = _parse_motor_idx(idx, 1)
        if idx < 1 or idx > 4:
            return
        if motor_dir is not None:
            self.motorDir[idx] = _parse_dir(motor_dir, 1)
        elif invert is not None:
            inv_flag = _parse_dir(invert, 1) < 0 if not isinstance(invert, bool) else invert
            self.motorDir[idx] = -1 if inv_flag else 1
        if enc_invert is not None:
            self._encoder_invert[idx] = _parse_dir(enc_invert, 1)

        cur_pins = self._motor_pins.get(idx, DEFAULT_AT8236_PINS[idx])
        ea_pin = int(enc_a) if enc_a is not None else cur_pins[2]
        eb_pin = int(enc_b) if enc_b is not None else cur_pins[3]
        self._motor_pins[idx] = (int(in1), int(in2), ea_pin, eb_pin)

        if _HAS_MACHINE and self.driver_chip == 'at8236':
            self._init_at8236_channel(idx)
        print("[Robot] 电机 M%d 引脚已重置: IN=(%s,%s), ENC=(%s,%s), dir=%+d, enc=%+d" % (
            idx, in1, in2, ea_pin, eb_pin, self.motorDir[idx], self._encoder_invert[idx]
        ))
        self._sync_boot_cfg()

    def enable_battery_guard(self, threshold_v=6.8):
        """启动低电量守护检测"""
        self._battery_guard_enabled = True
        self._battery_threshold = float(threshold_v)
        v = self.getBatteryVoltage()
        if v < self._battery_threshold:
            self.emergency_stop()
            if hasattr(self, 'buzzer') and self.buzzer:
                self.buzzer.alert()
            return False
        return True

    # 别名兼容
    setSmoothDrive = set_smooth_drive
    emergencyStop = emergency_stop
    reset_yaw = resetYaw
    config_motor_pins = configMotorPins
    enableBatteryGuard = enable_battery_guard
    driveStraightHeading = drive_straight_heading

    def motorRunPct(self, idx, speed_pct):
        """
        开环/常规单轮按百分比速度输出 (-100% ~ 100%)
        对应积木：电机__速度__%（正前负后）
        """
        if isinstance(idx, str):
            idx_u = idx.upper().strip()
            if 'MD1' in idx_u or 'DM1' in idx_u:
                idx = 5
            elif 'MD2' in idx_u or 'DM2' in idx_u:
                idx = 6
            else:
                idx = int(idx_u.replace('M', ''))
        speed_pct = float(speed_pct)
        pwm = int(_clamp(speed_pct * 10.0, -SPEED_MAX, SPEED_MAX))
        self.motorRun(int(idx), pwm)

    def play_preset_tone(self, tone_name='success'):
        """播放预设提示音效"""
        t = str(tone_name).lower().strip()
        if t in ('success', '开机成功', '1'):
            self.buzzer.success()
        elif t in ('beep', 'confirm', '确认', '2'):
            self.buzzer.beep(1500, 100)
        elif t in ('alarm', 'alert', 'warning', '报警', '3'):
            self.buzzer.alert()
        elif t in ('celebrate', 'cheer', '欢呼', '4'):
            self.buzzer.tone(523, 100)
            self.buzzer.tone(659, 100)
            self.buzzer.tone(784, 150)
            self.buzzer.tone(1046, 250)
        else:
            self.buzzer.beep(1000, 100)

    def motorRunSpeedPID(self, idx, speed_pct):
        """
        闭环单轮按百分比恒速运转
        对应积木：电机__速度__%（正前负后）（闭环）
        """
        if isinstance(idx, str):
            idx = int(idx.upper().replace('M', '').strip())
        idx = int(idx)
        if 1 <= idx <= 4:
            self._ensure_at8236_channel(idx)
        speed_pct = float(speed_pct)
        # 额定最高转速约 300 RPM
        rpm = (speed_pct / 100.0) * 300.0
        self.motorSpeed(idx, rpm)

    def motorRunDistance(self, idx, speed_pct, distance_mm, closed_loop=False, timeout_ms=None):
        """
        单轮运行指定距离 (mm)
        对应积木：电机__速度__%__距离__mm (开环/闭环)
        """
        if isinstance(idx, str):
            idx = int(idx.upper().replace('M', '').strip())
        idx = int(idx)
        if 1 <= idx <= 4:
            self._ensure_at8236_channel(idx)
        distance_mm = float(distance_mm)
        speed_pct = float(speed_pct)
        if timeout_ms is None:
            timeout_ms = max(5000, int(abs(distance_mm) * 40))

        is_reverse = (speed_pct < 0) ^ (distance_mm < 0)
        target_ticks = abs(int(distance_mm * self.ticks_per_mm))
        start_tick = self.getEncoderCount(idx)
        eff_min = max(1, int(self.min_run_per_motor.get(idx, self.min_run)))
        pwm_cmd = int(_clamp(round(abs(speed_pct) * 10.0), eff_min, SPEED_MAX))
        if is_reverse:
            pwm_cmd = -pwm_cmd

        t0 = _now()
        while _elapsed(t0) < timeout_ms:
            if not _HAS_MACHINE and self.encoders[idx] is None:
                break
            traveled_ticks = abs(self.getEncoderCount(idx) - start_tick)
            remain_ticks = target_ticks - traveled_ticks
            if remain_ticks <= 0:
                break
            if closed_loop:
                cur_mm = traveled_ticks / self.ticks_per_mm
                rem_mm = remain_ticks / self.ticks_per_mm
                cur_v = compute_profile_speed(cur_mm, rem_mm, abs(distance_mm), abs(pwm_cmd), eff_min)
                self.motorRun(idx, -cur_v if is_reverse else cur_v)
            else:
                self.motorRun(idx, pwm_cmd)
            time.sleep_ms(15)

        self.motorRun(idx, 0)

    def diffStop(self, brake=None):
        """停止两轮差速驱动轮（DRV8837 支持显式 11 刹车 / 00 滑行）"""
        self._diff_base_yaw = None
        if getattr(self, 'driver_chip', 'at8236') == 'drv8837':
            if brake is None:
                use_brake = (getattr(self, '_brake_mode', 'coast') == 'brake') or getattr(self, '_stop_lock', False)
            else:
                use_brake = bool(brake)
            for drv in (self._drv_left, self._drv_right):
                if drv is not None:
                    drv.brake() if use_brake else drv.coast()
            return
        self.motorStop(self._left_motor) if brake else self.motorRun(self._left_motor, 0)
        self.motorStop(self._right_motor) if brake else self.motorRun(self._right_motor, 0)

    def diffDrive(self, left_spd_pct, right_spd_pct, closed_loop=False, use_mpu=False, use_encoder=False, lock_heading=None):
        """
        双轮差速直行或差速转弯控制（自动适配 AT8236 与 DRV8837）
        """
        spd_l = int(_clamp(float(left_spd_pct) * 10.0, -SPEED_MAX, SPEED_MAX))
        spd_r = int(_clamp(float(right_spd_pct) * 10.0, -SPEED_MAX, SPEED_MAX))

        if lock_heading is None:
            lock_heading = bool(closed_loop)

        if not closed_loop:
            self._diff_base_yaw = None
            if getattr(self, 'driver_chip', 'at8236') == 'drv8837':
                self.motorRun(self._left_motor, spd_l)
                self.motorRun(self._right_motor, spd_r)
            else:
                self._apply_smooth_speeds({
                    self._left_motor: spd_l,
                    self._right_motor: spd_r
                })
            return

        # 闭环控制
        if (lock_heading or use_mpu) and self._mpu_init:
            self.updateMPU6050()
            if self._diff_base_yaw is None:
                self._diff_base_yaw = self.getAngleZ()
            yaw_err = _wrap_deg(self._diff_base_yaw - self.getAngleZ())
            yaw_corr = _clamp(yaw_err * 8.0, -250.0, 250.0)
            spd_l = int(_clamp(spd_l - yaw_corr, -SPEED_MAX, SPEED_MAX))
            spd_r = int(_clamp(spd_r + yaw_corr, -SPEED_MAX, SPEED_MAX))

        if use_encoder and getattr(self, 'driver_chip', 'at8236') != 'drv8837':
            enc_l = abs(self.getEncoderCount(self._left_motor))
            enc_r = abs(self.getEncoderCount(self._right_motor))
            err_sync = (enc_l - enc_r) * SYNC_KP
            spd_l = int(_clamp(spd_l - err_sync, -SPEED_MAX, SPEED_MAX))
            spd_r = int(_clamp(spd_r + err_sync, -SPEED_MAX, SPEED_MAX))

        self.motorRun(self._left_motor, spd_l)
        self.motorRun(self._right_motor, spd_r)

    def drive_heading(self, speed_pct, target_deg=None, kp=2.0, max_corr=30.0):
        """单步航向锁直行纠偏（特别适合 DRV8837 迷宫循环调用，也兼容 AT8236）。"""
        if target_deg is not None:
            self._diff_base_yaw = float(target_deg)
        elif self._diff_base_yaw is None and self._mpu_init:
            self.updateMPU6050()
            self._diff_base_yaw = self.getAngleZ()

        if not self._mpu_init or self._diff_base_yaw is None:
            self.diffDrive(speed_pct, speed_pct, closed_loop=False)
            return 0.0

        self.updateMPU6050()
        err = _wrap_deg(self._diff_base_yaw - self.getAngleZ())
        corr = _clamp(float(kp) * err, -abs(float(max_corr)), abs(float(max_corr)))
        l_pct = _clamp(float(speed_pct) - corr, -100.0, 100.0)
        r_pct = _clamp(float(speed_pct) + corr, -100.0, 100.0)
        self.diffDrive(l_pct, r_pct, closed_loop=False)
        return err

    def _finish_distance_stop(self, motors, reverse_signs, last_spd_pwm, brake_mode='brake', loop_ms=15):
        """统一定距运动到站停稳：支持短路抱闸（温和精准）与自适应反接制动（高速防过冲）。"""
        if brake_mode == 'reverse' and abs(int(last_spd_pwm)) > 120:
            opp_mag = int(_clamp(round(abs(float(last_spd_pwm)) * 0.4), 20, 160))
            for m, s in zip(motors, reverse_signs):
                self.motorRun(m, int(s * opp_mag))
            if loop_ms > 0:
                time.sleep_ms(22)
        for m in motors:
            self.motorRun(m, 0)
            if hasattr(self, '_current_wheel_pwm'):
                self._current_wheel_pwm[m] = 0

    def _run_open_distance(self, motors, distance_mm, speed_pct, cfg, is_reverse, timeout_ms=None, loop_ms=15):
        """双轮 / 四驱共用开环编码器定距曲线推进器，遵守平移配置 ID 1~6。"""
        dist = abs(float(distance_mm))
        if dist < 0.1 or self.ticks_per_mm <= 0:
            self._finish_distance_stop(motors, [0 for _ in motors], 0, brake_mode='brake', loop_ms=loop_ms)
            return

        min_pwm = max(1, int(round(cfg['end_min_pct'] * 10.0)))
        speed_pwm = int(_clamp(round(abs(float(speed_pct)) * 10.0), min_pwm, SPEED_MAX))
        v_decel_start = int(round(cfg['decel_start_pct'] * 10.0))
        target_ticks = max(1, int(dist * self.ticks_per_mm))
        start_ticks = {m: self.getEncoderCount(m) for m in motors}
        has_enc = any(self.encoders[m] is not None for m in motors)

        t0 = _now()
        timeout = timeout_ms or max(5000, int(dist * 35))
        last_cmd = speed_pwm
        while _elapsed(t0) < timeout:
            if not _HAS_MACHINE and not has_enc:
                break
            traveled = sum(abs(self.getEncoderCount(m) - start_ticks[m]) for m in motors) / float(len(motors))
            remain_ticks = target_ticks - traveled
            if remain_ticks <= 0:
                self._finish_distance_stop(
                    motors, [1 if is_reverse else -1 for _ in motors],
                    last_cmd, brake_mode=cfg['brake_mode'], loop_ms=loop_ms
                )
                return
            cur_mm = traveled / self.ticks_per_mm
            rem_mm = remain_ticks / self.ticks_per_mm
            spd = compute_profile_speed(
                cur_mm, rem_mm, dist, speed_pwm,
                v_min=min_pwm, accel_dist=cfg['accel_mm'],
                decel_pct=cfg['decel_pct'], linear_decel=cfg['linear_decel'],
                v_decel_start=v_decel_start
            )
            cmd_pwm = -spd if is_reverse else spd
            last_cmd = cmd_pwm
            for m in motors:
                self.motorRun(m, cmd_pwm)
            if loop_ms > 0:
                time.sleep_ms(loop_ms)

        self._finish_distance_stop(motors, [0 for _ in motors], 0, brake_mode='brake', loop_ms=loop_ms)

    def diffDriveDistance(self, speed_pct, distance_mm, closed_loop=False, use_mpu=False, use_encoder=False, timeout_ms=None, profile_id=1, loop_ms=15):
        """
        双轮直行指定距离 (mm)，支持绑定平移参数配置 ID 1~6（0.1% 精度及线性减速/制动模式）
        """
        distance_mm = float(distance_mm)
        speed_pct = float(speed_pct)
        is_reverse = (speed_pct < 0) ^ (distance_mm < 0)
        cfg = self.get_move_profile(profile_id)
        min_spd = max(1, int(round(cfg['end_min_pct'] * 10.0)))
        speed_pwm = int(_clamp(round(abs(speed_pct) * 10.0), min_spd, SPEED_MAX))

        # DRV8837 无编码器扩展板：采用时间估算 + 可选 MPU 航向锁定
        if getattr(self, 'driver_chip', 'at8236') == 'drv8837' or self.ticks_per_mm <= 0:
            est_mm_s = max(80.0, abs(speed_pct) * 3.0)
            dur_ms = int(abs(distance_mm) / est_mm_s * 1000.0)
            cmd_pct = -abs(speed_pct) if is_reverse else abs(speed_pct)
            base_yaw = None
            if closed_loop and self._mpu_init:
                self.updateMPU6050()
                base_yaw = self.getAngleZ()
            t0 = _now()
            while _elapsed(t0) < dur_ms:
                if not _HAS_MACHINE:
                    break
                if base_yaw is not None:
                    self.drive_heading(cmd_pct, target_deg=base_yaw)
                else:
                    self.diffDrive(cmd_pct, cmd_pct, closed_loop=False)
                time.sleep_ms(15)
            self.diffStop(brake=True)
            return

        if closed_loop:
            target_dist = -abs(distance_mm) if is_reverse else abs(distance_mm)
            return self.drive_straight(target_dist, speed_pwm=speed_pwm, timeout_ms=timeout_ms, profile_id=profile_id, loop_ms=loop_ms)

        self._run_open_distance(
            (self._left_motor, self._right_motor),
            distance_mm, speed_pct, cfg, is_reverse, timeout_ms=timeout_ms, loop_ms=loop_ms
        )

    diff_stop = diffStop
    diff_stop_pid = diffStop
    diffStopPID = diffStop
    allStopPID = allStop

    def motorStopPID(self, idx):
        self.motorStop(idx)

    def diff_straight_open(self, speed):
        """直行速度__% (开环)"""
        self.diffDrive(speed, speed, closed_loop=False)

    def diff_straight_dist_open(self, speed, dist_mm):
        """直行__速度__%__距离__mm (开环)"""
        self.diffDriveDistance(speed, dist_mm, closed_loop=False)

    def diff_drive(self, left_speed=0, right_speed=0):
        """差速转弯 左轮速度__% 右轮速度__% (开环)"""
        self.diffDrive(left_speed, right_speed, closed_loop=False)

    def motorRunDistancePID(self, idx, speed, dist_mm):
        """闭环单轮定距运行"""
        self.motorRunDistance(idx, speed, dist_mm)

    def diff_straight_pid(self, speed, use_mpu=True, use_enc=True):
        """直行速度__%（闭环融合）"""
        self.diffDrive(speed, speed, closed_loop=True, use_mpu=use_mpu, use_encoder=use_enc)

    def diff_straight_dist_pid(self, speed, dist_mm, use_mpu=True, use_enc=True):
        """直行__速度__%__距离__mm（闭环高精规划）"""
        self.diffDriveDistance(speed, dist_mm, closed_loop=True, use_mpu=use_mpu, use_encoder=use_enc)

    def diff_drive_pid(self, left_speed=0, right_speed=0):
        """差速转弯 左轮速度__% 右轮速度__%（闭环）"""
        self.diffDrive(left_speed, right_speed, closed_loop=True)

    def diffSpinContinuous(self, speed_pct=40, direction=1):
        """双轮持续原地自转 (direction: 1 顺时针右转, -1 逆时针左转)"""
        spd = abs(float(speed_pct))
        if direction > 0:
            self.diffDrive(spd, -spd)
        else:
            self.diffDrive(-spd, spd)

    # ------------------------------------------------------------------------
    # 3. 四轮普通驱动底盘控制 (4WD Skid-Steer / 滑移转向)
    # 左侧轮组: M3(左前 LF) + M2(左后 LR)
    # 右侧轮组: M4(右前 RF) + M1(右后 RR)
    # ------------------------------------------------------------------------
    def skidDrive(self, left_speed=50, right_speed=50, closed_loop=False, lock_heading=False):
        """
        四驱普通轮直行或差速转弯控制
        对应积木：四驱直行速度__% / 四驱差速转弯 左__% 右__%
        """
        spd_l = int(_clamp(float(left_speed) * 10.0, -SPEED_MAX, SPEED_MAX))
        spd_r = int(_clamp(float(right_speed) * 10.0, -SPEED_MAX, SPEED_MAX))

        if (closed_loop or lock_heading) and self._mpu_init:
            self.updateMPU6050()
            base_yaw = getattr(self, '_skid_base_yaw', None)
            if base_yaw is None:
                base_yaw = self.getAngleZ()
                self._skid_base_yaw = base_yaw
            yaw_err = base_yaw - self.getAngleZ()
            yaw_corr = yaw_err * 6.5
            spd_l = int(_clamp(spd_l - yaw_corr, -SPEED_MAX, SPEED_MAX))
            spd_r = int(_clamp(spd_r + yaw_corr, -SPEED_MAX, SPEED_MAX))
        else:
            self._skid_base_yaw = None

        self._apply_smooth_speeds({
            self._lf_motor: spd_l,
            self._lr_motor: spd_l,
            self._rf_motor: spd_r,
            self._rr_motor: spd_r
        })

    def skidDriveDistance(self, speed_pct, distance_mm, closed_loop=True, timeout_ms=None, profile_id=1, loop_ms=15):
        """
        四驱普通轮定距直行/倒车（支持绑定平移参数配置 ID 1~6）
        对应积木：四驱直行__速度__%__距离__mm
        """
        is_reverse = (speed_pct < 0) ^ (distance_mm < 0)
        distance_mm = float(distance_mm)
        speed_pct = float(speed_pct)
        cfg = self.get_move_profile(profile_id)
        min_spd = max(1, int(round(cfg['end_min_pct'] * 10.0)))
        speed_pwm = int(_clamp(round(abs(speed_pct) * 10.0), min_spd, SPEED_MAX))

        if closed_loop:
            target_dist = -abs(distance_mm) if is_reverse else abs(distance_mm)
            return self.drive_straight(target_dist, speed_pwm=speed_pwm, timeout_ms=timeout_ms, profile_id=profile_id, loop_ms=loop_ms)

        motors = (self._lf_motor, self._lr_motor, self._rf_motor, self._rr_motor)
        self._run_open_distance(motors, distance_mm, speed_pct, cfg, is_reverse, timeout_ms=timeout_ms, loop_ms=loop_ms)

    def skidSpinContinuous(self, speed_pct=40, direction=1):
        """四驱持续原地自转 (direction: 1 顺时针右转, -1 逆时针左转)"""
        spd = abs(float(speed_pct))
        if direction > 0:
            self.skidDrive(spd, -spd)
        else:
            self.skidDrive(-spd, spd)

    def skidStop(self, mode='brake'):
        """四驱停止运动"""
        self.allStop()

    def mecanumSpinContinuous(self, speed_pct=40, direction=1):
        """麦轮持续原地自转 (direction: 1 顺时针右转, -1 逆时针左转)"""
        spd = abs(float(speed_pct))
        if direction > 0:
            self.motorRun(self._lf_motor, spd * 10)
            self.motorRun(self._lr_motor, spd * 10)
            self.motorRun(self._rf_motor, -spd * 10)
            self.motorRun(self._rr_motor, -spd * 10)
        else:
            self.motorRun(self._lf_motor, -spd * 10)
            self.motorRun(self._lr_motor, -spd * 10)
            self.motorRun(self._rf_motor, spd * 10)
            self.motorRun(self._rr_motor, spd * 10)

    def mecanumVectorMove(self, vy_pct, vx_pct, vw_pct):
        """麦轮三自由度全向矢量移动 (vy:前后, vx:左右平移, vw:旋转角速度，范围 -100% ~ 100%)"""
        vy = int(_clamp(float(vy_pct) * 10.0, -SPEED_MAX, SPEED_MAX))
        vx = int(_clamp(float(vx_pct) * 10.0, -SPEED_MAX, SPEED_MAX))
        vw = int(_clamp(float(vw_pct) * 10.0, -SPEED_MAX, SPEED_MAX))
        lf, rf, lr, rr = mecanum_inverse_kinematics(vy, vx, vw)
        self._apply_smooth_speeds({
            self._lf_motor: lf,
            self._rf_motor: rf,
            self._lr_motor: lr,
            self._rr_motor: rr
        })

    
    # ---------------- 快捷与积木兼容别名 ----------------
    def diffStraight(self, speed_pct=50):
        """双轮差速直行"""
        self.diffDrive(speed_pct, speed_pct)

    def diffStraightDistance(self, speed_pct=50, distance_mm=100, closed_loop=False, profile_id=1, loop_ms=15):
        """双轮差速定距直行（支持平移参数配置 ID 1~6）"""
        self.diffDriveDistance(speed_pct, distance_mm, closed_loop=closed_loop, profile_id=profile_id, loop_ms=loop_ms)

    def skidStraight(self, speed_pct=50):
        """四轮普通驱动直行"""
        self.skidDrive(speed_pct, speed_pct)

    def skidStraightDistance(self, speed_pct=50, distance_mm=100, closed_loop=False, profile_id=1, loop_ms=15):
        """四轮普通驱动定距直行（支持平移参数配置 ID 1~6）"""
        self.skidDriveDistance(speed_pct, distance_mm, closed_loop=closed_loop, profile_id=profile_id, loop_ms=loop_ms)

    def mecanumAllStop(self):
        """麦轮全向停止动力"""
        self.mecanum_all_stop()

    def get_mpu6050_yaw(self, fmt='raw'):
        """获取偏航角，支持 -180~180 或 0~360"""
        y = self.getAngleZ()
        if str(fmt).lower() == '360':
            return (y % 360.0 + 360.0) % 360.0
        return (y + 180.0) % 360.0 - 180.0

    def getAngleX(self):
        """读取横滚角 Roll"""
        if self._mpu_init and self.mpu is not None:
            return getattr(self.mpu, 'angle_x', 0.0) if not hasattr(self.mpu, 'getAngleX') else self.mpu.getAngleX()
        return 0.0

    def getAngleY(self):
        """读取俯仰角 Pitch"""
        if self._mpu_init and self.mpu is not None:
            return getattr(self.mpu, 'angle_y', 0.0) if not hasattr(self.mpu, 'getAngleY') else self.mpu.getAngleY()
        return 0.0

    def _read_imu_vec(self, vec_name, idx, scalar_name, getter_name):
        if self._mpu_init and self.mpu is not None:
            if hasattr(self.mpu, getter_name):
                return float(getattr(self.mpu, getter_name)())
            vec = getattr(self.mpu, vec_name, None)
            if isinstance(vec, (list, tuple)) and len(vec) > idx:
                return float(vec[idx])
            return float(getattr(self.mpu, scalar_name, 0.0))
        return 0.0

    def getGyroX(self):
        return self._read_imu_vec('gyro', 0, 'gyro_x', 'getGyroX')

    def getGyroY(self):
        return self._read_imu_vec('gyro', 1, 'gyro_y', 'getGyroY')

    def getGyroZ(self):
        return self._read_imu_vec('gyro', 2, 'gyro_z', 'getGyroZ')

    def getAccX(self):
        return self._read_imu_vec('acc', 0, 'acc_x', 'getAccX')

    def getAccY(self):
        return self._read_imu_vec('acc', 1, 'acc_y', 'getAccY')

    def getAccZ(self):
        return self._read_imu_vec('acc', 2, 'acc_z', 'getAccZ')

    def teleop_pad_update(self, pad, chassis_type='mecanum', max_speed_pct=60):
        """将手柄遥控数据实时映射到底盘运动"""
        if not pad or not pad.is_connected():
            return
        lx = pad.axis_value('LX') - 128
        ly = -(pad.axis_value('LY') - 128)
        rx = pad.axis_value('RX') - 128
        if abs(lx) < 14: lx = 0
        if abs(ly) < 14: ly = 0
        if abs(rx) < 14: rx = 0

        scale = float(max_speed_pct) / 128.0
        vy = ly * scale
        vx = lx * scale
        omega = rx * scale

        c_type = str(chassis_type).lower().strip()
        if 'mec' in c_type:
            if abs(vy) < 2 and abs(vx) < 2 and abs(omega) < 2:
                self.allStop()
            else:
                self.mecanumVectorMove(vy, vx, omega)
        elif 'skid' in c_type or '4' in c_type:
            if abs(vy) < 2 and abs(omega) < 2:
                self.allStop()
            else:
                self.skidDrive(vy + omega, vy - omega)
        else: # 2wd
            if abs(vy) < 2 and abs(omega) < 2:
                self.allStop()
            else:
                self.diffDrive(vy + omega, vy - omega)

    def key_poll_event(self, key_id=None, event_type=None):
        """轮询板载按键状态机事件"""
        evt = self.keys.poll_event()
        if key_id is None and event_type is None:
            return evt
        if evt is None:
            return False
        evt_name, k_id = evt[0], evt[1]
        match_key = (key_id is None or int(k_id) == int(key_id))
        match_evt = (event_type is None or str(evt_name).lower() == str(event_type).lower())
        return match_key and match_evt

    def key_was_clicked(self, key_id=1):
        """指定按键是否发生单击事件"""
        evt = self.keys.poll_event()
        return evt is not None and evt[0] == 'single' and evt[1] == int(key_id)

    def key_was_double_clicked(self, key_id=1):
        """指定按键是否发生双击事件"""
        evt = self.keys.poll_event()
        return evt is not None and evt[0] == 'double' and evt[1] == int(key_id)

    def key_was_long_pressed(self, key_id=1):
        """指定按键是否发生长按事件"""
        evt = self.keys.poll_event()
        return evt is not None and evt[0] == 'long' and evt[1] == int(key_id)

    def rgb_celebrate(self):
        """播放 RGB 庆祝欢呼灯效动画"""
        self.rgb.celebrate()

    def is_car_tilted(self, threshold_deg=45.0):
        """检测小车车身是否发生倾倒/翻车 (横滚或俯仰倾角过大)"""
        self.updateMPU6050()
        return abs(self.getAngleX()) > threshold_deg or abs(self.getAngleY()) > threshold_deg

    def mecanum_wheel_run(self, wheel, speed):
        """麦轮单轮控制"""
        self.mecanumMotorRun(wheel, speed)

    def mecanum_all_stop(self):
        """麦轮全部停止"""
        self.allStop()

    def mecanum_move_direction(self, direction, speed, closed_loop=True):
        """麦轮方向控制"""
        self.mecanumMove(direction, speed_pct=speed, closed_loop=closed_loop)

    def mecanum_move_distance(self, direction, speed, distance_mm, closed_loop=True):
        """麦轮定距方向控制"""
        self.mecanumMoveDistance(direction, speed_pct=speed, distance_mm=distance_mm, closed_loop=closed_loop)

    # ------------------------------------------------------------------------
    # 第三页：电机控制 (麦克纳姆轮)
    # ------------------------------------------------------------------------
    def mecanumMotorRun(self, wheel, speed_pct):
        """
        麦轮单轮控制
        对应积木：麦轮单轮控制 轮子__ 速度__%
        参数:
          wheel: 1~4 或 'M1', 'M2', 'M3', 'M4', 或 'M1(左前)' 等
          speed_pct: 速度百分比 (-100 ~ 100)
        """
        wheel_str = str(wheel).upper()
        # 兼容自然语义与硬件物理布局
        idx = 1
        if 'LF' in wheel_str or '左前' in wheel_str:
            idx = self._lf_motor
        elif 'RF' in wheel_str or '右前' in wheel_str:
            idx = self._rf_motor
        elif 'LR' in wheel_str or '左后' in wheel_str:
            idx = self._lr_motor
        elif 'RR' in wheel_str or '右后' in wheel_str:
            idx = self._rr_motor
        elif 'M3' in wheel_str:
            idx = 3
        elif 'M4' in wheel_str:
            idx = 4
        elif 'M2' in wheel_str:
            idx = 2
        elif 'M1' in wheel_str:
            idx = 1
        else:
            try:
                idx = int(wheel)
            except Exception:
                idx = 1

        pwm = int(_clamp(float(speed_pct) * 10.0, -SPEED_MAX, SPEED_MAX))
        self.motorRun(idx, pwm)

    def mecanumMove(self, direction="前进", speed_pct=0, closed_loop=False):
        """
        麦轮全向方向控制 (8 方向)
        对应积木：车子__速度__% [方向, 速度(%), 启用MPU和编码器]
        """
        d = str(direction).strip()
        spd = int(_clamp(abs(float(speed_pct)) * 10.0, 0, SPEED_MAX))

        vy, vx = 0, 0
        if d in ("前进", "forward", "front"):
            vy = spd
        elif d in ("后退", "backward", "back"):
            vy = -spd
        elif d in ("左平移", "left", "strafe_left"):
            vx = -spd
        elif d in ("右平移", "right", "strafe_right"):
            vx = spd
        elif d in ("左前", "left_forward"):
            vy = spd; vx = -spd
        elif d in ("右前", "right_forward"):
            vy = spd; vx = spd
        elif d in ("左后", "left_backward"):
            vy = -spd; vx = -spd
        elif d in ("右后", "right_backward"):
            vy = -spd; vx = spd

        vw = 0
        if closed_loop and self._mpu_init:
            self.updateMPU6050()
            # 锁定当前姿态
            base_yaw = getattr(self, '_base_yaw_hold', None)
            if base_yaw is None:
                self._base_yaw_hold = self.getAngleZ()
                base_yaw = self._base_yaw_hold
            yaw_err = base_yaw - self.getAngleZ()
            vw = int(_clamp(yaw_err * 6.5, -150, 150))
        else:
            self._base_yaw_hold = None

        lf, rf, lr, rr = mecanum_inverse_kinematics(vy, vx, vw)
        self._apply_smooth_speeds({
            self._lf_motor: lf,
            self._rf_motor: rf,
            self._lr_motor: lr,
            self._rr_motor: rr
        })

    def mecanumMoveDistance(self, direction="前进", speed_pct=0, distance_mm=0, closed_loop=False, rgb=None, keys=None, timeout_ms=None, profile_id=1, loop_ms=15):
        """
        麦轮全向定距移动（支持绑定平移参数配置 ID 1~6 与 0.1% 精度）
        对应积木：车子__速度__%距离__mm [方向, 速度(%), 距离(mm), 启用MPU和编码器, 配置ID]
        """
        d = str(direction).strip()
        dist = abs(float(distance_mm))
        cfg = self.get_move_profile(profile_id)
        min_spd = max(1, int(round(cfg['end_min_pct'] * 10.0)))
        speed_pwm = int(_clamp(round(abs(float(speed_pct)) * 10.0), min_spd, SPEED_MAX))
        v_decel_start = int(round(cfg['decel_start_pct'] * 10.0))

        if closed_loop and self._mpu_init:
            # 闭环状态下直接调用高精运动内核（继承平移配置 ID 曲线）
            if d in ("前进", "forward"):
                return self.drive_straight(dist, speed_pwm=speed_pwm, rgb=rgb, keys=keys, timeout_ms=timeout_ms, profile_id=profile_id, loop_ms=loop_ms)
            elif d in ("后退", "backward"):
                return self.drive_straight(-dist, speed_pwm=speed_pwm, rgb=rgb, keys=keys, timeout_ms=timeout_ms, profile_id=profile_id, loop_ms=loop_ms)
            elif d in ("左平移", "left", "strafe_left"):
                return self.strafe_sideways(dist, speed_pwm=speed_pwm, rgb=rgb, keys=keys, timeout_ms=timeout_ms, profile_id=profile_id, loop_ms=loop_ms)
            elif d in ("右平移", "right", "strafe_right"):
                return self.strafe_sideways(-dist, speed_pwm=speed_pwm, rgb=rgb, keys=keys, timeout_ms=timeout_ms, profile_id=profile_id, loop_ms=loop_ms)
            elif d in ("左前", "left_forward"):
                return self.strafe_diagonal(dist, dist, speed_pwm=speed_pwm, rgb=rgb, keys=keys, timeout_ms=timeout_ms, profile_id=profile_id, loop_ms=loop_ms)
            elif d in ("右前", "right_forward"):
                return self.strafe_diagonal(dist, -dist, speed_pwm=speed_pwm, rgb=rgb, keys=keys, timeout_ms=timeout_ms, profile_id=profile_id, loop_ms=loop_ms)
            elif d in ("左后", "left_backward"):
                return self.strafe_diagonal(-dist, dist, speed_pwm=speed_pwm, rgb=rgb, keys=keys, timeout_ms=timeout_ms, profile_id=profile_id, loop_ms=loop_ms)
            elif d in ("右后", "right_backward"):
                return self.strafe_diagonal(-dist, -dist, speed_pwm=speed_pwm, rgb=rgb, keys=keys, timeout_ms=timeout_ms, profile_id=profile_id, loop_ms=loop_ms)

        # 开环定距运行（同样支持曲线与 0.1% 最低速配置）
        if dist < 0.1 or self.ticks_per_mm <= 0:
            self.allStop()
            return
        target_ticks = max(1, int(dist * self.ticks_per_mm))
        motors = (self._lf_motor, self._rf_motor, self._lr_motor, self._rr_motor)
        start_ticks = {m: self.getEncoderCount(m) for m in motors}
        has_enc = any(self.encoders[m] is not None for m in motors)

        timeout = timeout_ms or max(6000, int(dist * 35))
        t0 = _now()
        while _elapsed(t0) < timeout:
            if not _HAS_MACHINE and not has_enc:
                break
            if keys and keys.is_any_down():
                self.allStop()
                if rgb: rgb.red()
                break
            cur_ticks = [abs(self.getEncoderCount(i) - start_ticks[i]) for i in motors]
            avg_tick = sum(cur_ticks) / 4.0
            remain_ticks = target_ticks - avg_tick
            if remain_ticks <= 0:
                break
            cur_mm = avg_tick / self.ticks_per_mm
            rem_mm = remain_ticks / self.ticks_per_mm
            cur_spd = compute_profile_speed(
                cur_mm, rem_mm, dist, speed_pwm,
                v_min=min_spd, accel_dist=cfg['accel_mm'],
                decel_pct=cfg['decel_pct'], linear_decel=cfg['linear_decel'],
                v_decel_start=v_decel_start
            )
            self.mecanumMove(direction=d, speed_pct=cur_spd / 10.0, closed_loop=False)
            if loop_ms > 0:
                time.sleep_ms(loop_ms)

        self.allStop()

    # ------------------------------------------------------------------------
    # 工业级高精闭环运动内核 (量产黄金算法实测定型)
    # ------------------------------------------------------------------------
    def drive_straight(self, distance_mm, base_yaw=None, rgb=None, keys=None, speed_pwm=CONFIG_STRAIGHT_SPEED, timeout_ms=None, profile_id=1, loop_ms=15):
        """
        量产级高精航向死锁直线运行 (前行/倒车)：
        脉冲同步闭环 + 陀螺仪顶层激光锁头 + 平移 ID 配置曲线 + 到站可控抱闸/反接制动。
        """
        if timeout_ms is None:
            timeout_ms = max(7500, int(abs(distance_mm) * 35))
        is_fwd = distance_mm > 0
        is_diff = (self.kind == 'diff')
        dist_mm = abs(float(distance_mm))
        target_ticks = abs(int(dist_mm * self.ticks_per_mm))
        cfg = self.get_move_profile(profile_id)
        v_min = max(1, int(round(cfg['end_min_pct'] * 10.0)))
        v_cruise = max(v_min, int(round(float(speed_pwm))))
        v_decel_start = int(round(cfg['decel_start_pct'] * 10.0))

        motors = (self._left_motor, self._right_motor) if is_diff else (
            self._lf_motor, self._rf_motor, self._lr_motor, self._rr_motor
        )
        start_ticks = {i: self.getEncoderCount(i) for i in motors}
        has_enc = any(self.encoders[i] is not None for i in motors)

        if base_yaw is None:
            self.updateMPU6050()
            base_yaw = self.getAngleZ()

        if rgb:
            rgb.green() if is_fwd else rgb.cyan()

        t0 = _now()
        last_yaw_err = 0.0
        sync_integral = 0.0
        last_sync_err = 0.0
        avg_tick = 0.0
        last_spd = v_cruise

        while _elapsed(t0) < timeout_ms:
            if not _HAS_MACHINE and not has_enc:
                break
            if keys and keys.is_any_down():
                self.allStop()
                if rgb: rgb.red()
                print("  [!] 紧急制动按键触发，切断动力！")
                return 0.0, 0.0, True

            self.updateMPU6050()
            yaw = self.getAngleZ()
            yaw_err = base_yaw - yaw

            if is_diff:
                d_left = float(abs(self.getEncoderCount(self._left_motor) - start_ticks[self._left_motor]))
                d_right = float(abs(self.getEncoderCount(self._right_motor) - start_ticks[self._right_motor]))
                avg_tick = (d_left + d_right) / 2.0
            else:
                cur_lf = abs(self.getEncoderCount(self._lf_motor) - start_ticks[self._lf_motor])
                cur_rf = abs(self.getEncoderCount(self._rf_motor) - start_ticks[self._rf_motor])
                cur_lr = abs(self.getEncoderCount(self._lr_motor) - start_ticks[self._lr_motor])
                cur_rr = abs(self.getEncoderCount(self._rr_motor) - start_ticks[self._rr_motor])
                d_left = (cur_lf + cur_lr) / 2.0
                d_right = (cur_rf + cur_rr) / 2.0
                avg_tick = (cur_lf + cur_rf + cur_lr + cur_rr) / 4.0

            remaining_ticks = target_ticks - avg_tick
            if remaining_ticks <= 0:
                self._finish_distance_stop(
                    motors, [-1 if is_fwd else 1 for _ in motors],
                    last_spd, brake_mode=cfg['brake_mode'], loop_ms=loop_ms
                )
                break

            cur_mm = avg_tick / self.ticks_per_mm if self.ticks_per_mm > 0 else 0.0
            remain_mm = remaining_ticks / self.ticks_per_mm if self.ticks_per_mm > 0 else dist_mm
            spd = compute_profile_speed(
                cur_mm, remain_mm, dist_mm, v_cruise,
                v_min=v_min, accel_dist=cfg['accel_mm'],
                decel_pct=cfg['decel_pct'], linear_decel=cfg['linear_decel'],
                v_decel_start=v_decel_start
            )
            last_spd = spd

            err_sync = d_left - d_right
            sync_integral += err_sync * 0.015
            sync_integral = _clamp(sync_integral, -500.0, 500.0)
            d_sync = (err_sync - last_sync_err) / 0.015
            last_sync_err = err_sync
            corr_sync = err_sync * SYNC_KP + sync_integral * SYNC_KI + d_sync * SYNC_KD
            max_sync = max(45.0, spd * SYNC_MAX_CORR_RATIO)
            corr_sync = _clamp(corr_sync, -max_sync, max_sync)

            yaw_d = (yaw_err - last_yaw_err) / 0.015
            last_yaw_err = yaw_err
            yaw_corr = yaw_err * 6.5 + yaw_d * 0.15
            max_yaw_corr = max(YAW_MIN_LIMIT, spd * YAW_ADAPTIVE_RATIO)
            yaw_corr = _clamp(yaw_corr, -max_yaw_corr, max_yaw_corr)

            base_spd = spd if is_fwd else -spd
            dir_sign = 1 if is_fwd else -1
            sync_comp = int(corr_sync * dir_sign)

            if is_diff:
                yaw_comp = int(yaw_corr)
                spd_l = int(_clamp(base_spd - sync_comp - yaw_comp, -SPEED_MAX, SPEED_MAX))
                spd_r = int(_clamp(base_spd + sync_comp + yaw_comp, -SPEED_MAX, SPEED_MAX))
                self.motorRun(self._left_motor, spd_l)
                self.motorRun(self._right_motor, spd_r)
            else:
                err_diag = (cur_lf + cur_rr) - (cur_lr + cur_rf)
                corr_diag = _clamp(err_diag * DIAG_SYNC_KP, -max(30.0, spd * DIAG_SYNC_MAX_RATIO), max(30.0, spd * DIAG_SYNC_MAX_RATIO))
                diag_comp = int(corr_diag * dir_sign)
                yaw_comp = int(yaw_corr * dir_sign)
                lat_trim = self.fwd_lateral_trim if is_fwd else self.rev_lateral_trim
                comp_lat = int(spd * lat_trim)

                spd_lf = int(base_spd - sync_comp - diag_comp - yaw_comp - comp_lat)
                spd_lr = int(base_spd - sync_comp + diag_comp - yaw_comp + comp_lat)
                spd_rf = int(base_spd + sync_comp + diag_comp + yaw_comp + comp_lat)
                spd_rr = int(base_spd + sync_comp - diag_comp + yaw_comp - comp_lat)

                max_req = max(spd_lf, spd_lr, spd_rf, spd_rr)
                min_req = min(spd_lf, spd_lr, spd_rf, spd_rr)
                if max_req > SPEED_MAX:
                    shift = max_req - SPEED_MAX
                    spd_lf -= shift; spd_lr -= shift; spd_rf -= shift; spd_rr -= shift
                elif min_req < -SPEED_MAX:
                    shift = -SPEED_MAX - min_req
                    spd_lf += shift; spd_lr += shift; spd_rf += shift; spd_rr += shift

                self.motorRun(self._lf_motor, spd_lf)
                self.motorRun(self._lr_motor, spd_lr)
                self.motorRun(self._rf_motor, spd_rf)
                self.motorRun(self._rr_motor, spd_rr)
            if loop_ms > 0:
                time.sleep_ms(loop_ms)

        self._finish_distance_stop(motors, [0 for _ in motors], 0, brake_mode='brake', loop_ms=loop_ms)
        if loop_ms > 0:
            time.sleep_ms(150)
        self.updateMPU6050()
        return ((avg_tick / self.ticks_per_mm) if self.ticks_per_mm > 0 else 0.0, self.getAngleZ(), False)

    # ========================================================================
    # 统一平移运动档案 (直行/后退/横移 ID 1~6)
    # ========================================================================
    def set_move_profile(
        self, profile_id=1, linear_decel=True, accel_mm=35.0,
        decel_pct=15.0, decel_start_pct=0.0, end_min_pct=0.0, brake_mode='brake'
    ):
        """
        配置指定编号 ID (1~6) 的直行 / 后退 / 横移加减速参数预设：
          - linear_decel: True = 平滑起步加速 + 末端线性减速; False = 恒速直达
          - accel_mm: 起步平滑加速行程 (mm, 0=不加速)
          - decel_pct: 末段开始减速的路程占比 (%, 默认 15%)
          - decel_start_pct: 减速起速 (%, 0=直接使用定距块巡航速度，>0=入减速区先切至该速度再降到最低速)
          - end_min_pct: 最低速度 (%, 支持低至 0.1%, 0=自动读取当前底盘 min_run)
          - brake_mode: 'brake'=到点温和短路抱闸(推荐), 'reverse'=自适应短促反接防过冲
        """
        pid = _parse_rotate_id(profile_id, 1)
        if isinstance(linear_decel, str):
            lin = linear_decel.lower().strip() not in ('false', '0', 'off', '关闭')
        else:
            lin = bool(linear_decel)
        bm = str(brake_mode or 'brake').lower().strip()
        b_norm = 'reverse' if bm in ('reverse', 'rev', 'kick', '反接', 'counter') else 'brake'
        self._move_profiles[pid] = {
            'linear_decel': lin,
            'accel_mm': _clamp(float(accel_mm if accel_mm is not None else 35.0), 0.0, 1000.0),
            'decel_pct': _clamp(float(decel_pct if decel_pct is not None else 15.0), 0.0, 90.0),
            'decel_start_pct': _clamp(float(decel_start_pct if decel_start_pct is not None else 0.0), 0.0, 100.0),
            'end_min_pct': float(end_min_pct) if end_min_pct is not None else 0.0,
            'brake_mode': b_norm,
        }
        return self.get_move_profile(pid)

    setMoveProfile = set_move_profile

    def get_move_profile(self, profile_id=1):
        """获取指定编号 ID (1~6) 的有效直行/横移参数（按当前底盘实测 min_run 自动补全 0 值）。"""
        pid = _parse_rotate_id(profile_id, 1)
        raw = self._move_profiles.get(pid)
        def_end_min = _clamp(float(getattr(self, 'min_run', CONFIG_MIN_RUN_SPEED)) / 10.0, 0.1, 100.0)
        if not raw:
            return {
                'id': pid,
                'linear_decel': True,
                'accel_mm': 35.0,
                'decel_pct': 15.0,
                'decel_start_pct': 0.0,
                'end_min_pct': def_end_min,
                'brake_mode': 'brake',
            }
        end_val = float(raw.get('end_min_pct', 0.0) or 0.0)
        end_min = _clamp(abs(end_val), 0.1, 100.0) if end_val > 0.0 else def_end_min
        ds_val = float(raw.get('decel_start_pct', 0.0) or 0.0)
        decel_start = _clamp(abs(ds_val), end_min, 100.0) if ds_val > 0.0 else 0.0
        return {
            'id': pid,
            'linear_decel': bool(raw.get('linear_decel', True)),
            'accel_mm': _clamp(float(raw.get('accel_mm', 35.0)), 0.0, 1000.0),
            'decel_pct': _clamp(float(raw.get('decel_pct', 15.0)), 0.0, 90.0),
            'decel_start_pct': decel_start,
            'end_min_pct': end_min,
            'brake_mode': 'reverse' if raw.get('brake_mode') == 'reverse' else 'brake',
        }

    getMoveProfile = get_move_profile

    # ========================================================================
    # 统一旋转参数档案 (ID 1~6) 与 闭环 / 开环旋转引擎 (AT8236 & DRV8837 通用)
    # ========================================================================
    def set_rotate_profile(
        self, profile_id=1, mode='closed', max_pct=35.0, min_pct=0.0,
        decel_pct=15.0, tol_deg=1.5, linear_decel=None, end_min_pct=0.0
    ):
        """
        配置指定编号 ID (1~6) 的旋转参数预设：
          - mode: 'closed' (陀螺仪闭环) / 'open' (开环编码器或计时)
          - linear_decel: True=后半段纯单调线性减速至最低速后抱闸(消除抽搐); False=原PD角速度阻尼+防卡踢出; None=按驱动芯片自动(AT8236默认True, DRV8837默认False)
          - max_pct: 初始/巡航速度百分比 (0.1~100)
          - min_pct: 开启线性减速时为进入减速区起始速度(%)；关闭时为稳态最低速度(%)
          - end_min_pct: 物理最低能动速度(%) (0.1~100)；<=0 时自动读取当前底盘 min_run
          - decel_pct: 开始减速路程占比百分比 (默认 15%)
          - tol_deg: 闭环到位容差角度 (度)
        """
        pid = _parse_rotate_id(profile_id, 1)
        if isinstance(mode, str):
            m = 'open' if mode.lower().strip() in ('open', 'false', '0', 'off', '开环') else 'closed'
        else:
            m = 'closed' if bool(mode) else 'open'
        if linear_decel is None:
            lin = None
        elif isinstance(linear_decel, str):
            lin = linear_decel.lower().strip() not in ('false', '0', 'off', '关闭')
        else:
            lin = bool(linear_decel)
        self._rotate_profiles[pid] = {
            'mode': m,
            'linear_decel': lin,
            'max_pct': float(max_pct) if max_pct is not None else 0.0,
            'min_pct': float(min_pct) if min_pct is not None else 0.0,
            'end_min_pct': float(end_min_pct) if end_min_pct is not None else 0.0,
            'decel_pct': _clamp(float(decel_pct), 0.0, 90.0),
            'tol_deg': float(tol_deg) if tol_deg is not None else 0.0,
        }
        return self.get_rotate_profile(pid)

    setRotateProfile = set_rotate_profile

    def get_rotate_profile(self, profile_id=1):
        """获取指定编号 ID 的有效旋转参数（按当前车型、驱动芯片与实测 min_run 自动补全默认值）。"""
        pid = _parse_rotate_id(profile_id, 1)
        raw = self._rotate_profiles.get(pid)
        is_drv = (getattr(self, 'driver_chip', 'at8236') == 'drv8837')
        def_max = 100.0 if is_drv else 35.0
        def_tol = 0.5 if is_drv else 1.5
        def_lin = (not is_drv)
        def_min = _clamp(float(getattr(self, 'min_run', CONFIG_MIN_RUN_SPEED)) / 10.0, 0.1, 100.0)

        if not raw:
            end_def = min(def_min, def_max)
            decel_start_def = _clamp(max(end_def * 1.5, min(15.0, def_max * 0.6)), end_def, def_max) if def_lin else end_def
            return {
                'id': pid,
                'mode': 'closed',
                'linear_decel': def_lin,
                'max_pct': def_max,
                'min_pct': decel_start_def,
                'end_min_pct': end_def,
                'decel_pct': 15.0,
                'tol_deg': def_tol,
            }

        lin = def_lin if raw.get('linear_decel') is None else bool(raw.get('linear_decel'))
        max_val = float(raw.get('max_pct', 0.0) or 0.0)
        max_pct = _clamp(abs(max_val), 0.1, 100.0) if max_val > 0.0 else def_max
        end_val = float(raw.get('end_min_pct', 0.0) or 0.0)
        end_min_pct = _clamp(abs(end_val), 0.1, max_pct) if end_val > 0.0 else _clamp(def_min, 0.1, max_pct)
        min_val = float(raw.get('min_pct', 0.0) or 0.0)
        if min_val > 0.0:
            min_pct = _clamp(abs(min_val), 0.1, max_pct)
        elif lin:
            min_pct = _clamp(max(end_min_pct * 1.5, min(15.0, max_pct * 0.6)), end_min_pct, max_pct)
        else:
            min_pct = end_min_pct
        end_min_pct = min(end_min_pct, min_pct)
        tol_val = float(raw.get('tol_deg', 0.0) or 0.0)
        tol_deg = _clamp(abs(tol_val), 0.1, 30.0) if tol_val > 0.0 else def_tol
        return {
            'id': pid,
            'mode': 'open' if raw.get('mode') == 'open' else 'closed',
            'linear_decel': lin,
            'max_pct': max_pct,
            'min_pct': min_pct,
            'end_min_pct': end_min_pct,
            'decel_pct': _clamp(float(raw.get('decel_pct', 15.0)), 0.0, 90.0),
            'tol_deg': tol_deg,
        }

    def _resolve_rotate_params(self, profile_id=1, mode=None, max_pct=None, min_pct=None, decel_pct=None, tol_deg=None, linear_decel=None, end_min_pct=None):
        cfg = self.get_rotate_profile(profile_id)
        if mode is not None:
            if isinstance(mode, str):
                cfg['mode'] = 'open' if mode.lower().strip() in ('open', 'false', '0', 'off', '开环') else 'closed'
            else:
                cfg['mode'] = 'closed' if bool(mode) else 'open'
        if linear_decel is not None:
            cfg['linear_decel'] = bool(linear_decel)
        if max_pct is not None:
            cfg['max_pct'] = _clamp(abs(float(max_pct)), 0.1, 100.0)
        if end_min_pct is not None and float(end_min_pct) > 0.0:
            cfg['end_min_pct'] = _clamp(abs(float(end_min_pct)), 0.1, cfg['max_pct'])
        else:
            cfg['end_min_pct'] = min(cfg['end_min_pct'], cfg['max_pct'])
        if min_pct is not None and float(min_pct) > 0.0:
            cfg['min_pct'] = _clamp(abs(float(min_pct)), 0.1, cfg['max_pct'])
        else:
            cfg['min_pct'] = min(cfg['min_pct'], cfg['max_pct'])
        cfg['end_min_pct'] = min(cfg['end_min_pct'], cfg['min_pct'])
        if decel_pct is not None:
            cfg['decel_pct'] = _clamp(float(decel_pct), 0.0, 90.0)
        if tol_deg is not None and float(tol_deg) > 0.0:
            cfg['tol_deg'] = _clamp(abs(float(tol_deg)), 0.1, 30.0)
        return cfg

    def _spin_drive_raw(self, left_pct, right_pct):
        """旋转底层直驱：绕开开环平滑斜率阻塞延时，直接向当前车型工作轮下发动力百分比（精确至 0.1%）。"""
        if getattr(self, 'driver_chip', 'at8236') == 'drv8837':
            l_pct = _clamp(float(left_pct), -100.0, 100.0)
            r_pct = _clamp(float(right_pct), -100.0, 100.0)
            if self._drv_left is not None:
                self._drv_left.set_speed(l_pct)
            if self._drv_right is not None:
                self._drv_right.set_speed(r_pct)
            return

        l_pwm = int(_clamp(round(float(left_pct) * 10.0), -SPEED_MAX, SPEED_MAX))
        r_pwm = int(_clamp(round(float(right_pct) * 10.0), -SPEED_MAX, SPEED_MAX))
        if self.kind == 'diff':
            self.motorRun(self._left_motor, l_pwm)
            self.motorRun(self._right_motor, r_pwm)
            if hasattr(self, '_current_wheel_pwm'):
                self._current_wheel_pwm[self._left_motor] = l_pwm
                self._current_wheel_pwm[self._right_motor] = r_pwm
        else:
            for m in (self._lf_motor, self._lr_motor):
                self.motorRun(m, l_pwm)
                if hasattr(self, '_current_wheel_pwm'):
                    self._current_wheel_pwm[m] = l_pwm
            for m in (self._rf_motor, self._rr_motor):
                self.motorRun(m, r_pwm)
                if hasattr(self, '_current_wheel_pwm'):
                    self._current_wheel_pwm[m] = r_pwm

    def _spin_brake_now(self):
        """旋转立即短路抱闸：AT8236 发 0 PWM 慢衰减双高锁定，DRV8837 发 11 短路制动。"""
        if getattr(self, 'driver_chip', 'at8236') == 'drv8837':
            for drv in (self._drv_left, self._drv_right):
                if drv is not None:
                    drv.brake()
            return
        motors = (self._left_motor, self._right_motor) if self.kind == 'diff' else (
            self._lf_motor, self._lr_motor, self._rf_motor, self._rr_motor
        )
        for m in motors:
            self.motorRun(m, 0)
            if hasattr(self, '_current_wheel_pwm'):
                self._current_wheel_pwm[m] = 0

    def _spin_closed_to(
        self, target_deg, max_pct=35.0, min_pct=9.0, decel_pct=15.0,
        tol_deg=1.5, kp=5.0, kd=0.08, settle_count=4, loop_ms=10,
        timeout_ms=None, rgb=None, keys=None,
        linear_decel=None, end_min_pct=None,
    ):
        """
        统一陀螺仪闭环旋转控制律（AT8236 & DRV8837 通用）：
          - linear_decel=True (AT8236 默认): 巡航 max_pct -> 进减速区单调线性从 min_pct 降速到物理最低速 end_min_pct -> 到达容差立即抱闸，彻底消除后半段抽搐
          - linear_decel=False (DRV8837 迷宫默认): PD 角速度阻尼 + 25°/s 前瞻预刹 + 防卡踢出
        """
        if not self._mpu_init:
            self._spin_brake_now()
            print("[rotate] MPU6050 未初始化，跳过闭环旋转")
            return self.getAngleZ(), False

        target_deg = float(target_deg)
        is_drv = (getattr(self, 'driver_chip', 'at8236') == 'drv8837')
        use_linear = (not is_drv) if linear_decel is None else bool(linear_decel)
        max_pct = _clamp(abs(float(max_pct)), 0.1, 100.0)
        min_pct = _clamp(abs(float(min_pct)), 0.1, max_pct)
        end_min = _clamp(abs(float(end_min_pct)), 0.1, min_pct) if (end_min_pct is not None and float(end_min_pct) > 0.0) else min_pct
        decel_pct = _clamp(float(decel_pct), 0.0, 90.0)
        tol_deg = _clamp(abs(float(tol_deg)), 0.1, 30.0)

        if rgb:
            rgb.purple()

        self.updateMPU6050()
        init_err = _wrap_deg(target_deg - self.getAngleZ())
        start_err = abs(init_err)
        init_sign = 1 if init_err >= 0.0 else -1
        decel_deg = max(min(start_err * 0.5, 8.0), start_err * (decel_pct / 100.0)) if decel_pct > 0.0 else 0.0
        if timeout_ms is None:
            timeout_ms = max(12000 if is_drv else 8000, int(start_err * 150))

        t0 = _now()
        settled = 0
        stall_ticks = 0

        while _elapsed(t0) < timeout_ms:
            if keys and keys.is_any_down():
                self._spin_brake_now()
                if rgb:
                    rgb.red()
                return self.getAngleZ(), False

            self.updateMPU6050()
            yaw = self.getAngleZ()
            gz = self.getGyroZ() * self.gyro_scale_factor
            err = _wrap_deg(target_deg - yaw)
            abs_err = abs(err)

            if use_linear:
                if abs_err <= tol_deg or (err * init_sign < -tol_deg):
                    self._spin_brake_now()
                    settled += 1
                    if settled >= 2 and abs(gz) < 8.0:
                        return yaw, (abs_err <= tol_deg)
                    if loop_ms > 0:
                        time.sleep_ms(loop_ms)
                    continue

                settled = 0
                if decel_deg > 0.0 and abs_err <= decel_deg:
                    ratio = _clamp((abs_err - tol_deg) / max(0.5, decel_deg - tol_deg), 0.0, 1.0)
                    mag = end_min + (min_pct - end_min) * ratio
                else:
                    mag = max_pct

                if init_sign >= 0:
                    self._spin_drive_raw(-mag, mag)
                else:
                    self._spin_drive_raw(mag, -mag)

                if loop_ms > 0:
                    time.sleep_ms(loop_ms)
                continue

            # -------- linear_decel=False：原 PD + 预刹 + 防卡踢出 --------
            if abs_err <= tol_deg:
                self._spin_brake_now()
                settled += 1
                if settled >= settle_count and abs(gz) < 8.0:
                    return yaw, True
                if loop_ms > 0:
                    time.sleep_ms(loop_ms)
                continue

            settled = 0

            # 角速度前瞻预刹车：逼近目标且角速度过大时主动抱闸或短促反接抑制惯性
            if err * gz > 0 and abs(gz) > 25.0:
                lookahead_deg = abs(gz) * 0.055
                guard_deg = max(tol_deg * 2.5, min(max(decel_deg * 1.4, 8.0), lookahead_deg))
                if abs_err <= guard_deg or (abs_err < 6.0 and abs(gz) > 25.0):
                    if abs(gz) > max(140.0, abs_err * 12.0):
                        rev_sign = -1 if gz > 0 else 1
                        rev_mag = _clamp(abs(gz) * 0.14, end_min, min(max_pct, 55.0))
                        if rev_sign >= 0:
                            self._spin_drive_raw(-rev_mag, rev_mag)
                        else:
                            self._spin_drive_raw(rev_mag, -rev_mag)
                    else:
                        self._spin_brake_now()
                    if loop_ms > 0:
                        time.sleep_ms(loop_ms)
                    continue

            if abs_err > decel_deg:
                mag = max_pct
                turn_sign = 1 if err >= 0 else -1
                stall_ticks = 0
            else:
                ratio = _clamp((abs_err - tol_deg) / max(0.5, decel_deg - tol_deg), 0.0, 1.0)
                env_mag = end_min + (max_pct - end_min) * ratio
                turn_cmd = kp * err - kd * gz
                turn_sign = 1 if turn_cmd >= 0 else -1
                mag = min(abs(turn_cmd), env_mag)
                eff_min = end_min if abs_err > tol_deg * 2.0 else end_min * 0.65
                if mag < eff_min:
                    mag = eff_min
                elif mag > max_pct:
                    mag = max_pct

                if abs(gz) < 2.0:
                    stall_ticks += 1
                    if stall_ticks >= 5:
                        kick = 78.0 if is_drv else max(min_pct + 12.0, 26.0)
                        mag = min(max_pct, max(mag, kick))
                else:
                    stall_ticks = 0

            if turn_sign >= 0:
                self._spin_drive_raw(-mag, mag)
            else:
                self._spin_drive_raw(mag, -mag)

            if loop_ms > 0:
                time.sleep_ms(loop_ms)

        self._spin_brake_now()
        self.updateMPU6050()
        return self.getAngleZ(), False

    def _spin_open_by(self, delta_deg, max_pct=35.0, min_pct=9.0, decel_pct=15.0, loop_ms=10, timeout_ms=None, keys=None, end_min_pct=None, linear_decel=True):
        """统一开环定角旋转（优先编码器轮距推算，无编码器时时长估算；支持 0.1% 与线性双段减速）。"""
        delta_deg = float(delta_deg)
        if abs(delta_deg) < 0.1:
            self._spin_brake_now()
            return self.getAngleZ(), True

        max_pct = _clamp(abs(float(max_pct)), 0.1, 100.0)
        min_pct = _clamp(abs(float(min_pct)), 0.1, max_pct)
        end_min = _clamp(abs(float(end_min_pct)), 0.1, min_pct) if (end_min_pct is not None and float(end_min_pct) > 0.0) else min_pct
        decel_ratio = (_clamp(float(decel_pct), 0.0, 90.0) / 100.0) if linear_decel else 0.0
        left_sign = -1.0 if delta_deg >= 0.0 else 1.0
        right_sign = -left_sign

        use_encoder = (
            self.ticks_per_mm > 0
            and getattr(self, 'driver_chip', 'at8236') != 'drv8837'
            and self._wheel_track > 0
        )
        t0 = _now()
        tmo = int(timeout_ms) if timeout_ms is not None else max(6000, int(abs(delta_deg) * 60))

        if use_encoder:
            arc_len = abs(delta_deg) / 360.0 * (math.pi * self._wheel_track)
            target_ticks = max(1, int(arc_len * self.ticks_per_mm))
            if self.kind == 'diff':
                l_motors = (self._left_motor,)
                r_motors = (self._right_motor,)
            else:
                l_motors = (self._lf_motor, self._lr_motor)
                r_motors = (self._rf_motor, self._rr_motor)
            start_l = sum(self.getEncoderCount(m) for m in l_motors) / float(len(l_motors))
            start_r = sum(self.getEncoderCount(m) for m in r_motors) / float(len(r_motors))
            has_enc = any(self.encoders[m] is not None for m in l_motors + r_motors)

            while _elapsed(t0) < tmo:
                if (not _HAS_MACHINE and not has_enc) or (keys and keys.is_any_down()):
                    self._spin_brake_now()
                    return self.getAngleZ(), False
                cur_l = sum(self.getEncoderCount(m) for m in l_motors) / float(len(l_motors))
                cur_r = sum(self.getEncoderCount(m) for m in r_motors) / float(len(r_motors))
                traveled = (abs(cur_l - start_l) + abs(cur_r - start_r)) / 2.0
                if traveled >= target_ticks:
                    self._spin_brake_now()
                    if loop_ms > 0:
                        time.sleep_ms(min(40, loop_ms * 4))
                    return self.getAngleZ(), True
                rem_ratio = max(0.0, (target_ticks - traveled) / float(target_ticks))
                if decel_ratio > 0.0 and rem_ratio < decel_ratio:
                    mag = end_min + (min_pct - end_min) * (rem_ratio / decel_ratio)
                else:
                    mag = max_pct
                self._spin_drive_raw(left_sign * mag, right_sign * mag)
                if loop_ms > 0:
                    time.sleep_ms(loop_ms)

            self._spin_brake_now()
            return self.getAngleZ(), False

        dur_ms = max(80, int(abs(delta_deg) * 10.0 * (40.0 / max(10.0, max_pct))))
        while _elapsed(t0) < dur_ms:
            if (not _HAS_MACHINE) or (keys and keys.is_any_down()):
                break
            rem_ratio = max(0.0, (dur_ms - _elapsed(t0)) / float(dur_ms))
            if decel_ratio > 0.0 and rem_ratio < decel_ratio:
                mag = end_min + (min_pct - end_min) * (rem_ratio / decel_ratio)
            else:
                mag = max_pct
            self._spin_drive_raw(left_sign * mag, right_sign * mag)
            if loop_ms > 0:
                time.sleep_ms(loop_ms)

        self._spin_brake_now()
        return self.getAngleZ(), True

    def rotate(
        self, direction='left', angle_deg=None, profile_id=1,
        mode=None, max_pct=None, min_pct=None, decel_pct=None, tol_deg=None,
        linear_decel=None, end_min_pct=None,
        loop_ms=10, timeout_ms=None,
    ):
        """
        统一相对旋转接口（自动适配双轮 / 四驱 / 麦轮 / DRV8837迷宫）：
          - rotate('left', 90, profile_id=1) / rotate('right', 90, profile_id=1)
          - 也兼容传入带符号角度 rotate(-90, profile_id=1)（+ 逆时针左转，- 顺时针右转）
        """
        if angle_deg is None:
            delta_deg = float(direction)
        elif isinstance(direction, (int, float)) and direction not in (1, -1):
            delta_deg = float(direction)
        else:
            s = str(direction).lower().strip()
            sign = -1.0 if s in ('right', 'cw', '-1', '右', '右转', '顺时针') else 1.0
            delta_deg = sign * abs(float(angle_deg))

        cfg = self._resolve_rotate_params(
            profile_id=profile_id, mode=mode, max_pct=max_pct,
            min_pct=min_pct, decel_pct=decel_pct, tol_deg=tol_deg,
            linear_decel=linear_decel, end_min_pct=end_min_pct,
        )
        if cfg['mode'] == 'closed' and self._mpu_init:
            self.updateMPU6050()
            target_deg = self.getAngleZ() + delta_deg
            return self._spin_closed_to(
                target_deg,
                max_pct=cfg['max_pct'], min_pct=cfg['min_pct'],
                decel_pct=cfg['decel_pct'], tol_deg=cfg['tol_deg'],
                linear_decel=cfg['linear_decel'], end_min_pct=cfg['end_min_pct'],
                loop_ms=loop_ms, timeout_ms=timeout_ms,
            )
        return self._spin_open_by(
            delta_deg,
            max_pct=cfg['max_pct'], min_pct=cfg['min_pct'],
            decel_pct=cfg['decel_pct'], end_min_pct=cfg['end_min_pct'],
            linear_decel=cfg['linear_decel'], loop_ms=loop_ms, timeout_ms=timeout_ms,
        )

    def rotate_to(
        self, target_deg, profile_id=1,
        max_pct=None, min_pct=None, decel_pct=None, tol_deg=None,
        linear_decel=None, end_min_pct=None,
        strict=False, loop_ms=10, timeout_ms=None,
    ):
        """统一闭环绝对航向角旋转接口（逆时针+, 顺时针-，自动使用指定配置 ID 参数）。"""
        cfg = self._resolve_rotate_params(
            profile_id=profile_id, mode='closed', max_pct=max_pct,
            min_pct=min_pct, decel_pct=decel_pct, tol_deg=tol_deg,
            linear_decel=linear_decel, end_min_pct=end_min_pct,
        )
        target_deg = float(target_deg)
        if getattr(self, '_maze_car', None) is not None:
            self._maze_car._target_yaw = target_deg
        yaw, ok = self._spin_closed_to(
            target_deg,
            max_pct=cfg['max_pct'], min_pct=cfg['min_pct'],
            decel_pct=cfg['decel_pct'], tol_deg=cfg['tol_deg'],
            linear_decel=cfg['linear_decel'], end_min_pct=cfg['end_min_pct'],
            loop_ms=loop_ms, timeout_ms=timeout_ms,
        )
        if strict and not ok:
            yaw, ok = self._spin_closed_to(
                target_deg,
                max_pct=cfg['max_pct'], min_pct=cfg['min_pct'],
                decel_pct=cfg['decel_pct'], tol_deg=max(cfg['tol_deg'], 1.0),
                linear_decel=cfg['linear_decel'], end_min_pct=cfg['end_min_pct'],
                loop_ms=loop_ms, timeout_ms=timeout_ms,
            )
        return yaw, ok

    def rotate_strict(
        self, target_deg, profile_id=1,
        tol_deg=None, max_pct=None, min_pct=None, decel_pct=None,
        loop_ms=10, timeout_ms=None,
    ):
        """统一严格绝对角旋转（首次未完全收敛则自动放宽至 >=1.0° 补调一次）。"""
        return self.rotate_to(
            target_deg, profile_id=profile_id,
            max_pct=max_pct, min_pct=min_pct, decel_pct=decel_pct, tol_deg=tol_deg,
            strict=True, loop_ms=loop_ms, timeout_ms=timeout_ms,
        )

    rotateTo = rotate_to
    rotateStrict = rotate_strict

    # ------------------------------------------------------------------------
    # 第十二页 / 迷宫双轮 (DRV8837 迷宫通道、TOF 与统一转向接口)
    # ------------------------------------------------------------------------
    def _ensure_maze_car(self):
        """确保迷宫双轮专属 MazeCar 对象与当前 DRV8837 电机、MPU6050 同步就绪。"""
        if self.driver_chip != 'drv8837' or not self._inited:
            self.init(
                chassis_type='diff', driver_chip='drv8837',
                i2c_id=DRV8837_MPU_I2C_ID, sda=DRV8837_MPU_SDA, scl=DRV8837_MPU_SCL,
                load_calib=True,
            )
        if self._maze_car is None:
            if MazeCar is None:
                raise RuntimeError("maze_car 模块未就绪")
            self._maze_car = MazeCar(
                left_pins=self._drv8837_left_pins,
                right_pins=self._drv8837_right_pins,
                left_dir=self.motorDir[1],
                right_dir=self.motorDir[2],
                mpu_scl=self.i2c_scl,
                mpu_sda=self.i2c_sda,
                mpu_i2c_id=self._i2c_id,
                gyro_scale=self.gyro_scale_factor,
                slow_decay=self._drv8837_slow_decay,
                mpu=self.mpu,
                left_motor=self._drv_left,
                right_motor=self._drv_right,
                load_calib=False,
            )
        else:
            self._maze_car.bind_hardware(
                left_motor=self._drv_left,
                right_motor=self._drv_right,
                mpu=self.mpu,
                i2c=self.i2c,
                mpu_init=self._mpu_init,
            )
        self._maze_car._mpu_init = bool(self._mpu_init)
        self._maze_car.gyro_scale = float(self.gyro_scale_factor)
        return self._maze_car

    def maze_init(self, left_in1=DRV8837_LEFT_IN1, left_in2=DRV8837_LEFT_IN2,
                  right_in1=DRV8837_RIGHT_IN1, right_in2=DRV8837_RIGHT_IN2,
                  left_dir=DRV8837_LEFT_DIR, right_dir=DRV8837_RIGHT_DIR,
                  slow_decay=True, i2c_id=DRV8837_MPU_I2C_ID, sda=DRV8837_MPU_SDA, scl=DRV8837_MPU_SCL,
                  gyro_scale=None, upside_down=None, load_calib=True):
        """单独初始化迷宫双轮底盘（DRV8837 + 统一旋转控制 + KEY1~KEY5 IO35~39）。"""
        self._drv8837_left_pins = (int(left_in1), int(left_in2))
        self._drv8837_right_pins = (int(right_in1), int(right_in2))
        self._drv8837_slow_decay = bool(slow_decay)
        self.init(
            chassis_type='diff', driver_chip='drv8837',
            i2c_id=int(i2c_id), sda=int(sda), scl=int(scl),
            load_calib=bool(load_calib),
        )
        self.motorDir[1] = _parse_dir(left_dir, DRV8837_LEFT_DIR)
        self.motorDir[2] = _parse_dir(right_dir, DRV8837_RIGHT_DIR)
        if self._drv_left is not None:
            self._drv_left.direction = self.motorDir[1]
            self._drv_left.slow_decay = bool(slow_decay)
        if self._drv_right is not None:
            self._drv_right.direction = self.motorDir[2]
            self._drv_right.slow_decay = bool(slow_decay)
        if upside_down is not None:
            self.setMPU6050UpsideDown(bool(upside_down))
        if gyro_scale not in (None, '', '填入默认值'):
            self.gyro_scale_factor = float(gyro_scale)
        self.keys.set_pins(key_pins=MAZE_KEY_PINS)
        self._maze_car = None
        mc = self._ensure_maze_car()
        self._sync_boot_cfg()
        return mc

    def maze_calibrate_gyro(self, settle_ms=500):
        """迷宫双轮静止校准陀螺仪零偏并航向归零。"""
        ok = self._ensure_maze_car().calibrate_gyro(settle_ms=int(settle_ms))
        self._yaw_offset = self._maze_car._yaw_offset
        return ok

    def maze_reset_yaw(self, angle=0.0):
        """迷宫双轮重置当前绝对航向角（逆时针为正）。"""
        mc = self._ensure_maze_car()
        mc.reset_yaw(float(angle))
        self._yaw_offset = mc._yaw_offset

    def maze_get_yaw(self, update=True):
        """迷宫双轮读取当前绝对航向角（逆时针+ / 顺时针-）。"""
        return self._ensure_maze_car().get_yaw(update=bool(update))

    def maze_turn_to(self, target_deg, profile_id=1, max_pct=None, min_pct=None, decel_pct=None, tol_deg=None, loop_ms=10, timeout_ms=None):
        """迷宫双轮闭环绝对角度转向（复用统一旋转引擎 + 指定配置 ID）。"""
        self._ensure_maze_car()
        return self.rotate_to(
            target_deg, profile_id=profile_id,
            max_pct=max_pct, min_pct=min_pct, decel_pct=decel_pct, tol_deg=tol_deg,
            loop_ms=loop_ms, timeout_ms=timeout_ms,
        )

    def maze_turn_by(self, direction='left', angle_deg=None, profile_id=1, mode=None, max_pct=None, min_pct=None, decel_pct=None, tol_deg=None, loop_ms=10, timeout_ms=None):
        """迷宫双轮相对转向（支持 'left'/'right'+角度 或 带符号角度 + 指定配置 ID）。"""
        self._ensure_maze_car()
        return self.rotate(
            direction=direction, angle_deg=angle_deg, profile_id=profile_id,
            mode=mode, max_pct=max_pct, min_pct=min_pct, decel_pct=decel_pct, tol_deg=tol_deg,
            loop_ms=loop_ms, timeout_ms=timeout_ms,
        )

    def maze_turn_strict(self, target_deg, profile_id=1, max_pct=None, min_pct=None, decel_pct=None, tol_deg=None, loop_ms=10, timeout_ms=None):
        """迷宫双轮严格绝对转向：未完全收敛时自动以 >=1.0° 宽松容差补调一次。"""
        self._ensure_maze_car()
        return self.rotate_strict(
            target_deg, profile_id=profile_id,
            tol_deg=tol_deg, max_pct=max_pct, min_pct=min_pct, decel_pct=decel_pct,
            loop_ms=loop_ms, timeout_ms=timeout_ms,
        )

    def maze_snap_cardinal(self, deg=None):
        """将指定角度或当前偏航角就近对齐到正交主方向 (0° / 90° / 180° / -90°)。"""
        mc = self._ensure_maze_car()
        val = None if deg in (None, '', 'current') else float(deg)
        return mc.snap_cardinal(val)

    def _ensure_maze_tof(self):
        """懒加载迷宫板 TOF050C (I2C1: SDA=9, SCL=8)。"""
        if getattr(self, '_tof', None) is None:
            self.init_tof(
                i2c_id=DRV8837_TOF_I2C_ID,
                sda=DRV8837_TOF_SDA,
                scl=DRV8837_TOF_SCL,
                scaling=2,
            )
        return getattr(self, '_tof', None)

    def maze_read_tof_stable(self, samples=3, timeout_ms=250, clear_val=999):
        """迷宫静止多帧 TOF 测距取中值 (mm)，超出量程安全视为空旷 clear_val (999mm)。"""
        mc = self._ensure_maze_car()
        tof = self._ensure_maze_tof()
        use_cont = bool(getattr(self, '_tof_continuous', False))
        return mc.read_tof_stable(
            tof, samples=int(samples), timeout_ms=int(timeout_ms),
            clear_val=int(clear_val), continuous=use_cont,
        )

    def maze_approach_wall(self, target_mm=55.0, approach_pct=58.0, heading=None,
                           tol_mm=4.0, timeout_ms=2500, stop_key=5, loop_ms=10):
        """迷宫两段式 TOF 闭环对中停靠：慢速稳稳停靠至距前墙 target_mm ± tol_mm 处。"""
        mc = self._ensure_maze_car()
        tof = self._ensure_maze_tof()
        use_cont = bool(getattr(self, '_tof_continuous', False))
        hdg = None if heading in (None, '', 'current') else float(heading)
        abort_cb = None
        if stop_key not in (None, '', 0, 'none', False):
            k_id = int(stop_key)
            abort_cb = lambda: self.key_is_pressed(k_id)
        return mc.approach_wall_center(
            tof, heading=hdg, target_mm=float(target_mm),
            approach_pct=float(approach_pct), tol_mm=float(tol_mm),
            timeout_ms=int(timeout_ms), abort_fn=abort_cb,
            continuous=use_cont, loop_ms=int(loop_ms),
        )

    def maze_drive_heading(self, speed_pct=100.0, target_deg=None, kp=1.5, max_corr=25.0):
        """迷宫双轮原项目单步航向锁直行纠偏（target_deg=None 沿用上次目标角）。"""
        mc = self._ensure_maze_car()
        tgt = None if target_deg in (None, '', 'current') else float(target_deg)
        return mc.drive_heading(float(speed_pct), target_deg=tgt, kp=float(kp), max_corr=float(max_corr))

    def maze_move(self, action='forward', speed_pct=40.0):
        """迷宫双轮基础开环运动 (forward/backward/left/right)。"""
        mc = self._ensure_maze_car()
        act = str(action).lower().strip()
        spd = abs(float(speed_pct))
        if act in ('backward', 'back', 'rev', '后退'):
            mc.backward(spd)
        elif act in ('left', 'turn_left', 'ccw', '左转'):
            mc.turn_left(spd)
        elif act in ('right', 'turn_right', 'cw', '右转'):
            mc.turn_right(spd)
        else:
            mc.forward(spd)

    def maze_drive(self, left_pct=0.0, right_pct=0.0):
        """迷宫双轮直接设置左右轮百分比速度 (-100 ~ +100)。"""
        self._ensure_maze_car().drive(float(left_pct), float(right_pct))

    def maze_stop(self, brake=True):
        """迷宫双轮停止（brake=True 执行 11 刹车，False 执行 00 滑行）。"""
        self._ensure_maze_car().stop(brake=bool(brake))

    mazeInit = maze_init
    mazeCalibrateGyro = maze_calibrate_gyro
    mazeResetYaw = maze_reset_yaw
    mazeGetYaw = maze_get_yaw
    mazeTurnTo = maze_turn_to
    mazeTurnBy = maze_turn_by
    mazeTurnStrict = maze_turn_strict
    mazeSnapCardinal = maze_snap_cardinal
    mazeReadTofStable = maze_read_tof_stable
    mazeApproachWall = maze_approach_wall
    mazeDriveHeading = maze_drive_heading
    mazeMove = maze_move
    mazeDrive = maze_drive
    mazeStop = maze_stop

    def strafe_sideways(self, distance_mm, base_yaw=None, rgb=None, keys=None, speed_pwm=CONFIG_STRAFE_SPEED, timeout_ms=None, profile_id=1, loop_ms=15):
        """
        航向死锁全向横移 (左移为正，右移为负)：
        1.156 距离标度补偿 + 前后跑偏对冲 + 陀螺仪姿态锁死 + 平移配置 ID 曲线。
        """
        if timeout_ms is None:
            timeout_ms = max(7500, int(abs(distance_mm) * 45))
        is_left = distance_mm > 0

        eff_dist = abs(distance_mm) * self.strafe_scale_m
        target_ticks = abs(int(eff_dist * self.ticks_per_mm))
        cfg = self.get_move_profile(profile_id)
        v_min = max(1, int(round(cfg['end_min_pct'] * 10.0)))
        v_cruise = max(v_min, int(round(float(speed_pwm))))
        v_decel_start = int(round(cfg['decel_start_pct'] * 10.0))

        motors = (self._lf_motor, self._rf_motor, self._lr_motor, self._rr_motor)
        start_ticks = {i: self.getEncoderCount(i) for i in motors}
        has_enc = any(self.encoders[i] is not None for i in motors)

        if base_yaw is None:
            self.updateMPU6050()
            base_yaw = self.getAngleZ()

        if rgb: rgb.cyan()
        t0 = _now()
        last_yaw_err = 0.0
        avg_tick = 0.0
        last_spd = v_cruise

        while _elapsed(t0) < timeout_ms:
            if not _HAS_MACHINE and not has_enc:
                break
            if keys and keys.is_any_down():
                self.allStop()
                if rgb: rgb.red()
                return 0.0, 0.0, True

            self.updateMPU6050()
            yaw = self.getAngleZ()
            yaw_err = base_yaw - yaw

            cur_lf = abs(self.getEncoderCount(self._lf_motor) - start_ticks[self._lf_motor])
            cur_rf = abs(self.getEncoderCount(self._rf_motor) - start_ticks[self._rf_motor])
            cur_lr = abs(self.getEncoderCount(self._lr_motor) - start_ticks[self._lr_motor])
            cur_rr = abs(self.getEncoderCount(self._rr_motor) - start_ticks[self._rr_motor])
            avg_tick = (cur_lf + cur_rf + cur_lr + cur_rr) / 4.0

            remain_ticks = target_ticks - avg_tick
            if remain_ticks <= 0:
                rev_signs = (
                    1 if is_left else -1,
                    -1 if is_left else 1,
                    -1 if is_left else 1,
                    1 if is_left else -1,
                )
                self._finish_distance_stop(
                    motors, rev_signs, last_spd,
                    brake_mode=cfg['brake_mode'], loop_ms=loop_ms
                )
                break

            cur_mm = avg_tick / self.ticks_per_mm if self.ticks_per_mm > 0 else 0.0
            rem_mm = remain_ticks / self.ticks_per_mm if self.ticks_per_mm > 0 else eff_dist
            spd = compute_profile_speed(
                cur_mm, rem_mm, eff_dist, v_cruise,
                v_min=v_min, accel_dist=cfg['accel_mm'],
                decel_pct=cfg['decel_pct'], linear_decel=cfg['linear_decel'],
                v_decel_start=v_decel_start
            )
            last_spd = spd

            yaw_d = (yaw_err - last_yaw_err) / 0.015
            last_yaw_err = yaw_err
            yaw_corr = yaw_err * 7.5 + yaw_d * 0.18
            yaw_corr = _clamp(yaw_corr, -80.0, 80.0)

            comp_ratio = self.strafe_comp_left if is_left else self.strafe_comp_right
            comp_x = int(spd * comp_ratio)

            if is_left:
                spd_lf = -spd + comp_x - int(yaw_corr)
                spd_rf = spd + comp_x + int(yaw_corr)
                spd_lr = spd + comp_x - int(yaw_corr)
                spd_rr = -spd + comp_x + int(yaw_corr)
            else:
                spd_lf = spd + comp_x - int(yaw_corr)
                spd_rf = -spd + comp_x + int(yaw_corr)
                spd_lr = -spd + comp_x - int(yaw_corr)
                spd_rr = spd + comp_x + int(yaw_corr)

            self.motorRun(self._lf_motor, spd_lf)
            self.motorRun(self._rf_motor, spd_rf)
            self.motorRun(self._lr_motor, spd_lr)
            self.motorRun(self._rr_motor, spd_rr)
            if loop_ms > 0:
                time.sleep_ms(loop_ms)

        self._finish_distance_stop(motors, (0, 0, 0, 0), 0, brake_mode='brake', loop_ms=loop_ms)
        if loop_ms > 0:
            time.sleep_ms(150)
        self.updateMPU6050()
        return ((avg_tick / self.ticks_per_mm / self.strafe_scale_m) if self.ticks_per_mm > 0 else 0.0, self.getAngleZ(), False)

    def strafe_diagonal(self, delta_x_mm, delta_y_mm, base_yaw=None, rgb=None, keys=None, speed_pwm=CONFIG_DIAG_SPEED, timeout_ms=None, profile_id=1, loop_ms=15):
        """
        航向死锁斜向平移 (前后 delta_x_mm，左右 delta_y_mm)
        """
        hypot_dist = math.sqrt(delta_x_mm * delta_x_mm + delta_y_mm * delta_y_mm)
        if hypot_dist < 1.0:
            return 0.0, self.getAngleZ(), False

        if timeout_ms is None:
            timeout_ms = max(7500, int(hypot_dist * 40))

        target_ticks = abs(int(hypot_dist * self.ticks_per_mm))
        cfg = self.get_move_profile(profile_id)
        v_min = max(1, int(round(cfg['end_min_pct'] * 10.0)))
        v_cruise = max(v_min, int(round(float(speed_pwm))))
        v_decel_start = int(round(cfg['decel_start_pct'] * 10.0))

        motors = (self._lf_motor, self._rf_motor, self._lr_motor, self._rr_motor)
        start_ticks = {i: self.getEncoderCount(i) for i in motors}
        has_enc = any(self.encoders[i] is not None for i in motors)

        if base_yaw is None:
            self.updateMPU6050()
            base_yaw = self.getAngleZ()

        if rgb: rgb.yellow()
        t0 = _now()
        last_yaw_err = 0.0
        avg_tick = 0.0

        ratio_x = delta_x_mm / hypot_dist
        ratio_y = delta_y_mm / hypot_dist

        while _elapsed(t0) < timeout_ms:
            if not _HAS_MACHINE and not has_enc:
                break
            if keys and keys.is_any_down():
                self.allStop()
                if rgb: rgb.red()
                return 0.0, 0.0, True

            self.updateMPU6050()
            yaw = self.getAngleZ()
            yaw_err = base_yaw - yaw

            cur_lf = abs(self.getEncoderCount(self._lf_motor) - start_ticks[self._lf_motor])
            cur_rf = abs(self.getEncoderCount(self._rf_motor) - start_ticks[self._rf_motor])
            cur_lr = abs(self.getEncoderCount(self._lr_motor) - start_ticks[self._lr_motor])
            cur_rr = abs(self.getEncoderCount(self._rr_motor) - start_ticks[self._rr_motor])
            avg_tick = (cur_lf + cur_rf + cur_lr + cur_rr) / 4.0

            if (target_ticks - avg_tick) <= 0:
                break

            cur_mm = avg_tick / self.ticks_per_mm if self.ticks_per_mm > 0 else 0.0
            rem_mm = (target_ticks - avg_tick) / self.ticks_per_mm if self.ticks_per_mm > 0 else hypot_dist
            spd = compute_profile_speed(
                cur_mm, rem_mm, hypot_dist, v_cruise,
                v_min=v_min, accel_dist=cfg['accel_mm'],
                decel_pct=cfg['decel_pct'], linear_decel=cfg['linear_decel'],
                v_decel_start=v_decel_start
            )

            yaw_d = (yaw_err - last_yaw_err) / 0.015
            last_yaw_err = yaw_err
            yaw_corr = _clamp(yaw_err * 6.5 + yaw_d * 0.15, -60.0, 60.0)

            vy = spd * ratio_x
            vx = spd * ratio_y
            lf, rf, lr, rr = mecanum_inverse_kinematics(vy, vx, -yaw_corr)

            self.motorRun(self._lf_motor, lf)
            self.motorRun(self._rf_motor, rf)
            self.motorRun(self._lr_motor, lr)
            self.motorRun(self._rr_motor, rr)
            if loop_ms > 0:
                time.sleep_ms(loop_ms)

        self._finish_distance_stop(motors, (0, 0, 0, 0), 0, brake_mode='brake', loop_ms=loop_ms)
        if loop_ms > 0:
            time.sleep_ms(150)
        self.updateMPU6050()
        return ((avg_tick / self.ticks_per_mm) if self.ticks_per_mm > 0 else 0.0, self.getAngleZ(), False)

    def isChassisMoving(self):
        """底盘是否正在运行中"""
        if getattr(self, '_navigating', False):
            return True
        is_m = getattr(self, '_is_moving', None)
        if isinstance(is_m, list):
            for i in self.motors:
                if i < len(is_m) and is_m[i]:
                    return True
        elif isinstance(is_m, dict):
            for i in self.motors:
                if is_m.get(i, False):
                    return True
        last_pwm = getattr(self, '_last_pwm', None)
        if isinstance(last_pwm, list):
            for i in self.motors:
                if i < len(last_pwm) and abs(last_pwm[i]) > 0:
                    return True
        return False

    def pwmControl(self, idx, speed, run_time):
        """指定电机按 PWM 运行指定毫秒后停止"""
        self.motorRun(idx, speed)
        sleep_ms(int(run_time))
        self.motorStop(idx)

# 别名兼容
ESP32S3Robot = Robot
YugegeRobot = Robot

# 单例工厂函数
_global_robot = None

def get_robot(kind='mecanum'):
    global _global_robot
    if _global_robot is None:
        _global_robot = Robot(kind=kind)
    return _global_robot

def create_robot(kind='mecanum'):
    return Robot(kind=kind)

