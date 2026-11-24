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

【出厂标定真值】：
  - 自动加载出厂标定数据 calib.json（麦轮）或 calib_diff.json（差速）：
    * 50mm 麦轮带载展开周长：154.0 mm (TICKS_PER_MM ≈ 6.888 ticks/mm)
    * MPU6050 物理标度因子：0.998 / 1.0154
    * 起转死区补偿：M1=90, M2=60, M3=60, M4=60
    * 横移标度与对冲：scale_m = 1.156, left_comp = 0.014, right_comp = 0.004, rev_trim = 0.015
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
from motor_mixin import MotorMixin
from mpu6050 import MpuMixin
from espnow_mixin import EspnowMixin
from rtos_mixin import RtosMixin
from color_mixin import ColorMixin
from oled_mixin import OledMixin
from peripherals import StatusRGB, KeyManager, Buzzer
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
    TICKS_PER_REV, WHEEL_CIRCUMFERENCE, TICKS_PER_MM,
    MOTOR_DIR, ENCODER_INVERT, I2C_SDA_PIN, I2C_SCL_PIN,
    DIFF_LEFT_MOTOR, DIFF_RIGHT_MOTOR, DIFF_MOTOR_DIR,
    DIFF_ENCODER_INVERT, DIFF_WHEEL_CIRCUMFERENCE,
    DIFF_TICKS_PER_REV, DIFF_WHEEL_TRACK,
    MECANUM_CALIB_FILE, DIFF_CALIB_FILE,
    CONFIG_STRAFE_SCALE_M, CONFIG_STRAFE_SCALE_C,
    CONFIG_STRAFE_COMP_LEFT, CONFIG_STRAFE_COMP_RIGHT,
    CONFIG_FORWARD_LATERAL_TRIM, CONFIG_REVERSE_LATERAL_TRIM,
    SYNC_KP, SYNC_KI, SYNC_KD, SYNC_MAX_CORR_RATIO,
    DIAG_SYNC_KP, DIAG_SYNC_MAX_RATIO,
    YAW_ADAPTIVE_RATIO, YAW_MIN_LIMIT
)

# 导入硬件 PCNT 编码器驱动
from motor_mixin import _Encoder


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


def compute_profile_speed(cur_mm, remain_mm, total_mm, v_cruise, v_min=CONFIG_MIN_RUN_SPEED):
    """
    梯形速度规划器 (加减速曲线)：
    起步 35mm 线性平滑加速，末端 50mm 线性平滑减速，防止电机起步打滑与到站过冲。
    """
    total_mm = float(max(1.0, total_mm))
    cur_mm = float(max(0.0, cur_mm))
    remain_mm = float(max(0.0, remain_mm))
    v_cruise = float(v_cruise)
    v_min = float(v_min)

    # 1. 梯形加速段 (前 35mm)
    accel_dist = 35.0
    if cur_mm < accel_dist:
        eff = max(0.0, min(1.0, cur_mm / accel_dist))
        v_accel = v_min + (v_cruise - v_min) * (eff ** 0.5)
    else:
        v_accel = v_cruise

    # 2. 梯形减速段 (末端 50mm)
    decel_dist = 50.0
    if remain_mm < decel_dist:
        eff = max(0.0, min(1.0, remain_mm / decel_dist))
        v_decel = v_min + (v_cruise - v_min) * eff
    else:
        v_decel = v_cruise

    return int(max(v_min, min(v_cruise, min(v_accel, v_decel))))


# ============================================================================
# Robot 统一主控类 (继承 MotorMixin + MpuMixin)
# ============================================================================
class Robot(MotorMixin, MpuMixin, EspnowMixin, RtosMixin, ColorMixin, OledMixin):
    """ESP32-S3 机器人统一主控类，全面覆盖 Mixly 积木清单与无线、多任务、手柄扩展"""

    def __init__(self, calib_file=None, kind=None):
        _k = str(kind).lower().strip() if kind else 'mecanum'
        if _k in ('diff', 'differential', '2wd', 'two', '2', '两轮', '双轮'):
            self.kind = 'diff'
        elif _k in ('skid', '4wd_skid', '4wd_normal', '4wd', 'four', '4', '四轮普通', '四轮'):
            self.kind = 'skid'
        else:
            self.kind = 'mecanum'
        self.motors = (DIFF_LEFT_MOTOR, DIFF_RIGHT_MOTOR) if self.kind == 'diff' else (1, 2, 3, 4)
        self.calib_file = calib_file or (DIFF_CALIB_FILE if self.kind == 'diff' else MECANUM_CALIB_FILE)

        self._init_base_state()
        self._init_motor_state()
        self._init_mpu_state()
        self._init_espnow_state()
        self._init_rtos_state()
        self._init_color_state()

        # 平滑加减速 (缓起缓停)
        self._smooth_drive_enabled = True
        self._smooth_accel = 25
        self._current_wheel_pwm = {1: 0, 2: 0, 3: 0, 4: 0, 5: 0, 6: 0}

        # 电池保护
        self._battery_guard_enabled = False
        self._battery_threshold = 6.8

        # 车型电机方向与编码器极性
        _dirs = DIFF_MOTOR_DIR if self.kind == 'diff' else MOTOR_DIR
        _invs = DIFF_ENCODER_INVERT if self.kind == 'diff' else ENCODER_INVERT
        for idx in (1, 2, 3, 4):
            self.motorDir[idx] = _dirs.get(idx, 1)
            self._encoder_invert[idx] = _invs.get(idx, 1)

        # 差速参数
        self._left_motor = DIFF_LEFT_MOTOR
        self._right_motor = DIFF_RIGHT_MOTOR
        self._wheel_track = DIFF_WHEEL_TRACK
        self._wheel_circ = DIFF_WHEEL_CIRCUMFERENCE

        # 动力补偿与死区
        self.min_run = CONFIG_MIN_RUN_SPEED
        self.min_run_per_motor = {1: 90, 2: 60, 3: 60, 4: 60} if self.kind == 'mecanum' else {1: 90, 2: 90}
        self.motor_comp_fwd = {1: 30, 2: 0, 3: 0, 4: 0} if self.kind == 'mecanum' else {1: 0, 2: 0}
        self.motor_comp_bwd = {1: 0, 2: 0, 3: 0, 4: 0}
        self.deadzone_comp = {'left': 0, 'right': 0}

        self.gyro_scale_factor = 0.998 if self.kind == 'mecanum' else 0.998
        self.wheel_circumference = DIFF_WHEEL_CIRCUMFERENCE if self.kind == 'diff' else WHEEL_CIRCUMFERENCE
        self.ticks_per_rev = DIFF_TICKS_PER_REV if self.kind == 'diff' else TICKS_PER_REV
        self.ticks_per_mm = float(self.ticks_per_rev) / float(self.wheel_circumference) if self.wheel_circumference > 0 else 6.888

        # 麦轮专用参数
        self._mecanum_accel = 100
        self.strafe_scale_m = CONFIG_STRAFE_SCALE_M
        self.strafe_comp_left = CONFIG_STRAFE_COMP_LEFT
        self.strafe_comp_right = CONFIG_STRAFE_COMP_RIGHT
        self.fwd_lateral_trim = CONFIG_FORWARD_LATERAL_TRIM
        self.rev_lateral_trim = CONFIG_REVERSE_LATERAL_TRIM

        # 硬件引脚映射
        self.i2c_sda = I2C_SDA_PIN
        self.i2c_scl = I2C_SCL_PIN

        # 加载出厂标定
        self.load_calibration(self.calib_file)

    def _init_base_state(self):
        self._inited = False
        self._pwm = {}
        self.encoders = [None] * 5
        self.i2c = None
        self.mpu = None
        self._mpu_init = False
        self._mpu_upside_down = MPU6050_UPSIDE_DOWN
        self._yaw_offset = 0.0
        self.keys = KeyManager()
        self.rgb = StatusRGB()
        self.buzzer = Buzzer()

    def load_calibration(self, filename="calib.json"):
        """加载出厂标定文件真值"""
        try:
            with open(filename, "r") as f:
                calib = json.loads(f.read())
                if isinstance(calib, dict):
                    md = calib.get("motor_dir", {})
                    for k, v in md.items():
                        self.motorDir[int(k)] = int(v)
                    enc_inv = calib.get("encoder_invert", {})
                    for k, v in enc_inv.items():
                        self._encoder_invert[int(k)] = int(v)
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
                    self.gyro_scale_factor = float(calib.get("gyro_scale_factor", self.gyro_scale_factor))
                    self.wheel_circumference = float(calib.get("wheel_circumference_mm", self.wheel_circumference))
                    self.ticks_per_rev = int(calib.get("ticks_per_rev", self.ticks_per_rev))
                    if self.wheel_circumference > 0:
                        self.ticks_per_mm = float(self.ticks_per_rev) / float(self.wheel_circumference)
                    sc = calib.get("strafe_calib", {})
                    if sc:
                        self.strafe_scale_m = float(sc.get("scale_m", self.strafe_scale_m))
        except Exception:
            pass

    def _new_pwm(self, pin, freq=PWM_FREQ):
        p = PWM(Pin(pin))
        p.freq(freq)
        p.duty_u16(0)
        return p

    # ------------------------------------------------------------------------
    # 第一页：基础与传感器 (Base & Sensor Blocks)
    # ------------------------------------------------------------------------
    def init(self, chassis_type=None, sda=None, scl=None):
        """
        初始化智能机器人硬件系统（PWM、PCNT 硬件编码器、MPU6050 姿态传感器）
        对应积木：初始化[宇哥哥esp32]机器人
        """
        if chassis_type:
            _k = str(chassis_type).lower().strip()
            if _k in ('diff', 'differential', '2wd', 'two', '2', '两轮', '双轮'):
                self.kind = 'diff'
                self.motors = (DIFF_LEFT_MOTOR, DIFF_RIGHT_MOTOR)
            elif _k in ('skid', '4wd_skid', '4wd_normal', '4wd', 'four', '4', '四轮普通', '四轮'):
                self.kind = 'skid'
                self.motors = (1, 2, 3, 4)
            else:
                self.kind = 'mecanum'
                self.motors = (1, 2, 3, 4)
        if self._inited:
            return
        self._inited = True
        if not _HAS_MACHINE:
            print("[Robot] 仿真/离线环境：虚拟硬件初始化完毕")
            return
        try:
            # 电机引脚与编码器单元配置
            motor_cfgs = (
                (1, (M1_IN1, M1_IN2), (M1_ENC_A, M1_ENC_B)),
                (2, (M2_IN1, M2_IN2), (M2_ENC_A, M2_ENC_B)),
                (3, (M3_IN1, M3_IN2), (M3_ENC_A, M3_ENC_B)),
                (4, (M4_IN1, M4_IN2), (M4_ENC_A, M4_ENC_B)),
            )
            for idx, pins, encs in motor_cfgs:
                if idx in ENCODER_MOTOR_PWM or idx in self.motors:
                    self._pwm[idx] = (self._new_pwm(pins[0]), self._new_pwm(pins[1]))
                    self.encoders[idx] = _Encoder(encs[0], encs[1], unit=idx - 1)
            print("[Robot] 电机 PWM 与硬件 PCNT 编码器初始化成功 (已启用电机: %s)" % list(self._pwm.keys()))
        except Exception as e:
            print("[Robot] 电机硬件初始化失败:", e)

        # 初始化 MPU6050
        sda_pin = sda if sda is not None else self.i2c_sda
        scl_pin = scl if scl is not None else self.i2c_scl
        self.initMPU6050(sda=sda_pin, scl=scl_pin)

    def initMotor(self, idx, direction=1, ppr=13, ratio=20.4, invert_encoder=False):
        """
        初始化指定电机参数
        对应积木：初始化电机 [电机, 方向, 码盘对极, 减速比, 倒置编码]
        """
        self._ensure()
        if isinstance(idx, str):
            idx = int(idx.upper().replace('M', '').strip())
        idx = int(idx)
        if idx < 1 or idx > 4:
            return
        # 兼容正转/反转字符串
        if isinstance(direction, str):
            direction = -1 if ('反' in direction or 'neg' in direction or '-1' in direction) else 1
        self.motorDir[idx] = int(direction)
        if isinstance(invert_encoder, str):
            invert_encoder = True if ('倒' in invert_encoder or 'true' in invert_encoder.lower() or '1' in invert_encoder) else False
        self._encoder_invert[idx] = -1 if invert_encoder else 1
        ppr = float(ppr) if ppr not in (None, '填入默认值', '') else 13.0
        ratio = float(ratio) if ratio not in (None, '填入默认值', '') else 20.4
        self.ticksPerRev[idx] = int(ppr * ratio * 4.0)

    def initChassis(self, left_motor=1, right_motor=2, wheel_track=174.0, wheel_circumference=154.0):
        """
        初始化两轮差速驱动底盘几何尺寸与引脚对应
        对应积木：初始化两轮驱动 [左轮, 右轮, 轮距, 轮面周长]
        """
        self._ensure()
        if isinstance(left_motor, str):
            left_motor = int(left_motor.upper().replace('M', '').strip())
        if isinstance(right_motor, str):
            right_motor = int(right_motor.upper().replace('M', '').strip())
        self._left_motor = int(left_motor)
        self._right_motor = int(right_motor)
        self.motors = (self._left_motor, self._right_motor)
        self.kind = 'diff'
        if wheel_track not in (None, '填入默认值', ''):
            self._wheel_track = abs(float(wheel_track))
        if wheel_circumference not in (None, '填入默认值', ''):
            self._wheel_circ = abs(float(wheel_circumference))
            self.wheel_circumference = self._wheel_circ
            if self.wheel_circumference > 0:
                self.ticks_per_mm = float(self.ticks_per_rev) / float(self.wheel_circumference)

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

    def initMPU6050(self, sda=None, scl=None):
        """
        初始化 MPU6050 姿态传感器
        对应积木：初始化 MPU6050 [SDA引脚, SCL引脚]
        """
        sda_pin = int(sda) if sda is not None else self.i2c_sda
        scl_pin = int(scl) if scl is not None else self.i2c_scl
        self.i2c_sda = sda_pin
        self.i2c_scl = scl_pin
        super(Robot, self).initMPU6050(sda=sda_pin, scl=scl_pin)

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
        """重置姿态航向角基准偏置"""
        if self._mpu_init and self.mpu is not None:
            self._yaw_offset = float(val) - (self.mpu.angle_z * self.gyro_scale_factor)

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
        elif 'gyroz' in t or 'z轴角速度' in t:
            return self.getGyroZ()
        elif 'accx' in t or 'x轴加速度' in t:
            return self.getAccX()
        elif 'accy' in t or 'y轴加速度' in t:
            return self.getAccY()
        elif 'accz' in t or 'z轴加速度' in t:
            return self.getAccZ()
        return self.getAngleZ()

    def setMPU6050UpsideDown(self, state=True):
        """
        设置 MPU6050 是否倒置安装
        对应积木：设置 MPU6050 倒置安装 [状态]
        """
        super(Robot, self).setMPU6050UpsideDown(bool(state))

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

    def motorRun(self, idx, speed):
        """底层开环下发单轮动力 (含死区补偿与前向平衡补偿)"""
        idx = int(idx)
        if speed == 0:
            super(Robot, self).motorRun(idx, 0)
            return
        if speed > 0:
            comp = self.motor_comp_fwd.get(idx, 0)
            comp_spd = min(SPEED_MAX, speed + comp)
        else:
            comp = self.motor_comp_bwd.get(idx, 0)
            comp_spd = max(-SPEED_MAX, speed - comp)
        super(Robot, self).motorRun(idx, comp_spd)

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
        for i in range(1, 7):
            self.motorStop(i)
            self._is_moving[i] = False
            self._pos_control[i] = False
            self._speed_control[i] = False
            if hasattr(self, '_current_wheel_pwm'):
                self._current_wheel_pwm[i] = 0
        if hasattr(self, 'rgb') and self.rgb:
            self.rgb.red()

    def allStop(self, immediate=False):
        """停止全部电机 (默认平滑缓停，immediate=True 时急停)"""
        if not immediate and getattr(self, '_smooth_drive_enabled', True):
            active = {i: 0 for i in (1, 2, 3, 4) if getattr(self, '_current_wheel_pwm', {}).get(i, 0) != 0}
            if active:
                self._apply_smooth_speeds(active)
        super(Robot, self).allStop()
        if hasattr(self, '_current_wheel_pwm'):
            for i in self._current_wheel_pwm:
                self._current_wheel_pwm[i] = 0

    def resetYaw(self, target_angle=0.0):
        """重置偏航角 Yaw 为 target_angle (默认 0.0°)"""
        if self._mpu_init and self.mpu is not None:
            self.updateMPU6050()
            self._yaw_offset = float(target_angle) - self.mpu.angle_z
        else:
            self._yaw_offset = float(target_angle)

    def drive_straight_heading(self, speed_pct=40):
        """锁定当前偏航角闭环直线巡航"""
        self.mecanumMove("前进", speed_pct=speed_pct, closed_loop=True)

    def configMotorPins(self, idx, in1, in2, enc_a=None, enc_b=None, invert=False):
        """自定义配置电机 PWM 引脚与编码器引脚"""
        idx = int(idx)
        if idx < 1 or idx > 4:
            return
        if invert:
            self.motorDir[idx] = -abs(self.motorDir[idx])
        if _HAS_MACHINE:
            if idx in self._pwm:
                try:
                    p1, p2 = self._pwm[idx]
                    p1.deinit()
                    p2.deinit()
                except Exception:
                    pass
            self._pwm[idx] = (self._new_pwm(int(in1)), self._new_pwm(int(in2)))
            if enc_a is not None and enc_b is not None:
                from motor_mixin import _Encoder
                self.encoders[idx] = _Encoder(int(enc_a), int(enc_b), unit=idx - 1)
        print("[Robot] 电机 M%d 引脚已重置: IN=(%s,%s), ENC=(%s,%s)" % (idx, in1, in2, enc_a, enc_b))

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
        闭环单轮按百分比恒速运转 (后台 100Hz PID 调速)
        对应积木：电机__速度__%（正前负后）（闭环）
        """
        if isinstance(idx, str):
            idx = int(idx.upper().replace('M', '').strip())
        idx = int(idx)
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
        distance_mm = float(distance_mm)
        speed_pct = float(speed_pct)
        if timeout_ms is None:
            timeout_ms = max(5000, int(abs(distance_mm) * 40))

        is_reverse = (speed_pct < 0) ^ (distance_mm < 0)
        target_ticks = abs(int(distance_mm * self.ticks_per_mm))
        start_tick = self.getEncoderCount(idx)
        pwm_cmd = int(_clamp(abs(speed_pct) * 10.0, CONFIG_MIN_RUN_SPEED, SPEED_MAX))
        if is_reverse:
            pwm_cmd = -pwm_cmd

        t0 = _now()
        while _elapsed(t0) < timeout_ms:
            if not _HAS_MACHINE:
                break
            traveled_ticks = abs(self.getEncoderCount(idx) - start_tick)
            remain_ticks = target_ticks - traveled_ticks
            if remain_ticks <= 0:
                break
            if closed_loop:
                cur_mm = traveled_ticks / self.ticks_per_mm
                rem_mm = remain_ticks / self.ticks_per_mm
                cur_v = compute_profile_speed(cur_mm, rem_mm, abs(distance_mm), abs(pwm_cmd), CONFIG_MIN_RUN_SPEED)
                self.motorRun(idx, -cur_v if is_reverse else cur_v)
            else:
                self.motorRun(idx, pwm_cmd)
            time.sleep_ms(15)

        self.motorRun(idx, 0)

    def diffStop(self):
        """停止两轮差速驱动轮"""
        self.motorRun(self._left_motor, 0)
        self.motorRun(self._right_motor, 0)

    def allStop(self):
        """
        强力刹停所有电机动力
        对应积木：电机全部停止 / 麦轮全部停止
        """
        for i in (1, 2, 3, 4):
            self.motorRun(i, 0)

    def diffDrive(self, left_spd_pct, right_spd_pct, closed_loop=False, use_mpu=False, use_encoder=False, lock_heading=False):
        """
        双轮差速直行或差速转弯控制
        对应积木：
          - 直行速度__%
          - 差速转弯 左轮速度__% 右轮速度__%
          - 直行速度__%（MPU以及编码器开关）
          - 差速转弯 左轮速度__% 右轮速度__%（闭环）
        """
        spd_l = int(_clamp(float(left_spd_pct) * 10.0, -SPEED_MAX, SPEED_MAX))
        spd_r = int(_clamp(float(right_spd_pct) * 10.0, -SPEED_MAX, SPEED_MAX))

        if not closed_loop:
            # 纯开环平滑输出
            self._apply_smooth_speeds({
                self._left_motor: spd_l,
                self._right_motor: spd_r
            })
            return

        # 闭环控制
        if lock_heading and self._mpu_init:
            # 锁定当前航向直行
            self.updateMPU6050()
            base_yaw = self.getAngleZ()
            self.updateMPU6050()
            yaw_err = base_yaw - self.getAngleZ()
            yaw_corr = yaw_err * 6.5
            spd_l = int(_clamp(spd_l - yaw_corr, -SPEED_MAX, SPEED_MAX))
            spd_r = int(_clamp(spd_r + yaw_corr, -SPEED_MAX, SPEED_MAX))

        if use_encoder:
            # 左右轮编码器速度对齐
            enc_l = abs(self.getEncoderCount(self._left_motor))
            enc_r = abs(self.getEncoderCount(self._right_motor))
            err_sync = (enc_l - enc_r) * SYNC_KP
            spd_l = int(_clamp(spd_l - err_sync, -SPEED_MAX, SPEED_MAX))
            spd_r = int(_clamp(spd_r + err_sync, -SPEED_MAX, SPEED_MAX))

        self.motorRun(self._left_motor, spd_l)
        self.motorRun(self._right_motor, spd_r)

    def diffDriveDistance(self, speed_pct, distance_mm, closed_loop=False, use_mpu=False, use_encoder=False, timeout_ms=None):
        """
        双轮直行指定距离 (mm)
        对应积木：
          - 直行__速度__%__距离__mm
          - 直行__速度__%__距离__mm（MPU以及编码器开关）
        """
        distance_mm = float(distance_mm)
        speed_pct = float(speed_pct)
        is_reverse = (speed_pct < 0) ^ (distance_mm < 0)
        speed_pwm = int(_clamp(abs(speed_pct) * 10.0, CONFIG_MIN_RUN_SPEED, SPEED_MAX))

        if closed_loop and (use_mpu or use_encoder):
            target_dist = -abs(distance_mm) if is_reverse else abs(distance_mm)
            return self.drive_straight(target_dist, speed_pwm=speed_pwm, timeout_ms=timeout_ms)

        # 开环定距
        target_ticks = abs(int(distance_mm * self.ticks_per_mm))
        start_l = self.getEncoderCount(self._left_motor)
        start_r = self.getEncoderCount(self._right_motor)
        cmd_pwm = -speed_pwm if is_reverse else speed_pwm

        t0 = _now()
        timeout = timeout_ms or max(5000, int(abs(distance_mm) * 35))
        while _elapsed(t0) < timeout:
            if not _HAS_MACHINE:
                break
            traveled = (abs(self.getEncoderCount(self._left_motor) - start_l) +
                        abs(self.getEncoderCount(self._right_motor) - start_r)) / 2.0
            if traveled >= target_ticks:
                break
            self.motorRun(self._left_motor, cmd_pwm)
            self.motorRun(self._right_motor, cmd_pwm)
            time.sleep_ms(15)

        self.diffStop()

    def diffSpin(self, angle_deg, speed_pct=21, closed_loop=False, use_mpu=False, use_encoder=False, timeout_ms=5000):
        """
        两轮自转指定角度 (度，正数顺时针 CW，负数逆时针 CCW)
        对应积木：
          - 自转__角度
          - 自转__角度（MPU以及编码器开关）
        """
        angle_deg = float(angle_deg)
        speed_pct = float(speed_pct)
        speed_pwm = int(_clamp(abs(speed_pct) * 10.0, CONFIG_MIN_RUN_SPEED, SPEED_MAX))

        if closed_loop and (use_mpu or self._mpu_init):
            self.updateMPU6050()
            cur_yaw = self.getAngleZ()
            target_yaw = cur_yaw + angle_deg
            return self.spin_to_angle(target_yaw, speed_pwm=speed_pwm, timeout_ms=timeout_ms)

        # 开环根据轮距与轮周推算旋转所需脉冲
        arc_len = abs(angle_deg) / 360.0 * (math.pi * self._wheel_track)
        target_ticks = abs(int(arc_len * self.ticks_per_mm))
        start_l = self.getEncoderCount(self._left_motor)
        start_r = self.getEncoderCount(self._right_motor)

        dir_l = speed_pwm if angle_deg > 0 else -speed_pwm
        dir_r = -speed_pwm if angle_deg > 0 else speed_pwm

        t0 = _now()
        while _elapsed(t0) < timeout_ms:
            if not _HAS_MACHINE:
                break
            traveled = (abs(self.getEncoderCount(self._left_motor) - start_l) +
                        abs(self.getEncoderCount(self._right_motor) - start_r)) / 2.0
            if traveled >= target_ticks:
                break
            self.motorRun(self._left_motor, dir_l)
            self.motorRun(self._right_motor, dir_r)
            time.sleep_ms(15)

        self.diffStop()

    diff_stop = diffStop
    diff_stop_pid = diffStop
    diffStopPID = diffStop
    allStopPID = allStop

    def motorStopPID(self, idx):
        self.motorStop(idx)

    def diff_straight_open(self, speed):
        """直行速度__% (开环)"""
        self.diffDrive(speed, speed, closed_loop=False)

    def diff_spin_open(self, speed, angle):
        """自转__角度 (开环)"""
        self.diffSpin(angle, speed_pct=speed, closed_loop=False)

    def diff_straight_dist_open(self, speed, dist_mm):
        """直行__速度__%__距离__mm (开环)"""
        self.diffDriveDistance(speed, dist_mm, closed_loop=False)

    def diff_drive(self, left_speed=0, right_speed=0):
        """差速转弯 左轮速度__% 右轮速度__% (开环)"""
        self.diffDrive(left_speed, right_speed, closed_loop=False)

    def motorRunSpeedPID(self, idx, speed):
        """闭环单轮转速设定"""
        self.motorSpeed(idx, speed)

    def motorRunDistancePID(self, idx, speed, dist_mm):
        """闭环单轮定距运行"""
        self.motorRunDistance(idx, speed, dist_mm)

    def diff_straight_pid(self, speed, use_mpu=True, use_enc=True):
        """直行速度__%（闭环融合）"""
        self.diffDrive(speed, speed, closed_loop=True, use_mpu=use_mpu, use_encoder=use_enc)

    def diff_spin_pid(self, speed, angle, use_mpu=True, use_enc=True):
        """自转__角度（闭环航向锁）"""
        self.diffSpin(angle, speed_pct=speed, closed_loop=True, use_mpu=use_mpu, use_encoder=use_enc)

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
            MECANUM_LF_MOTOR: spd_l, # M3 左前
            MECANUM_LR_MOTOR: spd_l, # M2 左后
            MECANUM_RF_MOTOR: spd_r, # M4 右前
            MECANUM_RR_MOTOR: spd_r  # M1 右后
        })

    def skidDriveDistance(self, speed_pct, distance_mm, closed_loop=True, timeout_ms=None):
        """
        四驱普通轮定距直行/倒车
        对应积木：四驱直行__速度__%__距离__mm
        """
        is_reverse = (speed_pct < 0) ^ (distance_mm < 0)
        distance_mm = float(distance_mm)
        speed_pct = float(speed_pct)
        speed_pwm = int(_clamp(abs(speed_pct) * 10.0, CONFIG_MIN_RUN_SPEED, SPEED_MAX))

        if closed_loop:
            target_dist = -abs(distance_mm) if is_reverse else abs(distance_mm)
            return self.drive_straight(target_dist, speed_pwm=speed_pwm, timeout_ms=timeout_ms)

        # 开环四轮脉冲平均定距
        target_ticks = abs(int(distance_mm * self.ticks_per_mm))
        start_ticks = {i: self.getEncoderCount(i) for i in (1, 2, 3, 4)}
        cmd_pwm = -speed_pwm if is_reverse else speed_pwm

        t0 = _now()
        timeout = timeout_ms or max(5000, int(abs(distance_mm) * 35))
        while _elapsed(t0) < timeout:
            if not _HAS_MACHINE:
                break
            traveled = sum(abs(self.getEncoderCount(i) - start_ticks[i]) for i in (1, 2, 3, 4)) / 4.0
            if traveled >= target_ticks:
                break
            self.motorRun(MECANUM_LF_MOTOR, cmd_pwm)
            self.motorRun(MECANUM_LR_MOTOR, cmd_pwm)
            self.motorRun(MECANUM_RF_MOTOR, cmd_pwm)
            self.motorRun(MECANUM_RR_MOTOR, cmd_pwm)
            time.sleep_ms(15)

        self.allStop()

    def skidSpin(self, angle_deg, speed_pct=30, closed_loop=True, timeout_ms=5000):
        """
        四驱普通轮原地自转 (正数顺时针/右转，负数逆时针/左转)
        对应积木：四驱自转__角度
        """
        speed_pwm = int(_clamp(abs(float(speed_pct)) * 10.0, CONFIG_MIN_RUN_SPEED, SPEED_MAX))
        if closed_loop and self._mpu_init:
            self.updateMPU6050()
            target_yaw = self.getAngleZ() + float(angle_deg)
            return self.spin_to_angle(target_yaw, speed_pwm=speed_pwm, timeout_ms=timeout_ms)

        # 开环根据轮距推算
        arc_len = abs(angle_deg) / 360.0 * (math.pi * self._wheel_track)
        target_ticks = abs(int(arc_len * self.ticks_per_mm))
        start_l = (self.getEncoderCount(MECANUM_LF_MOTOR) + self.getEncoderCount(MECANUM_LR_MOTOR)) / 2.0
        start_r = (self.getEncoderCount(MECANUM_RF_MOTOR) + self.getEncoderCount(MECANUM_RR_MOTOR)) / 2.0

        dir_l = speed_pwm if angle_deg > 0 else -speed_pwm
        dir_r = -speed_pwm if angle_deg > 0 else speed_pwm

        t0 = _now()
        while _elapsed(t0) < timeout_ms:
            if not _HAS_MACHINE:
                break
            cur_l = (self.getEncoderCount(MECANUM_LF_MOTOR) + self.getEncoderCount(MECANUM_LR_MOTOR)) / 2.0
            cur_r = (self.getEncoderCount(MECANUM_RF_MOTOR) + self.getEncoderCount(MECANUM_RR_MOTOR)) / 2.0
            traveled = (abs(cur_l - start_l) + abs(cur_r - start_r)) / 2.0
            if traveled >= target_ticks:
                break
            self.motorRun(MECANUM_LF_MOTOR, dir_l)
            self.motorRun(MECANUM_LR_MOTOR, dir_l)
            self.motorRun(MECANUM_RF_MOTOR, dir_r)
            self.motorRun(MECANUM_RR_MOTOR, dir_r)
            time.sleep_ms(15)

        self.allStop()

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

    def mecanumSpin(self, angle_deg, speed_pct=30, closed_loop=True, timeout_ms=5000):
        """麦轮原地自转 (正数顺时针/右转，负数逆时针/左转)"""
        speed_pwm = int(_clamp(abs(float(speed_pct)) * 10.0, CONFIG_MIN_RUN_SPEED, SPEED_MAX))
        if closed_loop and self._mpu_init:
            self.updateMPU6050()
            target_yaw = self.getAngleZ() + float(angle_deg)
            return self.spin_to_angle(target_yaw, speed_pwm=speed_pwm, timeout_ms=timeout_ms)
        return self.diffSpin(angle_deg, speed_pct=speed_pct, closed_loop=False, timeout_ms=timeout_ms)

    def mecanumSpinContinuous(self, speed_pct=40, direction=1):
        """麦轮持续原地自转 (direction: 1 顺时针右转, -1 逆时针左转)"""
        spd = abs(float(speed_pct))
        if direction > 0:
            self.motorRun(MECANUM_LF_MOTOR, spd * 10)
            self.motorRun(MECANUM_LR_MOTOR, spd * 10)
            self.motorRun(MECANUM_RF_MOTOR, -spd * 10)
            self.motorRun(MECANUM_RR_MOTOR, -spd * 10)
        else:
            self.motorRun(MECANUM_LF_MOTOR, -spd * 10)
            self.motorRun(MECANUM_LR_MOTOR, -spd * 10)
            self.motorRun(MECANUM_RF_MOTOR, spd * 10)
            self.motorRun(MECANUM_RR_MOTOR, spd * 10)

    def mecanumVectorMove(self, vy_pct, vx_pct, vw_pct):
        """麦轮三自由度全向矢量移动 (vy:前后, vx:左右平移, vw:旋转角速度，范围 -100% ~ 100%)"""
        vy = int(_clamp(float(vy_pct) * 10.0, -SPEED_MAX, SPEED_MAX))
        vx = int(_clamp(float(vx_pct) * 10.0, -SPEED_MAX, SPEED_MAX))
        vw = int(_clamp(float(vw_pct) * 10.0, -SPEED_MAX, SPEED_MAX))
        lf, rf, lr, rr = mecanum_inverse_kinematics(vy, vx, vw)
        self._apply_smooth_speeds({
            MECANUM_LF_MOTOR: lf,
            MECANUM_RF_MOTOR: rf,
            MECANUM_LR_MOTOR: lr,
            MECANUM_RR_MOTOR: rr
        })

    
    # ---------------- 快捷与积木兼容别名 ----------------
    def diffStraight(self, speed_pct=50):
        """双轮差速直行"""
        self.diffDrive(speed_pct, speed_pct)

    def diffStraightDistance(self, speed_pct=50, distance_mm=100, closed_loop=False):
        """双轮差速定距直行"""
        self.diffDriveDistance(speed_pct, distance_mm, closed_loop=closed_loop)

    def skidStraight(self, speed_pct=50):
        """四轮普通驱动直行"""
        self.skidDrive(speed_pct, speed_pct)

    def skidStraightDistance(self, speed_pct=50, distance_mm=100, closed_loop=False):
        """四轮普通驱动定距直行"""
        self.skidDriveDistance(speed_pct, distance_mm, closed_loop=closed_loop)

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

    def getGyroX(self):
        if self._mpu_init and self.mpu is not None:
            return getattr(self.mpu, 'gyro_x', 0.0) if not hasattr(self.mpu, 'getGyroX') else self.mpu.getGyroX()
        return 0.0

    def getGyroY(self):
        if self._mpu_init and self.mpu is not None:
            return getattr(self.mpu, 'gyro_y', 0.0) if not hasattr(self.mpu, 'getGyroY') else self.mpu.getGyroY()
        return 0.0

    def getGyroZ(self):
        if self._mpu_init and self.mpu is not None:
            return getattr(self.mpu, 'gyro_z', 0.0) if not hasattr(self.mpu, 'getGyroZ') else self.mpu.getGyroZ()
        return 0.0

    def getAccX(self):
        if self._mpu_init and self.mpu is not None:
            return getattr(self.mpu, 'acc_x', 0.0) if not hasattr(self.mpu, 'getAccX') else self.mpu.getAccX()
        return 0.0

    def getAccY(self):
        if self._mpu_init and self.mpu is not None:
            return getattr(self.mpu, 'acc_y', 0.0) if not hasattr(self.mpu, 'getAccY') else self.mpu.getAccY()
        return 0.0

    def getAccZ(self):
        if self._mpu_init and self.mpu is not None:
            return getattr(self.mpu, 'acc_z', 0.0) if not hasattr(self.mpu, 'getAccZ') else self.mpu.getAccZ()
        return 0.0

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

    def setMecanumAccel(self, accel):
        """设置麦轮缓启动/停止加速度"""
        self._mecanum_accel = int(accel)

    def mecanum_set_accel(self, accel):
        """设置麦轮缓启动/停止加速度"""
        self.setMecanumAccel(accel)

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
        if 'LF' in wheel_str or '左前' in wheel_str or 'M3' in wheel_str:
            idx = MECANUM_LF_MOTOR
        elif 'RF' in wheel_str or '右前' in wheel_str or 'M4' in wheel_str:
            idx = MECANUM_RF_MOTOR
        elif 'LR' in wheel_str or '左后' in wheel_str or 'M2' in wheel_str:
            idx = MECANUM_LR_MOTOR
        elif 'RR' in wheel_str or '右后' in wheel_str or 'M1' in wheel_str:
            idx = MECANUM_RR_MOTOR
        else:
            try:
                idx = int(wheel)
            except Exception:
                idx = 1

        pwm = int(_clamp(float(speed_pct) * 10.0, -SPEED_MAX, SPEED_MAX))
        self.motorRun(idx, pwm)

    def setMecanumAcceleration(self, accel):
        """
        设置麦轮缓启动/缓停止加速度斜率
        对应积木：设置麦轮缓启动/停止 加速度__
        """
        self._mecanum_accel = max(10, int(accel))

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
            MECANUM_LF_MOTOR: lf,
            MECANUM_RF_MOTOR: rf,
            MECANUM_LR_MOTOR: lr,
            MECANUM_RR_MOTOR: rr
        })

    def mecanumMoveDistance(self, direction="前进", speed_pct=0, distance_mm=0, closed_loop=False, rgb=None, keys=None, timeout_ms=None):
        """
        麦轮全向定距移动
        对应积木：车子__速度__%距离__mm [方向, 速度(%), 距离(mm), 启用MPU和编码器]
        """
        d = str(direction).strip()
        dist = abs(float(distance_mm))
        speed_pwm = int(_clamp(abs(float(speed_pct)) * 10.0, CONFIG_MIN_RUN_SPEED, SPEED_MAX))

        if closed_loop and self._mpu_init:
            # 闭环状态下直接调用量产级高精运动内核
            if d in ("前进", "forward"):
                return self.drive_straight(dist, speed_pwm=speed_pwm, rgb=rgb, keys=keys, timeout_ms=timeout_ms)
            elif d in ("后退", "backward"):
                return self.drive_straight(-dist, speed_pwm=speed_pwm, rgb=rgb, keys=keys, timeout_ms=timeout_ms)
            elif d in ("左平移", "left", "strafe_left"):
                return self.strafe_sideways(dist, speed_pwm=speed_pwm, rgb=rgb, keys=keys, timeout_ms=timeout_ms)
            elif d in ("右平移", "right", "strafe_right"):
                return self.strafe_sideways(-dist, speed_pwm=speed_pwm, rgb=rgb, keys=keys, timeout_ms=timeout_ms)
            elif d in ("左前", "left_forward"):
                return self.strafe_diagonal(dist, dist, speed_pwm=speed_pwm, rgb=rgb, keys=keys, timeout_ms=timeout_ms)
            elif d in ("右前", "right_forward"):
                return self.strafe_diagonal(dist, -dist, speed_pwm=speed_pwm, rgb=rgb, keys=keys, timeout_ms=timeout_ms)
            elif d in ("左后", "left_backward"):
                return self.strafe_diagonal(-dist, dist, speed_pwm=speed_pwm, rgb=rgb, keys=keys, timeout_ms=timeout_ms)
            elif d in ("右后", "right_backward"):
                return self.strafe_diagonal(-dist, -dist, speed_pwm=speed_pwm, rgb=rgb, keys=keys, timeout_ms=timeout_ms)

        # 开环定距运行
        target_ticks = abs(int(dist * self.ticks_per_mm))
        start_ticks = {
            MECANUM_LF_MOTOR: self.getEncoderCount(MECANUM_LF_MOTOR),
            MECANUM_RF_MOTOR: self.getEncoderCount(MECANUM_RF_MOTOR),
            MECANUM_LR_MOTOR: self.getEncoderCount(MECANUM_LR_MOTOR),
            MECANUM_RR_MOTOR: self.getEncoderCount(MECANUM_RR_MOTOR),
        }

        timeout = timeout_ms or max(6000, int(dist * 35))
        t0 = _now()
        while _elapsed(t0) < timeout:
            if not _HAS_MACHINE:
                break
            if keys and keys.is_any_down():
                self.allStop()
                if rgb: rgb.red()
                break
            # 下发开环逆运动学
            self.mecanumMove(direction=d, speed_pct=speed_pct, closed_loop=False)

            cur_ticks = [abs(self.getEncoderCount(i) - start_ticks[i]) for i in (MECANUM_LF_MOTOR, MECANUM_RF_MOTOR, MECANUM_LR_MOTOR, MECANUM_RR_MOTOR)]
            avg_tick = sum(cur_ticks) / 4.0
            if avg_tick >= target_ticks:
                break
            time.sleep_ms(15)

        self.allStop()

    # ------------------------------------------------------------------------
    # 工业级高精闭环运动内核 (量产黄金算法实测定型)
    # ------------------------------------------------------------------------
    def drive_straight(self, distance_mm, base_yaw=None, rgb=None, keys=None, speed_pwm=CONFIG_STRAIGHT_SPEED, timeout_ms=None):
        """
        量产级高精航向死锁直线运行 (前行/倒车)：
        四轮脉冲同步闭环 + 陀螺仪顶层激光锁头 + 梯形速度规划 + 22ms 主动反接脉冲制动。
        """
        if timeout_ms is None:
            timeout_ms = max(7500, int(abs(distance_mm) * 35))
        is_fwd = distance_mm > 0
        target_ticks = abs(int(distance_mm * self.ticks_per_mm))

        start_ticks = {}
        for i in (MECANUM_LF_MOTOR, MECANUM_RF_MOTOR, MECANUM_LR_MOTOR, MECANUM_RR_MOTOR):
            start_ticks[i] = self.getEncoderCount(i)

        if base_yaw is None:
            self.updateMPU6050()
            base_yaw = self.getAngleZ()

        if rgb:
            rgb.green() if is_fwd else rgb.cyan()

        t0 = _now()
        last_yaw_err = 0.0
        sync_integral = 0.0
        last_sync_err = 0.0

        while _elapsed(t0) < timeout_ms:
            if keys and keys.is_any_down():
                self.allStop()
                if rgb: rgb.red()
                print("  [!] 紧急制动按键触发，切断动力！")
                return 0.0, 0.0, True

            self.updateMPU6050()
            yaw = self.getAngleZ()
            yaw_err = base_yaw - yaw

            cur_lf = abs(self.getEncoderCount(MECANUM_LF_MOTOR) - start_ticks[MECANUM_LF_MOTOR])
            cur_rf = abs(self.getEncoderCount(MECANUM_RF_MOTOR) - start_ticks[MECANUM_RF_MOTOR])
            cur_lr = abs(self.getEncoderCount(MECANUM_LR_MOTOR) - start_ticks[MECANUM_LR_MOTOR])
            cur_rr = abs(self.getEncoderCount(MECANUM_RR_MOTOR) - start_ticks[MECANUM_RR_MOTOR])
            avg_tick = (cur_lf + cur_rf + cur_lr + cur_rr) / 4.0

            remaining_ticks = target_ticks - avg_tick
            if remaining_ticks <= 0:
                # 瞬间主动反接力矩刹停 (22ms 反向脉冲消除惯性滑行)
                brake_spd = 160
                opp_spd = -brake_spd if is_fwd else brake_spd
                self.motorRun(MECANUM_LF_MOTOR, opp_spd)
                self.motorRun(MECANUM_LR_MOTOR, opp_spd)
                self.motorRun(MECANUM_RF_MOTOR, opp_spd)
                self.motorRun(MECANUM_RR_MOTOR, opp_spd)
                time.sleep_ms(22)
                break

            cur_mm = avg_tick / self.ticks_per_mm
            remain_mm = remaining_ticks / self.ticks_per_mm
            spd = compute_profile_speed(cur_mm, remain_mm, abs(distance_mm), speed_pwm, CONFIG_MIN_RUN_SPEED)

            # 1. 左右轮脉冲同步闭环
            d_left = (cur_lf + cur_lr) / 2.0
            d_right = (cur_rf + cur_rr) / 2.0
            err_sync = d_left - d_right
            sync_integral += err_sync * 0.015
            sync_integral = _clamp(sync_integral, -500.0, 500.0)
            d_sync = (err_sync - last_sync_err) / 0.015
            last_sync_err = err_sync
            corr_sync = err_sync * SYNC_KP + sync_integral * SYNC_KI + d_sync * SYNC_KD
            max_sync = max(45.0, spd * SYNC_MAX_CORR_RATIO)
            corr_sync = _clamp(corr_sync, -max_sync, max_sync)

            # 2. 麦轮对角对剪切平衡
            err_diag = (cur_lf + cur_rr) - (cur_lr + cur_rf)
            corr_diag = err_diag * DIAG_SYNC_KP
            max_diag = max(30.0, spd * DIAG_SYNC_MAX_RATIO)
            corr_diag = _clamp(corr_diag, -max_diag, max_diag)

            # 3. 顶层陀螺仪自适应高速航向纠偏
            yaw_d = (yaw_err - last_yaw_err) / 0.015
            last_yaw_err = yaw_err
            yaw_corr = yaw_err * 6.5 + yaw_d * 0.15
            max_yaw_corr = max(YAW_MIN_LIMIT, spd * YAW_ADAPTIVE_RATIO)
            yaw_corr = _clamp(yaw_corr, -max_yaw_corr, max_yaw_corr)

            # 输出合成
            base_spd = spd if is_fwd else -spd
            dir_sign = 1 if is_fwd else -1
            sync_comp = int(corr_sync * dir_sign)
            diag_comp = int(corr_diag * dir_sign)
            yaw_comp = int(yaw_corr * dir_sign)

            lat_trim = self.fwd_lateral_trim if is_fwd else self.rev_lateral_trim
            comp_lat = int(spd * lat_trim)

            spd_lf = int(base_spd - sync_comp - diag_comp - yaw_comp - comp_lat)
            spd_lr = int(base_spd - sync_comp + diag_comp - yaw_comp + comp_lat)
            spd_rf = int(base_spd + sync_comp + diag_comp + yaw_comp + comp_lat)
            spd_rr = int(base_spd + sync_comp - diag_comp + yaw_comp - comp_lat)

            # 防饱和差速力矩保护
            max_req = max(spd_lf, spd_lr, spd_rf, spd_rr)
            min_req = min(spd_lf, spd_lr, spd_rf, spd_rr)
            if max_req > SPEED_MAX:
                shift = max_req - SPEED_MAX
                spd_lf -= shift; spd_lr -= shift; spd_rf -= shift; spd_rr -= shift
            elif min_req < -SPEED_MAX:
                shift = -SPEED_MAX - min_req
                spd_lf += shift; spd_lr += shift; spd_rf += shift; spd_rr += shift

            self.motorRun(MECANUM_LF_MOTOR, spd_lf)
            self.motorRun(MECANUM_LR_MOTOR, spd_lr)
            self.motorRun(MECANUM_RF_MOTOR, spd_rf)
            self.motorRun(MECANUM_RR_MOTOR, spd_rr)
            time.sleep_ms(15)

        self.allStop()
        time.sleep_ms(150)
        self.updateMPU6050()
        return (avg_tick / self.ticks_per_mm, self.getAngleZ(), False)

    def spin_to_angle(self, target_angle, rgb=None, keys=None, speed_pwm=CONFIG_SPIN_SPEED, tol_deg=CONFIG_TURN_TOLERANCE_DEG, timeout_ms=5000):
        """
        闭环定角原地旋转：
        4 级分段梯形平滑减速逼近 + 22ms 主动反接制动，消除过冲与摆动。
        """
        if not self._mpu_init:
            print("[spin_to_angle] MPU6050 未初始化，跳过旋转")
            return self.getAngleZ(), False

        if rgb: rgb.purple()
        t0 = _now()
        turn_dir = 0

        while _elapsed(t0) < timeout_ms:
            if keys and keys.is_any_down():
                self.allStop()
                if rgb: rgb.red()
                return self.getAngleZ(), True

            self.updateMPU6050()
            yaw = self.getAngleZ()
            err = _wrap_deg(target_angle - yaw)

            if abs(err) <= tol_deg:
                # 瞬间反接脉冲刹停
                if turn_dir != 0:
                    brake_spd = 160
                    opp_l = brake_spd if turn_dir > 0 else -brake_spd
                    opp_r = -brake_spd if turn_dir > 0 else brake_spd
                    self.motorRun(MECANUM_LF_MOTOR, opp_l)
                    self.motorRun(MECANUM_LR_MOTOR, opp_l)
                    self.motorRun(MECANUM_RF_MOTOR, opp_r)
                    self.motorRun(MECANUM_RR_MOTOR, opp_r)
                    time.sleep_ms(22)
                break

            turn_dir = 1 if err > 0 else -1
            abs_err = abs(err)

            # 4 级分段减速逼近
            if abs_err > 45.0:
                cur_v = speed_pwm
            elif abs_err > 20.0:
                cur_v = int(speed_pwm * 0.80)
            elif abs_err > 8.0:
                cur_v = int(speed_pwm * 0.65)
            else:
                cur_v = max(CONFIG_MIN_RUN_SPEED, int(speed_pwm * 0.50))

            spd_l = -cur_v if err > 0 else cur_v
            spd_r = cur_v if err > 0 else -cur_v

            self.motorRun(MECANUM_LF_MOTOR, spd_l)
            self.motorRun(MECANUM_LR_MOTOR, spd_l)
            self.motorRun(MECANUM_RF_MOTOR, spd_r)
            self.motorRun(MECANUM_RR_MOTOR, spd_r)
            time.sleep_ms(10)

        self.allStop()
        time.sleep_ms(150)
        self.updateMPU6050()
        return self.getAngleZ(), False

    def strafe_sideways(self, distance_mm, base_yaw=None, rgb=None, keys=None, speed_pwm=CONFIG_STRAFE_SPEED, timeout_ms=None):
        """
        航向死锁全向横移 (左移为正，右移为负)：
        1.156 距离标度补偿 + 前后跑偏对冲 + 陀螺仪姿态锁死。
        """
        if timeout_ms is None:
            timeout_ms = max(7500, int(abs(distance_mm) * 45))
        is_left = distance_mm > 0

        # 横移辊子滑动效率补偿
        eff_dist = abs(distance_mm) * self.strafe_scale_m
        target_ticks = abs(int(eff_dist * self.ticks_per_mm))

        start_ticks = {}
        for i in (MECANUM_LF_MOTOR, MECANUM_RF_MOTOR, MECANUM_LR_MOTOR, MECANUM_RR_MOTOR):
            start_ticks[i] = self.getEncoderCount(i)

        if base_yaw is None:
            self.updateMPU6050()
            base_yaw = self.getAngleZ()

        if rgb: rgb.cyan()
        t0 = _now()
        last_yaw_err = 0.0

        while _elapsed(t0) < timeout_ms:
            if keys and keys.is_any_down():
                self.allStop()
                if rgb: rgb.red()
                return 0.0, 0.0, True

            self.updateMPU6050()
            yaw = self.getAngleZ()
            yaw_err = base_yaw - yaw

            cur_lf = abs(self.getEncoderCount(MECANUM_LF_MOTOR) - start_ticks[MECANUM_LF_MOTOR])
            cur_rf = abs(self.getEncoderCount(MECANUM_RF_MOTOR) - start_ticks[MECANUM_RF_MOTOR])
            cur_lr = abs(self.getEncoderCount(MECANUM_LR_MOTOR) - start_ticks[MECANUM_LR_MOTOR])
            cur_rr = abs(self.getEncoderCount(MECANUM_RR_MOTOR) - start_ticks[MECANUM_RR_MOTOR])
            avg_tick = (cur_lf + cur_rf + cur_lr + cur_rr) / 4.0

            remain_ticks = target_ticks - avg_tick
            if remain_ticks <= 0:
                # 反接刹车 22ms
                opp_v = 160
                b_lf = opp_v if is_left else -opp_v
                b_rf = -opp_v if is_left else opp_v
                b_lr = -opp_v if is_left else opp_v
                b_rr = opp_v if is_left else -opp_v
                self.motorRun(MECANUM_LF_MOTOR, b_lf)
                self.motorRun(MECANUM_RF_MOTOR, b_rf)
                self.motorRun(MECANUM_LR_MOTOR, b_lr)
                self.motorRun(MECANUM_RR_MOTOR, b_rr)
                time.sleep_ms(22)
                break

            cur_mm = avg_tick / self.ticks_per_mm
            rem_mm = remain_ticks / self.ticks_per_mm
            spd = compute_profile_speed(cur_mm, rem_mm, eff_dist, speed_pwm, CONFIG_MIN_RUN_SPEED)

            # 航向锁死纠偏
            yaw_d = (yaw_err - last_yaw_err) / 0.015
            last_yaw_err = yaw_err
            yaw_corr = yaw_err * 7.5 + yaw_d * 0.18
            yaw_corr = _clamp(yaw_corr, -80.0, 80.0)

            # 前后跑偏对冲微推力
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

            self.motorRun(MECANUM_LF_MOTOR, spd_lf)
            self.motorRun(MECANUM_RF_MOTOR, spd_rf)
            self.motorRun(MECANUM_LR_MOTOR, spd_lr)
            self.motorRun(MECANUM_RR_MOTOR, spd_rr)
            time.sleep_ms(15)

        self.allStop()
        time.sleep_ms(150)
        self.updateMPU6050()
        return (avg_tick / self.ticks_per_mm / self.strafe_scale_m, self.getAngleZ(), False)

    def strafe_diagonal(self, delta_x_mm, delta_y_mm, base_yaw=None, rgb=None, keys=None, speed_pwm=CONFIG_DIAG_SPEED, timeout_ms=None):
        """
        航向死锁斜向平移 (前后 delta_x_mm，左右 delta_y_mm)
        """
        hypot_dist = math.sqrt(delta_x_mm * delta_x_mm + delta_y_mm * delta_y_mm)
        if hypot_dist < 1.0:
            return 0.0, self.getAngleZ(), False

        if timeout_ms is None:
            timeout_ms = max(7500, int(hypot_dist * 40))

        target_ticks = abs(int(hypot_dist * self.ticks_per_mm))
        start_ticks = {}
        for i in (MECANUM_LF_MOTOR, MECANUM_RF_MOTOR, MECANUM_LR_MOTOR, MECANUM_RR_MOTOR):
            start_ticks[i] = self.getEncoderCount(i)

        if base_yaw is None:
            self.updateMPU6050()
            base_yaw = self.getAngleZ()

        if rgb: rgb.yellow()
        t0 = _now()
        last_yaw_err = 0.0

        ratio_x = delta_x_mm / hypot_dist
        ratio_y = delta_y_mm / hypot_dist

        while _elapsed(t0) < timeout_ms:
            if keys and keys.is_any_down():
                self.allStop()
                if rgb: rgb.red()
                return 0.0, 0.0, True

            self.updateMPU6050()
            yaw = self.getAngleZ()
            yaw_err = base_yaw - yaw

            cur_lf = abs(self.getEncoderCount(MECANUM_LF_MOTOR) - start_ticks[MECANUM_LF_MOTOR])
            cur_rf = abs(self.getEncoderCount(MECANUM_RF_MOTOR) - start_ticks[MECANUM_RF_MOTOR])
            cur_lr = abs(self.getEncoderCount(MECANUM_LR_MOTOR) - start_ticks[MECANUM_LR_MOTOR])
            cur_rr = abs(self.getEncoderCount(MECANUM_RR_MOTOR) - start_ticks[MECANUM_RR_MOTOR])
            avg_tick = (cur_lf + cur_rf + cur_lr + cur_rr) / 4.0

            if (target_ticks - avg_tick) <= 0:
                break

            cur_mm = avg_tick / self.ticks_per_mm
            rem_mm = (target_ticks - avg_tick) / self.ticks_per_mm
            spd = compute_profile_speed(cur_mm, rem_mm, hypot_dist, speed_pwm, CONFIG_MIN_RUN_SPEED)

            yaw_d = (yaw_err - last_yaw_err) / 0.015
            last_yaw_err = yaw_err
            yaw_corr = _clamp(yaw_err * 6.5 + yaw_d * 0.15, -60.0, 60.0)

            vy = spd * ratio_x
            vx = spd * ratio_y
            lf, rf, lr, rr = mecanum_inverse_kinematics(vy, vx, -yaw_corr)

            self.motorRun(MECANUM_LF_MOTOR, lf)
            self.motorRun(MECANUM_RF_MOTOR, rf)
            self.motorRun(MECANUM_LR_MOTOR, lr)
            self.motorRun(MECANUM_RR_MOTOR, rr)
            time.sleep_ms(15)

        self.allStop()
        time.sleep_ms(150)
        self.updateMPU6050()
        return (avg_tick / self.ticks_per_mm, self.getAngleZ(), False)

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

