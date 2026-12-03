# -*- coding: utf-8 -*-
"""
maze_car.py —— 迷宫双轮小车专属驱动 (DRV8837 双电机 + 原生 MPU6050 绝对航向闭环)
================================================================================
保留原迷宫项目的转向控制算法与角度约定，既可作为 Robot 的迷宫双轮专属后端，
也完全兼容独立 `from maze_car import MazeCar, DRV8837Motor, wrap_deg` 调用。

【迷宫扩展板引脚与 I2C 端口标定】：
  - 左电机 (DRV8837) : IN1 = GPIO 5,  IN2 = GPIO 6   (dir = -1)
  - 右电机 (DRV8837) : IN1 = GPIO 16, IN2 = GPIO 17  (dir = +1)
  - I2C0 (MPU6050)   : SCL = GPIO 1,  SDA = GPIO 2,  地址 0x68 (400kHz)
  - I2C1 (TOF050C)   : SCL = GPIO 8,  SDA = GPIO 9,  默认地址 0x29 (本类不占 IO8/9)
  - WS2812B 圆形灯环 : GPIO 21 (默认 16 颗，本类不占 IO21)
  - 板载交互按键     : KEY1=IO35, KEY2=IO36, KEY3=IO37, KEY4=IO38, KEY5=IO39 (低电平有效)

【转向与真值表约定】：
  - 角度约定：逆时针左转为 `+` (如 +90°)，顺时针右转为 `-` (如 -90°)
  - DRV8837：01(IN1=0,IN2=PWM) / 10(IN1=PWM,IN2=0) / 11 刹车 brake / 00 滑行 coast
"""

import time

try:
    from _utils import resolve_i2c_bus, scan_i2c_addr
except ImportError:
    resolve_i2c_bus = None
    scan_i2c_addr = None

try:
    from machine import Pin, PWM, I2C
    _HAS_MACHINE = True
except ImportError:
    Pin = None
    PWM = None
    I2C = None
    _HAS_MACHINE = False

try:
    from config import (
        DRV8837_LEFT_IN1 as LEFT_IN1_PIN,
        DRV8837_LEFT_IN2 as LEFT_IN2_PIN,
        DRV8837_LEFT_DIR as LEFT_MOTOR_DIR,
        DRV8837_RIGHT_IN1 as RIGHT_IN1_PIN,
        DRV8837_RIGHT_IN2 as RIGHT_IN2_PIN,
        DRV8837_RIGHT_DIR as RIGHT_MOTOR_DIR,
        DRV8837_MPU_SCL as MPU_SCL_PIN,
        DRV8837_MPU_SDA as MPU_SDA_PIN,
        DRV8837_MPU_I2C_ID as MPU_I2C_ID,
        PWM_FREQ as DEFAULT_PWM_FREQ,
        MAZE_KEY_PINS,
        GYRO_SCALE_MAZE_DRV8837,
        MAZE_CALIB_FILE,
    )
except ImportError:
    LEFT_IN1_PIN, LEFT_IN2_PIN, LEFT_MOTOR_DIR = 5, 6, -1
    RIGHT_IN1_PIN, RIGHT_IN2_PIN, RIGHT_MOTOR_DIR = 16, 17, 1
    MPU_SCL_PIN, MPU_SDA_PIN, MPU_I2C_ID = 1, 2, 0
    DEFAULT_PWM_FREQ = 25000
    MAZE_KEY_PINS = (35, 36, 37, 38, 39)
    GYRO_SCALE_MAZE_DRV8837 = 1.0
    MAZE_CALIB_FILE = "maze_calib.json"

MPU_I2C_FREQ = 400000

try:
    from motor_mixin import DRV8837Motor
except ImportError:
    DRV8837Motor = None

try:
    from mpu6050 import _MPU6050 as _ExternalMPU6050
except ImportError:
    _ExternalMPU6050 = None

if not hasattr(time, 'ticks_ms'):
    time.ticks_ms = lambda: int(time.time() * 1000)
if not hasattr(time, 'ticks_diff'):
    time.ticks_diff = lambda a, b: a - b
if not hasattr(time, 'sleep_ms'):
    time.sleep_ms = lambda ms: time.sleep(ms / 1000.0)


def _clamp(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


def wrap_deg(deg):
    """将角度误差归一化到 (-180.0, +180.0] 度，用于最短路径转向。"""
    while deg > 180.0:
        deg -= 360.0
    while deg <= -180.0:
        deg += 360.0
    return deg


def snap_cardinal(deg):
    """将任意航向角就近吸附对齐到最接近的主方向 (0° / 90° / 180° / -90°)。"""
    best = 0.0
    best_err = 999.0
    d = float(deg)
    for c in (0.0, 90.0, 180.0, -90.0):
        e = abs(wrap_deg(c - d))
        if e < best_err:
            best_err = e
            best = c
    return best


class _InlineMPU6050(object):
    """轻量内联 MPU6050 Z 轴航向驱动（独立部署兜底）。"""

    def __init__(self, i2c, addr=0x68):
        self.i2c = i2c
        self.addr = addr
        self.gyro_lsb = 65.5
        self.gyro_off = [0.0, 0.0, 0.0]
        self.gyro = [0.0, 0.0, 0.0]
        self.angle_z = 0.0
        self.upside_down = False
        self._prev_ms = 0
        self.ok = False

    def _w(self, reg, val):
        self.i2c.writeto_mem(self.addr, reg, bytes([val]))

    def begin(self, gyro_cfg=1):
        try:
            if self.addr not in self.i2c.scan():
                self.ok = False
                return 1
            self._w(0x6B, 0x01)
            self._w(0x19, 0x09)
            self._w(0x1A, 0x03)
            lsb_map = {0: (131.0, 0x00), 1: (65.5, 0x08), 2: (32.8, 0x10), 3: (16.4, 0x18)}
            self.gyro_lsb, reg_val = lsb_map.get(gyro_cfg, (65.5, 0x08))
            self._w(0x1B, reg_val)
            time.sleep_ms(100)
            self._prev_ms = time.ticks_ms()
            self.ok = True
            return 0
        except Exception as e:
            print("[MPU6050] begin failed:", e)
            self.ok = False
            return 1

    def _read_gz_raw(self):
        raw = self.i2c.readfrom_mem(self.addr, 0x47, 2)
        v = (raw[0] << 8) | raw[1]
        return v - 65536 if v >= 32768 else v

    def calc_offsets(self, calib_gyro=True, calib_acc=False):
        if not calib_gyro:
            return
        total = 0.0
        n = 500
        for _ in range(n):
            total += self._read_gz_raw() / self.gyro_lsb
            time.sleep_ms(1)
        self.gyro_off[2] = total / n
        self._prev_ms = time.ticks_ms()

    def update(self):
        if not self.ok:
            return
        now = time.ticks_ms()
        dt = time.ticks_diff(now, self._prev_ms) / 1000.0
        self._prev_ms = now
        if dt <= 0 or dt > 0.2:
            return
        gz = self._read_gz_raw() / self.gyro_lsb - self.gyro_off[2]
        sign = -1 if self.upside_down else 1
        gz_eff = sign * gz
        self.gyro[2] = gz_eff
        if abs(gz_eff) < 0.12:
            gz_eff = 0.0
        self.angle_z += gz_eff * dt


class MazeCar(object):
    """
    迷宫小车双轮底盘专属控制类（完整保留原项目转向算法）：
      - DRV8837 左右两路电机 (默认 IO5/6, IO16/17)，支持复用外部电机与 MPU 对象；
      - MPU6050 (I2C0: SCL=1, SDA=2)，逆时针 `+` / 顺时针 `-` 最短路径 PD + 11 刹车闭环转向；
      - 适配迷宫 5 键 KEY1~KEY5 (IO35/36/37/38/39)。
    """

    def __init__(
        self,
        left_pins=(LEFT_IN1_PIN, LEFT_IN2_PIN),
        right_pins=(RIGHT_IN1_PIN, RIGHT_IN2_PIN),
        left_dir=LEFT_MOTOR_DIR,
        right_dir=RIGHT_MOTOR_DIR,
        mpu_scl=MPU_SCL_PIN,
        mpu_sda=MPU_SDA_PIN,
        mpu_i2c_id=MPU_I2C_ID,
        gyro_scale=GYRO_SCALE_MAZE_DRV8837,
        gyro_sign=1,
        slow_decay=True,
        pwm_freq=DEFAULT_PWM_FREQ,
        pwm_factory=None,
        mpu=None,
        left_motor=None,
        right_motor=None,
        load_calib=True,
    ):
        if left_motor is not None:
            self.left_motor = left_motor
        else:
            if DRV8837Motor is None:
                raise RuntimeError("DRV8837Motor driver unavailable")
            self.left_motor = DRV8837Motor(
                left_pins[0], left_pins[1], direction=left_dir, freq=pwm_freq,
                slow_decay=slow_decay, pwm_factory=pwm_factory
            )

        if right_motor is not None:
            self.right_motor = right_motor
        else:
            if DRV8837Motor is None:
                raise RuntimeError("DRV8837Motor driver unavailable")
            self.right_motor = DRV8837Motor(
                right_pins[0], right_pins[1], direction=right_dir, freq=pwm_freq,
                slow_decay=slow_decay, pwm_factory=pwm_factory
            )

        self.mpu_i2c_id = int(mpu_i2c_id)
        self.mpu_scl = int(mpu_scl)
        self.mpu_sda = int(mpu_sda)
        self.i2c = None
        self.mpu = mpu
        self._mpu_init = mpu is not None

        self.gyro_scale = float(gyro_scale)
        self.gyro_sign = 1 if int(gyro_sign) >= 0 else -1
        self._yaw_offset = 0.0
        self._target_yaw = 0.0
        if load_calib and abs(float(gyro_scale) - float(GYRO_SCALE_MAZE_DRV8837)) < 1e-6:
            self.load_calibration(MAZE_CALIB_FILE)

    def bind_hardware(self, left_motor=None, right_motor=None, mpu=None, i2c=None, mpu_init=None):
        """绑定外部已初始化的 DRV8837Motor 与 MPU6050 句柄，避免重复占用硬件资源。"""
        if left_motor is not None:
            self.left_motor = left_motor
        if right_motor is not None:
            self.right_motor = right_motor
        if i2c is not None:
            self.i2c = i2c
        if mpu is not None:
            self.mpu = mpu
            self._mpu_init = bool(mpu_init) if mpu_init is not None else True

    def load_calibration(self, filename=MAZE_CALIB_FILE):
        """从 maze_calib.json 加载 gyro_scale_factor 与可选倒置配置。"""
        try:
            import json
            with open(filename, "r") as f:
                data = json.load(f)
            if isinstance(data, dict):
                if "gyro_scale_factor" in data:
                    self.gyro_scale = float(data["gyro_scale_factor"])
                if self.mpu is not None and "mpu_upside_down" in data:
                    self.mpu.upside_down = bool(data["mpu_upside_down"])
                return True
        except Exception:
            pass
        return False

    def init_mpu(self, sda=None, scl=None, i2c_id=None, upside_down=False, i2c=None):
        """初始化迷宫专用 MPU6050（默认 I2C0: SCL=1, SDA=2；先单次 scan() 确认 0x68）。"""
        if self.mpu is not None and self._mpu_init:
            return True
        if not _HAS_MACHINE and i2c is None:
            self.mpu = None
            self._mpu_init = False
            return False

        bus_id = self.mpu_i2c_id if i2c_id is None else int(i2c_id)
        p_sda = self.mpu_sda if sda is None else int(sda)
        p_scl = self.mpu_scl if scl is None else int(scl)
        try:
            if resolve_i2c_bus is not None:
                i2c_obj = resolve_i2c_bus(
                    self, bus_id, p_sda, p_scl,
                    i2c_cls=I2C, pin_cls=Pin, i2c_obj=i2c, freq=MPU_I2C_FREQ,
                )
            else:
                i2c_obj = i2c if i2c is not None else I2C(bus_id, scl=Pin(p_scl), sda=Pin(p_sda), freq=MPU_I2C_FREQ)
            if i2c_obj is None:
                self.mpu = None
                self._mpu_init = False
                return False
            self.i2c = i2c_obj
            if scan_i2c_addr is not None:
                devs, found = scan_i2c_addr(self.i2c, 0x68)
            else:
                devs = list(self.i2c.scan() or ())
                found = 0x68 in devs
            if not found:
                print("[MazeCar] I2C%d (SDA=%d, SCL=%d) scan=%s 未检测到 MPU6050(0x68)，跳过初始化" % (
                    bus_id, p_sda, p_scl, [hex(d) for d in devs]
                ))
                self.mpu = None
                self._mpu_init = False
                return False

            mpu_cls = _ExternalMPU6050 if _ExternalMPU6050 is not None else _InlineMPU6050
            self.mpu = mpu_cls(self.i2c)
            self.mpu.upside_down = bool(upside_down)
            status = self.mpu.begin()
            self._mpu_init = (status == 0)
            if not self._mpu_init:
                self.mpu = None
            else:
                self._yaw_offset = 0.0
                self._target_yaw = 0.0
            return self._mpu_init
        except Exception as e:
            print("[MazeCar] MPU6050 初始化跳过:", e)
            self.mpu = None
            self._mpu_init = False
            return False

    def calibrate_gyro(self, settle_ms=500):
        """静止状态下校准陀螺仪零偏并将当前航向归零。"""
        if not self._mpu_init or self.mpu is None:
            return False
        if settle_ms > 0:
            time.sleep_ms(settle_ms)
        self.mpu.calc_offsets(calib_gyro=True, calib_acc=False)
        self.reset_yaw(0.0)
        return True

    def set_gyro_scale(self, scale):
        self.gyro_scale = float(scale)

    def reset_yaw(self, angle=0.0):
        """将当前航向重置为指定角度（默认 0.0°）。"""
        if self._mpu_init and self.mpu is not None:
            raw = self.mpu.angle_z * self.gyro_sign * self.gyro_scale
            self._yaw_offset = float(angle) - raw
        else:
            self._yaw_offset = float(angle)
        self._target_yaw = float(angle)

    def update_mpu(self):
        if self._mpu_init and self.mpu is not None:
            self.mpu.update()

    def get_yaw(self, update=True):
        """获取当前绝对航向角（度，逆时针为 +，顺时针为 -）。"""
        if not self._mpu_init or self.mpu is None:
            return 0.0
        if update:
            self.mpu.update()
        return self.mpu.angle_z * self.gyro_sign * self.gyro_scale + self._yaw_offset

    def get_gyro_z(self):
        """获取当前 Z 轴角速度（度/秒，兼容内联与外部 _MPU6050 避免双重倒置符号）。"""
        if not self._mpu_init or self.mpu is None:
            return 0.0
        gz = self.mpu.gyro[2]
        return gz * self.gyro_sign * self.gyro_scale

    # -------------------- 基础开环运动控制（百分比） --------------------
    def drive(self, left_pct, right_pct):
        """直接设置左右轮百分比速度 (-100 ~ +100)。"""
        self.left_motor.set_speed(left_pct)
        self.right_motor.set_speed(right_pct)

    def forward(self, speed_pct=40.0):
        spd = abs(float(speed_pct))
        self.drive(spd, spd)

    def backward(self, speed_pct=40.0):
        spd = abs(float(speed_pct))
        self.drive(-spd, -spd)

    def turn_left(self, speed_pct=35.0):
        """原地逆时针左转：左轮后退，右轮前进。"""
        spd = abs(float(speed_pct))
        self.drive(-spd, spd)

    def turn_right(self, speed_pct=35.0):
        """原地顺时针右转：左轮前进，右轮后退。"""
        spd = abs(float(speed_pct))
        self.drive(spd, -spd)

    def stop(self, brake=True):
        """停止双电机：brake=True 执行 11 刹车，False 执行 00 滑行。"""
        if brake:
            self.left_motor.brake()
            self.right_motor.brake()
        else:
            self.left_motor.coast()
            self.right_motor.coast()

    # -------------------- 原项目陀螺仪闭环控制 --------------------
    def turn_to(
        self,
        target_deg,
        max_pct=100.0,
        min_pct=62.0,
        decel_pct=15.0,
        kp=5.0,
        kd=0.08,
        tol_deg=0.5,
        settle_count=4,
        loop_ms=10,
        timeout_ms=None,
    ):
        """
        闭环旋转到绝对目标角度 target_deg（逆时针为 +，顺时针为 -）：
          - (-180, 180] 最短路径
          - 按总旋转角百分比 (默认最后 15%，保底 8°) 开始平滑减速 + PD 角速度阻尼 + [min_pct, max_pct] 钳位
          - 静摩擦卡死踢出保护 (stall_ticks >= 5 时短促脉冲提速打破静摩擦)
          - 角速度前瞻预制动 + 11 H桥短路刹车 + 连续 settle_count 次稳态确认
          - timeout_ms=None 时按起始角度自动估算超时 (90°约13.5s, 180°约27s)
        返回: (final_yaw, reached)
        """
        if not self._mpu_init or self.mpu is None:
            self.stop(brake=True)
            return 0.0, False

        target_deg = float(target_deg)
        self._target_yaw = target_deg
        max_pct = _clamp(abs(float(max_pct)), 1.0, 100.0)
        min_pct = _clamp(abs(float(min_pct)), 1.0, max_pct)
        decel_pct = _clamp(float(decel_pct), 0.0, 90.0)

        t0 = time.ticks_ms()
        settled = 0
        stall_ticks = 0
        start_err = abs(wrap_deg(target_deg - self.get_yaw(update=True)))
        decel_deg = max(min(start_err * 0.5, 8.0), start_err * (decel_pct / 100.0)) if decel_pct > 0.0 else 0.0
        if timeout_ms is None:
            timeout_ms = max(12000, int(start_err * 150))

        while time.ticks_diff(time.ticks_ms(), t0) < timeout_ms:
            yaw = self.get_yaw(update=True)
            gz = self.get_gyro_z()
            err = wrap_deg(target_deg - yaw)

            if abs(err) <= tol_deg:
                self.stop(brake=True)
                settled += 1
                if settled >= settle_count and abs(gz) < 8.0:
                    return yaw, True
                if loop_ms > 0:
                    time.sleep_ms(loop_ms)
                continue

            settled = 0

            abs_err = abs(err)
            if abs_err < 6.0 and abs(gz) > 25.0 and (err * gz > 0):
                self.stop(brake=True)
                if loop_ms > 0:
                    time.sleep_ms(loop_ms)
                continue

            if abs_err > decel_deg:
                mag = max_pct
                turn_sign = 1 if err >= 0 else -1
                stall_ticks = 0
            else:
                ratio = _clamp((abs_err - tol_deg) / max(0.5, decel_deg - tol_deg), 0.0, 1.0)
                env_mag = min_pct + (max_pct - min_pct) * ratio
                turn_cmd = kp * err - kd * gz
                turn_sign = 1 if turn_cmd >= 0 else -1
                mag = min(abs(turn_cmd), env_mag)
                eff_min = min_pct if abs_err > tol_deg * 2.0 else min_pct * 0.65
                if mag < eff_min:
                    mag = eff_min
                elif mag > max_pct:
                    mag = max_pct

                # 防静摩擦卡死：微调区连续 5 帧几乎无角速度时短促脉冲提速打破静摩擦
                if abs(gz) < 2.0:
                    stall_ticks += 1
                    if stall_ticks >= 5:
                        mag = min(max_pct, max(mag, 78.0))
                else:
                    stall_ticks = 0

            if turn_sign >= 0:
                self.drive(-mag, mag)
            else:
                self.drive(mag, -mag)

            if loop_ms > 0:
                time.sleep_ms(loop_ms)

        self.stop(brake=True)
        return self.get_yaw(update=True), False

    def turn_by(self, delta_deg, **kwargs):
        """在当前航向基础上相对旋转 delta_deg（正=逆时针左转，负=顺时针右转）。"""
        cur = self.get_yaw(update=True)
        target = cur + float(delta_deg)
        return self.turn_to(target, **kwargs)

    def turn_strict(self, target_deg, tol_deg=0.5, **kwargs):
        """执行严格绝对角度转向，若首次未完全收敛则以宽松容差补调一次。"""
        tol = float(tol_deg)
        yaw, ok = self.turn_to(target_deg, tol_deg=tol, **kwargs)
        if not ok:
            yaw, ok = self.turn_to(target_deg, tol_deg=max(tol, 1.0), **kwargs)
        return yaw, ok

    def snap_cardinal(self, deg=None):
        """将给定角度或当前偏航角对齐到最近正交主方向 (0° / 90° / 180° / -90°)。"""
        if deg is None:
            deg = self.get_yaw(update=True)
        return snap_cardinal(deg)

    def _sample_tof(self, tof, continuous=True):
        """读取一帧 TOF 距离与状态：(dist_mm, status)；兼容连续与单次模式。"""
        if continuous:
            if not tof.is_continuous_ready():
                return None, None
            return tof.read_continuous(), tof.read_range_status()
        d = tof.read_range(timeout_ms=120)
        return d, tof.read_range_status()

    def read_tof_stable(self, tof, samples=3, timeout_ms=250, clear_val=999, continuous=None):
        """静止多帧 TOF 测距取中值，超出量程或无反射视为空旷 clear_val (默认 999mm)。"""
        if tof is None:
            return int(clear_val)
        _OUT_OF_RANGE = (12, 13, 14, 15, 7, 8)
        use_cont = True if continuous is None else bool(continuous)
        vals = []
        t0 = time.ticks_ms()
        while len(vals) < int(samples) and time.ticks_diff(time.ticks_ms(), t0) < int(timeout_ms):
            try:
                dist, status = self._sample_tof(tof, continuous=use_cont)
            except Exception:
                break
            if status is not None:
                if status == 0:
                    vals.append(int(dist))
                elif status in _OUT_OF_RANGE:
                    vals.append(int(clear_val))
            elif len(vals) < int(samples):
                time.sleep_ms(10)

        if not vals:
            try:
                d = tof.read_range(timeout_ms=120)
                s = tof.read_range_status()
                return int(d) if s == 0 else int(clear_val)
            except Exception:
                return int(clear_val)

        vals.sort()
        return vals[len(vals) // 2]

    def approach_wall_center(
        self,
        tof,
        heading=None,
        target_mm=55.0,
        approach_pct=58.0,
        tol_mm=4.0,
        timeout_ms=2500,
        abort_fn=None,
        continuous=None,
        loop_ms=10,
    ):
        """
        两段式 TOF 闭环对中停靠：
        以 approach_pct 慢速逼近或微退，使车体中心稳定停在距前墙 target_mm (默认 55mm ± 4mm)。
        """
        if tof is None:
            self.stop(brake=True)
            return False

        tgt_heading = self._target_yaw if heading is None else float(heading)
        target_mm = float(target_mm)
        tol_mm = abs(float(tol_mm))
        approach_pct = abs(float(approach_pct))
        use_cont = True if continuous is None else bool(continuous)

        t0 = time.ticks_ms()
        in_zone = 0
        while time.ticks_diff(time.ticks_ms(), t0) < int(timeout_ms):
            if abort_fn is not None and abort_fn():
                self.stop(brake=True)
                return False

            self.update_mpu()
            try:
                d, s = self._sample_tof(tof, continuous=use_cont)
            except Exception:
                d, s = None, None

            if s is not None:
                if s == 0:
                    err = float(d) - target_mm
                    if abs(err) <= tol_mm:
                        self.stop(brake=True)
                        in_zone += 1
                        if in_zone >= 2:
                            return True
                    else:
                        in_zone = 0
                        spd = approach_pct if err > 0 else -approach_pct
                        self.drive_heading(spd, target_deg=tgt_heading, kp=1.5, max_corr=15.0)
                else:
                    in_zone = 0
                    self.drive_heading(approach_pct, target_deg=tgt_heading, kp=1.5, max_corr=15.0)

            if loop_ms > 0:
                time.sleep_ms(loop_ms)

        self.stop(brake=True)
        return True

    def drive_heading(self, speed_pct, target_deg=None, kp=1.5, max_corr=25.0):
        """单步直行航向闭环纠偏（迷宫直行循环按周期调用）。"""
        if target_deg is None:
            target_deg = self._target_yaw
        else:
            self._target_yaw = float(target_deg)

        if not self._mpu_init or self.mpu is None:
            self.drive(speed_pct, speed_pct)
            return 0.0

        yaw = self.get_yaw(update=True)
        err = wrap_deg(target_deg - yaw)
        corr = _clamp(kp * err, -abs(max_corr), abs(max_corr))
        left_pct = _clamp(speed_pct - corr, -100.0, 100.0)
        right_pct = _clamp(speed_pct + corr, -100.0, 100.0)
        self.drive(left_pct, right_pct)
        return err
