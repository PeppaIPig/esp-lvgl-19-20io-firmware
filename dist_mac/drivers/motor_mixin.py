"""
MotorMixin —— 电机开环(PWM+DIR) + 闭环 PID + 后台 100Hz PID 线程
====================================================
来源：整体文件/esp32s3robot.py（C++ 完整 MicroPython 镜像，唯一蓝本）
拆分日期：2026-10-27（拆分对比移植 项目）
本文件为 Mixin 拆分产物：方法名/逻辑与 整体文件/esp32s3robot.py 逐字一致（无损拆分，仅
补 imports / 工具函数 / 状态初始化），尚未与其它模块整合（整合入口 esp32s3robot.py 留待
后续阶段）。跨模块方法调用（self.xxx）在最终组合成 ESP32S3Robot 大类后可用。
独立验证方法：先调用本模块的 _init_xxx_state() 初始化本域状态，再调用公共方法。
"""
from _utils import _clamp, _now, _elapsed


import time
import math
try:
    import machine
    from machine import Pin, PWM
    _HAS_MACHINE = True
except ImportError:
    machine = None
    Pin = None
    PWM = None
    _HAS_MACHINE = False
try:
    from machine import Encoder as _MachineEncoder
except ImportError:
    _MachineEncoder = None
Encoder = _MachineEncoder
from config import (MODE_SINGLE, MODE_ENCODER_BALANCE, MODE_IMU_BALANCE, MODE_ROTATE, MODE_ORBIT, MODE_S_PATH, MODE_SINE_WAVE, MODE_V_OMEGA, MODE_GOTO, MODE_MEC_RUN, MODE_MEC_DRIVE, MODE_MEC_NAV, MODE_MEC_LINE, MODE_MEC_CONT, MODE_MEC_ORBIT, MODE_MEC_SPIRAL, MODE_MEC_INFINITY, MODE_MEC_FIELD,
                    M1_ENC_A, M1_ENC_B, M2_ENC_A, M2_ENC_B, M3_ENC_A, M3_ENC_B,
                    M4_ENC_A, M4_ENC_B, DM1_IN1, DM1_IN2, DM2_IN1, DM2_IN2,
                    ENCODER_MOTOR_PWM, PWM_FREQ, PWM_RES, MIN_START_SPEED)
# 四倍频状态转换表: index = (prev << 2) | cur
_QDEC = (0, 1, -1, 0, -1, 0, 0, 1, 1, 0, 0, -1, 0, -1, 1, 0)

# =============================================================
# 速度刻度（2026-10-28）= 0~SPEED_MAX（config.PWM_RES，当前 1000）
# -------------------------------------------------------------
# 原来是 0~255。刻度变了，但"手感"不变：所有 255 时代的常量都用 _s() 包一层，
# 运行时自动×SPEED_MAX/255。改 SPEED_MAX 不需要再动下面任何一行。
# 注意：_s() 只能用在**输出侧**的量（PWM/速度、以及“度/tick → PWM”的增益）；
#      编码器 tick、角度、百分比、时间这类**输入侧**的量绝对不要套 _s()。
# =============================================================
SPEED_MAX = PWM_RES
_S = SPEED_MAX / 255.0


# 功能：把 0~255 刻度下的常量换算到当前刻度（只用于输出侧的量）
def _s(v):
    return v * _S

# ESP32-S3 电机编码器引脚与硬件 PCNT 单元绑定关系 (Unit 0~3)
_PIN_TO_PCNT_UNIT = {
    (12, 13): 0, (13, 12): 0,  # M1 (右后) -> Unit 0
    (46, 9):  1, (9, 46):  1,  # M2 (左后) -> Unit 1 (GPIO 46 硬件直通)
    (17, 18): 2, (18, 17): 2,  # M3 (左前) -> Unit 2
    (6, 7):   3, (7, 6):   3,  # M4 (右前) -> Unit 3
}

# 模块级活跃 PCNT Unit 注册表: unit(int) -> _Encoder，防止同会话重入报 PCNT unit already used
_ACTIVE_PCNT_ENCODERS = {}


def _resolve_hw_encoder_cls():
    """获取硬件 PCNT Encoder 类，兼容运行期注入与 Mock。"""
    if Encoder is not None:
        return Encoder
    if machine is not None and hasattr(machine, 'Encoder'):
        return machine.Encoder
    try:
        from machine import Encoder as _Enc
        return _Enc
    except Exception:
        return None


# 说明：编码器计数驱动：ESP32-S3 硬件 PCNT 正交编码器 (向下兼容软件四倍频)
class _Encoder(object):
    """ESP32-S3 硬件 PCNT 正交编码器 (4倍频硬件计数，0% CPU，0 丢步)"""

    def __init__(self, pin_a, pin_b, unit=None):
        self._hw_enc = None
        self._unit = None
        self._soft_count = 0
        self.prev = 0
        self._a = None
        self._b = None
        if not _HAS_MACHINE:
            return

        if unit is None:
            unit = _PIN_TO_PCNT_UNIT.get((pin_a, pin_b))

        # 优先使用定制固件的 ESP32-S3 硬件 PCNT 编码器 (machine.Encoder)
        if unit is not None:
            unit = int(unit)
            prev_enc = _ACTIVE_PCNT_ENCODERS.get(unit)
            if prev_enc is not None and prev_enc is not self:
                try:
                    prev_enc.deinit()
                except Exception:
                    pass
            try:
                enc_cls = _resolve_hw_encoder_cls()
                if enc_cls is None:
                    raise ImportError("machine.Encoder unavailable")
                # Unit 0~3, phases=4 (4倍频正交), filter_ns=1000ns 硬件去抖
                self._hw_enc = enc_cls(unit, pin_a, pin_b, phases=4, filter_ns=1000)
                self._hw_enc.value(0)
                self._unit = unit
                _ACTIVE_PCNT_ENCODERS[unit] = self
                return
            except Exception as e:
                print("[_Encoder] 硬件 PCNT Unit %s 初始化回退软中断:" % unit, e)
                self._hw_enc = None
                self._unit = None

        # 软件四倍频降级备用逻辑 (新固件已具备 49 根全量引脚安全保护)
        try:
            mode_a = Pin.IN if pin_a >= 46 else Pin.PULL_UP
            mode_b = Pin.IN if pin_b >= 46 else Pin.PULL_UP
            self._a = Pin(pin_a, Pin.IN, mode_a)
            self._b = Pin(pin_b, Pin.IN, mode_b)
            self.prev = (self._a.value() << 1) | self._b.value()
            self._a.irq(handler=self._irq, trigger=Pin.IRQ_RISING | Pin.IRQ_FALLING)
            self._b.irq(handler=self._irq, trigger=Pin.IRQ_RISING | Pin.IRQ_FALLING)
        except Exception:
            self._a = None
            self._b = None

    def __del__(self):
        try:
            self.deinit()
        except Exception:
            pass

    # 功能：编码器中断服务：状态机四倍频累加计数
    def _irq(self, pin):
        try:
            cur = (self._a.value() << 1) | self._b.value()
            self._soft_count += _QDEC[(self.prev << 2) | cur]
            self.prev = cur
        except Exception:
            pass

    @property
    def count(self):
        if self._hw_enc is not None:
            return self._hw_enc.value()
        return self._soft_count

    @count.setter
    def count(self, val):
        if self._hw_enc is not None:
            self._hw_enc.value(val)
        else:
            self._soft_count = val

    def value(self, val=None):
        """兼容 machine.Encoder.value() 接口"""
        if val is not None:
            self.count = val
            return val
        return self.count

    # 功能：编码器计数清零
    def clear(self):
        if self._hw_enc is not None:
            self._hw_enc.value(0)
        else:
            self._soft_count = 0

    # 功能：释放编码器资源（用于热重配引脚与同会话 PCNT 回收）
    def deinit(self):
        if getattr(self, '_hw_enc', None) is not None:
            try:
                self._hw_enc.deinit()
            except Exception:
                pass
            self._hw_enc = None
        unit = getattr(self, '_unit', None)
        if unit is not None:
            try:
                if _ACTIVE_PCNT_ENCODERS.get(unit) is self:
                    _ACTIVE_PCNT_ENCODERS.pop(unit, None)
            except Exception:
                pass
            self._unit = None
        for p in (getattr(self, '_a', None), getattr(self, '_b', None)):
            if p is not None:
                try:
                    p.irq(handler=None)
                except Exception:
                    pass
        self._a = None
        self._b = None


class DRV8837Motor(object):
    """
    单个 DRV8837 直流电机驱动类（支持 01 正转 / 10 反转 / 11 刹车 / 00 滑行）。
    默认启用慢衰减 PWM（01/11 或 10/11 切换），低压供电下低速转矩更稳。
    """

    def __init__(self, in1_pin, in2_pin, direction=1, freq=PWM_FREQ, slow_decay=True, pwm_factory=None):
        self.in1_pin = int(in1_pin)
        self.in2_pin = int(in2_pin)
        self.direction = 1 if int(direction) >= 0 else -1
        self.freq = int(freq)
        self.slow_decay = bool(slow_decay)
        self._last_pct = 0.0
        self._mode = "coast"
        self._duty1 = 0
        self._duty2 = 0
        self._pwm1 = None
        self._pwm2 = None

        if pwm_factory is not None:
            self._pwm1 = pwm_factory(self.in1_pin, self.freq)
            self._pwm2 = pwm_factory(self.in2_pin, self.freq)
        elif _HAS_MACHINE:
            self._pwm1 = PWM(Pin(self.in1_pin), freq=self.freq, duty_u16=0)
            self._pwm2 = PWM(Pin(self.in2_pin), freq=self.freq, duty_u16=0)

        self.coast()

    def _set_duty(self, d1, d2):
        d1 = int(_clamp(d1, 0, 65535))
        d2 = int(_clamp(d2, 0, 65535))
        self._duty1 = d1
        self._duty2 = d2
        if self._pwm1 is not None:
            try:
                self._pwm1.duty_u16(d1)
            except Exception:
                pass
        if self._pwm2 is not None:
            try:
                self._pwm2.duty_u16(d2)
            except Exception:
                pass

    def set_speed(self, pct):
        """设置电机速度百分比 (-100.0 ~ +100.0)，0 时进入 coast(00)。"""
        pct = _clamp(float(pct), -100.0, 100.0)
        self._last_pct = pct
        effective = pct * self.direction

        if abs(effective) < 1e-6:
            self.coast()
            return

        duty = int(abs(effective) / 100.0 * 65535)
        if self.slow_decay:
            if effective > 0:
                self._mode = "01"
                self._set_duty(65535 - duty, 65535)
            else:
                self._mode = "10"
                self._set_duty(65535, 65535 - duty)
        else:
            if effective > 0:
                self._mode = "01"
                self._set_duty(0, duty)
            else:
                self._mode = "10"
                self._set_duty(duty, 0)

    def brake(self):
        """11 刹车（H 桥短路制动）。"""
        self._last_pct = 0.0
        self._mode = "brake"
        self._set_duty(65535, 65535)

    def coast(self):
        """00 滑行停止（高阻态）。"""
        self._last_pct = 0.0
        self._mode = "coast"
        self._set_duty(0, 0)

    def deinit(self):
        """安全释放 PWM 资源。"""
        self.coast()
        for p in (self._pwm1, self._pwm2):
            if p is not None:
                try:
                    p.deinit()
                except Exception:
                    pass
        self._pwm1 = None
        self._pwm2 = None


# 说明：电机 Mixin：开环 PWM+DIR 与闭环 PID（含后台 100Hz PID 线程）
class MotorMixin(object):

    # 功能：初始化电机域状态：方向修正、编码器反相、每圈脉冲、最小启动速度、PD 参数、目标位置/斜坡/积分等数组
    def _init_motor_state(self):
        # ---------- 电机参数（源自整体 __init__ 507-534 行） ----------
        self.motorDir = [0, 1, 1, 1, 1, 1, 1]
        self._encoder_invert = [0, 1, 1, 1, 1]
        self.ticksPerRev = [0, 1060, 1060, 1060, 1060, 0, 0]
        self._min_start_speed = float(MIN_START_SPEED)
        self._stop_lock = False
        # 增益单位是“PWM / tick”，随刻度一起缩放，否则闭环会突然硬 3.9 倍
        self._motor_kp = [0, _s(1.0), _s(1.0), _s(1.0), _s(1.0), 0, 0]
        self._motor_ki = [0, _s(0.02), _s(0.02), _s(0.02), _s(0.02), 0, 0]
        self._motor_kd = [0, _s(0.4), _s(0.4), _s(0.4), _s(0.4), 0, 0]
        self._target_pos = [0] * 7
        self._ramp_pos = [0.0] * 7
        self._pulse_step = [0.0] * 7
        self._pos_control = [False] * 7
        self._speed_control = [False] * 7
        self._integral = [0.0] * 7
        self._last_error = [0.0] * 7
        self._start_pos = [0] * 7
        self._is_moving = [False] * 7
        self._last_pid_pos = [0] * 7
        self._settle = [0] * 7
        self._brake_until = [0] * 7
        self._last_pwm = [0] * 7
        self._dir_locked = [False] * 7
        self._last_enc = [0] * 7
        self._speed_scale = [0.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0]

    # 功能：设置电机最小启动占空比（低于此值直接输出该值）
    def setMinStartSpeed(self, speed):
        self._min_start_speed = _clamp(float(speed), 0.0, float(SPEED_MAX))

    # 功能：设置左右轮速度同步系数（PID 线程按此纠正双轮偏差）
    def setSpeedSyncKp(self, kp):
        self._speed_sync_kp = float(kp)

    # 功能：读取当前最小启动占空比
    def getMinStartSpeed(self):
        return self._min_start_speed

    # 功能：设置停止锁定（抱闸保持，防止外力推动）
    def setStopLock(self, enabled):
        self._stop_lock = bool(enabled)

    # ==================== 电机 ====================
    # 功能：初始化指定电机：建 PWM/编码器，可设方向、编码器每圈脉冲与减速比（M1/M2 需传参才启用）
    # 默认值 ppr=13, ratio=20.4（1060 ticks/圈，对齐 C++ 与 config.py，2026-10-27 随整体文件同步修正）
    def initMotor(self, idx, direction=1, ppr=13, ratio=20.4, invert_encoder=False):
        self._ensure()
        idx = int(idx)
        if idx < 1 or idx > 4:
            return
        self.motorDir[idx] = int(direction)
        self._encoder_invert[idx] = -1 if invert_encoder else 1
        self.ticksPerRev[idx] = int(ppr * ratio * 4.0)

    # 功能：初始化 MD1/MD2 直流电机：各建 2 路 PWM
    def initDCMotor(self, idx, direction=1):
        self._ensure()
        idx = int(idx)
        if idx < 5 or idx > 6:
            return
        self.motorDir[idx] = int(direction)
        self.ticksPerRev[idx] = 0
        if _HAS_MACHINE and idx not in self._pwm:
            if idx == 5:
                self._pwm[idx] = (self._new_pwm(DM1_IN1), self._new_pwm(DM1_IN2))
            else:
                self._pwm[idx] = (self._new_pwm(DM2_IN1), self._new_pwm(DM2_IN2))

    # 功能：读取指定电机每圈编码器脉冲数
    def getTicksPerRev(self, idx):
        idx = int(idx)
        if idx < 1 or idx > 4:
            return 0
        return self.ticksPerRev[idx]

    # 功能：读取指定电机编码器累计脉冲（含方向与反相修正）
    def getEncoderCount(self, idx):
        idx = int(idx)
        if idx < 1 or idx > 4:
            return 0
        enc = self.encoders[idx]
        if enc is None:
            return 0
        return int(enc.count * self.motorDir[idx] * self._encoder_invert[idx])

    # 功能：清零指定电机编码器计数
    def clearEncoderCount(self, idx):
        idx = int(idx)
        if 1 <= idx <= 4 and self.encoders[idx] is not None:
            self.encoders[idx].clear()

    # 功能：一次设置 4 个电机的方向修正系数
    def setMotorDir(self, m1, m2, m3=1, m4=1):
        self.motorDir[1] = int(m1)
        self.motorDir[2] = int(m2)
        self.motorDir[3] = int(m3)
        self.motorDir[4] = int(m4)

    # 功能：一次设置 4 个编码器的方向修正系数 (1 或 -1)
    def setEncoderInvert(self, e1, e2, e3=1, e4=1):
        self._encoder_invert[1] = -1 if int(e1) < 0 else 1
        self._encoder_invert[2] = -1 if int(e2) < 0 else 1
        self._encoder_invert[3] = -1 if int(e3) < 0 else 1
        self._encoder_invert[4] = -1 if int(e4) < 0 else 1

    # 功能：写指定电机某通道 PWM 占空比（限幅+最小启动速度；断电保护时清 PWM）
    def _setDuty(self, idx, channel, value):
        pair = self._pwm.get(idx)
        if pair is None or pair[channel] is None:
            return
        try:
            # 0~SPEED_MAX 线性映射到 duty_u16 全域（0~65535），由 LEDC 自己量化到硬件级数
            pair[channel].duty_u16(int(_clamp(value, 0, SPEED_MAX) * 65535 // SPEED_MAX))
        except Exception:
            pass

    # 功能：按 方向×占空比 施加 PWM 到电机两引脚（AT8236 对称慢衰减互补，2026-10-28 实测定型）
    def _applyPWM(self, idx, pwm):
        # AT8236 真值表（数据手册 + 2026-10-28 四模式验证 report_at8236_pwm.md，模式D PASS）：
        #   正转/反转均为"PWM 打 IN1 或 IN2、另一脚恒 1"的慢衰减行；
        #   慢衰减速度 ∝ PWM 脚低电平时间（反相）→ 输出互补占空比：
        #     pwm>=0 → IN1=MAX-pwm, IN2=MAX
        #     pwm<0  → IN1=MAX,      IN2=MAX+pwm（PWM 换打 IN2）
        #   两方向同为慢衰减 → 正反转转速对称（实测 ±100/±200 对称 1.01~1.08，
        #   原"反转快衰减"方案不对称 0.28~0.69，且低档有启动阈值）
        pwm = int(_clamp(pwm, -SPEED_MAX, SPEED_MAX))
        if hasattr(self, '_last_pwm') and idx < len(self._last_pwm):
            self._last_pwm[idx] = pwm
        if pwm >= 0:
            self._setDuty(idx, 0, SPEED_MAX - pwm)
            self._setDuty(idx, 1, SPEED_MAX)
        else:
            self._setDuty(idx, 0, SPEED_MAX)
            self._setDuty(idx, 1, SPEED_MAX + pwm)

    # 功能：刹车指定电机：断电或锁定占空比
    def _brakeMotor(self, idx):
        if hasattr(self, '_last_pwm') and idx < len(self._last_pwm):
            self._last_pwm[idx] = 0
        lock = SPEED_MAX if self._stop_lock else 0
        self._setDuty(idx, 0, lock)
        self._setDuty(idx, 1, lock)

    # 功能：单电机开环占空比控制（负值反转，取绝对值输出）
    def motorRun(self, idx, speed):
        self._ensure()
        idx = int(idx)
        if idx < 1 or idx > 6:
            return
        if idx >= 5 and idx not in self._pwm:
            self.initDCMotor(idx, self.motorDir[idx])
        self._pos_control[idx] = False
        self._speed_control[idx] = False
        self._is_moving[idx] = False
        final = int(speed) * self.motorDir[idx]
        self._applyPWM(idx, _clamp(final, -SPEED_MAX, SPEED_MAX))

    # 功能：批量电机开环占空比控制（s1~s4，None 跳过）
    def motorsRun(self, s1, s2, s3=None, s4=None):
        self.motorRun(1, s1)
        self.motorRun(2, s2)
        if s3 is not None and s4 is not None:
            self.motorRun(3, s3)
            self.motorRun(4, s4)

    # 功能：减速停止单电机（可选立即抱闸）
    def motorStop(self, idx):
        self._ensure()
        idx = int(idx)
        if idx < 1 or idx > 6:
            return
        self._brakeMotor(idx)

    # 功能：停止全部电机并复位底盘模式/导航/校正状态
    def allStop(self):
        for i in range(1, 7):
            self.motorStop(i)
            self._is_moving[i] = False
            self._pos_control[i] = False
            self._speed_control[i] = False
            self._integral[i] = 0.0
            self._dir_locked[i] = False
            self._last_pwm[i] = 0
        self.mode = MODE_SINGLE
        self._navigating = False

    # 功能：底盘是否仍在动作中
    def isChassisMoving(self):
        if getattr(self, '_navigating', False):
            return True
        for i in range(1, 7):
            if self._is_moving[i]:
                return True
        return False

    # 功能：纯开环 PWM 控制指定时长（不参与闭环）
    def pwmControl(self, idx, speed, run_time):
        self._ensure()
        start = _now()
        while _elapsed(start) < run_time:
            self.motorRun(idx, speed)
            time.sleep_ms(1)
        self.motorStop(idx)

    # 功能：关闭指定电机位置闭环，回到开环控制
    def disablePositionControl(self, idx):
        idx = int(idx)
        if idx < 1 or idx > 4:
            return
        self._pos_control[idx] = False
        self._speed_control[idx] = False
        self._is_moving[idx] = False
        self._applyPWM(idx, 0)

    # 功能：设置指定电机位置闭环 PID 参数
    def setMotorPID(self, idx, kp, ki, kd):
        idx = int(idx)
        if idx < 1 or idx > 4:
            return
        # 入参沿用 255 刻度的手感（config.MOTOR_PID_* 直接填），内部换算到当前刻度
        self._motor_kp[idx] = kp * _S
        self._motor_ki[idx] = ki * _S
        self._motor_kd[idx] = kd * _S

    # 功能：开启指定电机位置闭环：记录起点、目标位置与斜坡步进
    def _startMotorPos(self, idx, target, step):
        self._ramp_pos[idx] = float(self.getEncoderCount(idx))
        self._start_pos[idx] = int(self._ramp_pos[idx])
        self._target_pos[idx] = int(target)
        self._pulse_step[idx] = step
        self._integral[idx] = 0.0
        self._last_error[idx] = 0.0
        self._last_pid_pos[idx] = self.getEncoderCount(idx)
        self._settle[idx] = 0
        self._brake_until[idx] = 0
        self._pos_control[idx] = True
        self._is_moving[idx] = True
        self.mode = MODE_SINGLE

    # 功能：设定电机目标角度（位置闭环，指定启停/斜坡模式）
    def setMotorTargetAngle(self, idx, angle, speed):
        self._ensure()
        idx = int(idx)
        if idx < 1 or idx > 4:
            return
        self._speed_control[idx] = False
        target = int(angle / 360.0 * self.ticksPerRev[idx])
        rps = _clamp(float(speed), 1, float(SPEED_MAX)) / float(SPEED_MAX) * 6.0
        self._startMotorPos(idx, target, rps * self.ticksPerRev[idx] * 0.01)

    # 功能：设定电机目标距离（厘米换算脉冲，位置闭环）
    def setMotorTargetDistance(self, idx, distance, speed):
        wheel_angle = distance / self._wheel_circ * 360.0
        self.setMotorTargetAngle(idx, wheel_angle, speed)

    # 功能：设定电机目标转速（速度闭环；revolutions 为圈数限位）
    def setMotorRPM(self, idx, rpm, revolutions, p=-1, i=-1, d=-1):
        self._ensure()
        idx = int(idx)
        if idx < 1 or idx > 4:
            return
        self._speed_control[idx] = False
        if p >= 0 and i >= 0 and d >= 0:
            self.setMotorPID(idx, p, i, d)
        cur = self.getEncoderCount(idx)
        target = cur + int(revolutions * self.ticksPerRev[idx])
        step = abs(rpm) / 60.0 * self.ticksPerRev[idx] * 0.01
        self._startMotorPos(idx, target, step)

    # 功能：设定电机目标速度 cm/s（换算 RPM 闭环；distance_mm 限位）
    def setMotorCMS(self, idx, cms, distance_mm, p=-1, i=-1, d=-1):
        self._ensure()
        idx = int(idx)
        if idx < 1 or idx > 4:
            return
        self._speed_control[idx] = False
        if p >= 0 and i >= 0 and d >= 0:
            self.setMotorPID(idx, p, i, d)
        cur = self.getEncoderCount(idx)
        target = cur + int(distance_mm / self._wheel_circ * self.ticksPerRev[idx])
        step = abs(cms) * 10.0 / self._wheel_circ * self.ticksPerRev[idx] * 0.01
        self._startMotorPos(idx, target, step)

    # 功能：电机相对转角：在当前角度上累计目标
    def setMotorRelativeAngle(self, idx, angle, speed):
        self._ensure()
        idx = int(idx)
        if idx < 1 or idx > 4:
            return
        if self._pos_control[idx] and self._is_moving[idx]:
            return
        self._speed_control[idx] = False
        cur = self.getEncoderCount(idx)
        target = cur + int(angle / 360.0 * self.ticksPerRev[idx])
        rps = _clamp(float(speed), 1, float(SPEED_MAX)) / float(SPEED_MAX) * 6.0
        self._startMotorPos(idx, target, rps * self.ticksPerRev[idx] * 0.01)

    # 功能：电机相对距离：在当前里程上累计目标
    def setMotorRelativeDistance(self, idx, distance, speed):
        self.setMotorRelativeAngle(idx, distance / self._wheel_circ * 360.0, speed)

    # 功能：读取电机实时转速 RPM（编码器差分估算）
    def motorSpeed(self, idx, rpm):
        self._ensure()
        idx = int(idx)
        if idx < 1 or idx > 4:
            return
        if abs(rpm) < 0.1:
            self._pulse_step[idx] = 0.0
            self._ramp_pos[idx] = float(self.getEncoderCount(idx))
            self._target_pos[idx] = self.getEncoderCount(idx)
            self._integral[idx] = 0.0
            self._last_error[idx] = 0.0
            self._pos_control[idx] = False
            self._speed_control[idx] = False
            self._is_moving[idx] = False
            self._applyPWM(idx, 0)
            return
        self._pulse_step[idx] = rpm * self.ticksPerRev[idx] * 0.01 / 60.0
        self.mode = MODE_SINGLE
        cur = self.getEncoderCount(idx)
        self._ramp_pos[idx] = float(cur)
        self._target_pos[idx] = cur
        self._integral[idx] = 0.0
        self._last_error[idx] = 0.0
        self._last_pid_pos[idx] = cur
        self._settle[idx] = 0
        self._pos_control[idx] = True
        self._speed_control[idx] = True
        self._is_moving[idx] = True

    # ==================== 电机 PID ====================
    # 功能：PID 线程核心：按当前模式计算各电机 PWM（速度同步/位置斜坡/平衡/导航校正/麦轮矢量）
    def _computeMotorPID(self, i):
        if not self._pos_control[i]:
            return
        actual = self.getEncoderCount(i)
        self._last_pid_pos[i] = actual
        delta = self._pulse_step[i]
        finished = False
        speed_control = (self.mode == MODE_SINGLE and self._speed_control[i])

        if self._is_moving[i] and not speed_control:
            if self.mode in (MODE_ROTATE, MODE_ORBIT, MODE_S_PATH) and self._use_imu_stop and self._mpu_init:
                if abs(self._error_yaw) < self._rotate_deadzone:
                    finished = True
                    if self.mode == MODE_S_PATH:
                        others = True
                        for j in range(1, 5):
                            if self._is_moving[j] and j != i:
                                others = False
                        if others:
                            self._spath_step += 1
                            if self._spath_step < self._spath_count * 2:
                                self._turn_dir = -self._turn_dir
                                self._target_yaw = self.getAngleZ() + self._turn_dir * self._spath_angle
                                self._base_enc_l = self.getEncoderCount(self._left_motor)
                                self._base_enc_r = self.getEncoderCount(self._right_motor)
                                if self._turn_dir == 1:
                                    rl = self._spath_radius + self._wheel_track / 2.0
                                    rr = self._spath_radius - self._wheel_track / 2.0
                                else:
                                    rl = self._spath_radius - self._wheel_track / 2.0
                                    rr = self._spath_radius + self._wheel_track / 2.0
                                self._speed_scale[self._left_motor] = abs(rl / self._spath_radius)
                                self._speed_scale[self._right_motor] = abs(rr / self._spath_radius)
                                arc_l = 2.0 * math.pi * rl * self._spath_angle / 360.0
                                arc_r = 2.0 * math.pi * rr * self._spath_angle / 360.0
                                self._target_pos[self._left_motor] = self._base_enc_l + int(
                                    arc_l / self._wheel_circ * self.ticksPerRev[self._left_motor])
                                self._target_pos[self._right_motor] = self._base_enc_r + int(
                                    arc_r / self._wheel_circ * self.ticksPerRev[self._right_motor])
                                self._ramp_pos[self._left_motor] = float(self._base_enc_l)
                                self._ramp_pos[self._right_motor] = float(self._base_enc_r)
                                self._start_pos[self._left_motor] = self._base_enc_l
                                self._start_pos[self._right_motor] = self._base_enc_r
                                self._pos_control[self._left_motor] = True
                                self._pos_control[self._right_motor] = True
                                self._is_moving[self._left_motor] = True
                                self._is_moving[self._right_motor] = True
                                return
            elif self.mode == MODE_SINE_WAVE:
                dl = (self.getEncoderCount(self._left_motor) - self._base_enc_l) / \
                    max(1, self.ticksPerRev[self._left_motor]) * self._wheel_circ
                dr = (self.getEncoderCount(self._right_motor) - self._base_enc_r) / \
                    max(1, self.ticksPerRev[self._right_motor]) * self._wheel_circ
                if (dl + dr) / 2.0 >= self._sine_dist:
                    finished = True
            elif self.mode in (MODE_SINGLE, MODE_ENCODER_BALANCE, MODE_IMU_BALANCE,
                               MODE_GOTO, MODE_MEC_RUN):
                if abs(self._target_pos[i] - self._start_pos[i]) < 2:
                    finished = True
                else:
                    profile_done = abs(int(self._target_pos[i] - int(self._ramp_pos[i]))) <= 1
                    err = self._target_pos[i] - actual
                    in_range = abs(err) <= 6
                    if self._target_pos[i] >= self._start_pos[i]:
                        crossed = actual >= self._target_pos[i]
                    else:
                        crossed = actual <= self._target_pos[i]
                    if profile_done and crossed and in_range:
                        self._settle[i] += 1
                        if self._settle[i] >= 30:
                            finished = True
                    else:
                        self._settle[i] = 0

            if finished:
                self._is_moving[i] = False
                self._ramp_pos[i] = float(self._target_pos[i])
                self._integral[i] = 0.0
                self._last_error[i] = 0.0
                self._settle[i] = 0
                self._dir_locked[i] = False
                self._last_pwm[i] = 0
                self._brake_until[i] = _now() + 80
                self._brakeMotor(i)
                if not self._stop_lock:
                    self._pos_control[i] = False
                    any_running = False
                    for j in range(1, 5):
                        if self._is_moving[j]:
                            any_running = True
                    if not any_running and not self._navigating:
                        self.mode = MODE_SINGLE
                    return

        if not finished and not self._is_moving[i] and self._stop_lock:
            finished = True
        if self._stop_lock and not self._is_moving[i] and _now() < self._brake_until[i]:
            self._brakeMotor(i)
            return

        mec_incremental = self.mode in (MODE_MEC_RUN, MODE_MEC_DRIVE, MODE_MEC_NAV,
                                        MODE_MEC_LINE, MODE_MEC_CONT)
        if speed_control:
            self._ramp_pos[i] += delta
        elif self.mode != MODE_V_OMEGA and not mec_incremental:
            if abs(self._target_pos[i] - int(self._ramp_pos[i])) <= abs(delta):
                self._ramp_pos[i] = float(self._target_pos[i])
            elif self._target_pos[i] > int(self._ramp_pos[i]):
                self._ramp_pos[i] += delta
            else:
                self._ramp_pos[i] -= delta

        speed = 0
        ramp_end = (self._ramp_pos[i] == float(self._target_pos[i]))
        fine = (self.mode in (MODE_ROTATE, MODE_ORBIT, MODE_S_PATH) and
                self._use_imu_stop and not finished and ramp_end)
        if fine:
            adjust = int(abs(self._error_yaw) * _s(8.0))
            adjust = int(_clamp(adjust, int(self._min_start_speed), int(_s(45))))
            if i == self._left_motor:
                d = 1 if self._error_yaw < 0 else -1
            else:
                d = -1 if self._error_yaw < 0 else 1
            speed = int(adjust * d * self._speed_scale[i])
        else:
            err = int(self._ramp_pos[i]) - actual
            hold = (self._stop_lock and not self._is_moving[i])
            if speed_control:
                kp, ki, kd = _s(0.8), _s(0.015), _s(0.25)
            else:
                kp = self._motor_kp[i]
                ki = self._motor_ki[i]
                kd = self._motor_kd[i]
            if hold:
                self._integral[i] = 0.0
            else:
                self._integral[i] = _clamp(self._integral[i] + err, -1000, 1000)
            p_out = err * kp
            i_out = self._integral[i] * ki
            d_out = (err - self._last_error[i]) * kd
            self._last_error[i] = float(err)

            ff = 0.0
            if self._is_moving[i] or speed_control:
                ramp_running = abs(self._ramp_pos[i] - self._target_pos[i]) > 1.0 or speed_control
                if ramp_running and self.ticksPerRev[i] > 0:
                    target_rps = self._pulse_step[i] * 100.0 / self.ticksPerRev[i]
                    ff = target_rps * (float(SPEED_MAX) / 6.0) * 0.7
                    if self._target_pos[i] < self._start_pos[i]:
                        ff = -ff
            speed = int(ff + p_out + i_out + d_out)

            if self._is_moving[i] and not speed_control and not self._dir_locked[i]:
                if speed > 0:
                    self._dir_locked[i] = True
                elif speed < 0:
                    self._dir_locked[i] = True
            if self._dir_locked[i] and self._is_moving[i] and not speed_control:
                pos_err = self._target_pos[i] - actual
                if pos_err > 0 and speed < 0 and abs(pos_err) > 6:
                    speed = int(self._min_start_speed)
                elif pos_err < 0 and speed > 0 and abs(pos_err) > 6:
                    speed = -int(self._min_start_speed)

            # 注意：_chassis_correction 由底盘层产生（主文件 _updateChassisLogic），
            # 它也是“PWM 单位”的量，主文件里算它的增益（BALANCE_KP/SPEED_SYNC_KP）需同样×SPEED_MAX/255。
            corr = _clamp(self._chassis_correction, -_s(80.0), _s(80.0))
            if i == self._left_motor:
                speed -= int(round(corr))
            elif i == self._right_motor:
                speed += int(round(corr))

        final_err = int(self._ramp_pos[i]) - actual
        hold = (self._stop_lock and not self._is_moving[i])
        if speed_control:
            if not hold:
                min_pwm = int(self._min_start_speed)
                if 0 < speed < min_pwm:
                    speed = min_pwm
                if 0 > speed > -min_pwm:
                    speed = -min_pwm
        else:
            if hold:
                speed = 0
                self._integral[i] = 0.0
            elif self._is_moving[i]:
                tolerance = 6
                motor_moving = abs(actual - self._last_pid_pos[i]) > 1 or abs(self._last_pwm[i]) >= _s(5)
                if 0 < abs(final_err) <= tolerance:
                    if motor_moving:
                        torque = int(self._min_start_speed * abs(final_err) / tolerance)
                        torque = int(_clamp(torque, _s(5), int(self._min_start_speed + _s(10))))
                    else:
                        torque = int(self._min_start_speed + _s(10))
                    d = 1 if final_err > 0 else -1
                    speed = int(_clamp(speed, -torque, torque))
                    if speed * d < torque:
                        speed = d * torque
                else:
                    min_pwm = int(self._min_start_speed + _s(5))
                    if motor_moving and abs(final_err) < 30:
                        min_pwm = int((self._min_start_speed + _s(5)) * abs(final_err) / 30)
                        min_pwm = int(_clamp(min_pwm, _s(5), int(self._min_start_speed + _s(5))))
                    if 0 < speed < min_pwm:
                        speed = min_pwm
                    if 0 > speed > -min_pwm:
                        speed = -min_pwm

        smoothed = speed
        if self._is_moving[i] or speed_control:
            if (speed >= 0 and self._last_pwm[i] >= 0) or (speed <= 0 and self._last_pwm[i] <= 0):
                smoothed = int(0.7 * self._last_pwm[i] + 0.3 * speed)
        self._last_pwm[i] = smoothed

        if hold:
            self._brakeMotor(i)
        else:
            self._applyPWM(i, int(_clamp(smoothed * self.motorDir[i], -SPEED_MAX, SPEED_MAX)))

