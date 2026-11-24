"""
MpuMixin —— MPU6050 姿态（内联 _MPU6050 驱动，与整体文件一致；
蓝图决策#7：后续可用 单独文件/mpu6050.py 增强版驱动（轴映射/滤波系数）替换本内联驱动）
====================================================
来源：整体文件/esp32s3robot.py（C++ 完整 MicroPython 镜像，唯一蓝本）
拆分日期：2026-10-27（拆分对比移植 项目）
本文件为 Mixin 拆分产物：方法名/逻辑与 整体文件/esp32s3robot.py 逐字一致（无损拆分，仅
补 imports / 工具函数 / 状态初始化），尚未与其它模块整合（整合入口 esp32s3robot.py 留待
后续阶段）。跨模块方法调用（self.xxx）在最终组合成 ESP32S3Robot 大类后可用。
独立验证方法：先调用本模块的 _init_xxx_state() 初始化本域状态，再调用公共方法。
"""
from _utils import _now, _Obj


import time
import math
try:
    import machine
    from machine import Pin, PWM, I2C
    _HAS_MACHINE = True
except ImportError:
    _HAS_MACHINE = False
from config import (I2C_SDA_PIN, I2C_SCL_PIN)

# 说明：MPU6050 驱动（整体文件内联版，逻辑同 MPU6050_light）
class _MPU6050(object):
    """MPU6050_light 的 MicroPython 移植"""

    # 功能：MPU6050 驱动对象初始化（保存 I2C 句柄与地址）
    def __init__(self, i2c, addr=0x68):
        self.i2c = i2c
        self.addr = addr
        self.gyro_lsb = 131.0
        self.acc_lsb = 16384.0
        self.gyro_off = [0.0, 0.0, 0.0]
        self.acc_off = [0.0, 0.0, 0.0]
        self.filter_coef = 0.98
        self.upside_down = False
        self.angle_x = 0.0
        self.angle_y = 0.0
        self.angle_z = 0.0
        self.acc = [0.0, 0.0, 0.0]
        self.gyro = [0.0, 0.0, 0.0]
        self.temp = 0.0
        self._prev_ms = 0
        self.ok = False

    # 功能：写 MPU6050 寄存器（单字节）
    def _w(self, reg, val):
        self.i2c.writeto_mem(self.addr, reg, bytes([val]))

    # 功能：初始化 MPU6050：唤醒、配置陀螺仪/加速度计量程与采样率
    def begin(self, gyro_cfg=0, acc_cfg=0):
        try:
            if self.addr not in self.i2c.scan():
                return 1
        except Exception:
            pass
        try:
            self._w(0x6B, 0x01)
            # 2026-10-28 调整：原 0x19=0 / 0x1A=0 是 8kHz 采样 + DLPF 关闭，
            # 陀螺 Z 轴噪声直接进 angle_z 积分（随机游走 + 目标漂），直行会慢慢弯。
            # 45=100Hz 采样、0x03=42Hz 低通，对小车动态足够，噪声降一个量级。
            self._w(0x19, 0x09)   # SMPLRT_DIV=9 → 1kHz/(1+9)=100Hz
            self._w(0x1A, 0x03)   # DLPF_CFG=3 → 陀螺 42Hz / 加速度 44Hz
            if gyro_cfg == 0:
                self.gyro_lsb = 131.0
                self._w(0x1B, 0x00)
            elif gyro_cfg == 1:
                self.gyro_lsb = 65.5
                self._w(0x1B, 0x08)
            elif gyro_cfg == 2:
                self.gyro_lsb = 32.8
                self._w(0x1B, 0x10)
            else:
                self.gyro_lsb = 16.4
                self._w(0x1B, 0x18)
            if acc_cfg == 0:
                self.acc_lsb = 16384.0
                self._w(0x1C, 0x00)
            elif acc_cfg == 1:
                self.acc_lsb = 8192.0
                self._w(0x1C, 0x08)
            elif acc_cfg == 2:
                self.acc_lsb = 4096.0
                self._w(0x1C, 0x10)
            else:
                self.acc_lsb = 2048.0
                self._w(0x1C, 0x18)
            time.sleep_ms(100)
            self.fetch()
            self.angle_x = self._acc_angle_x()
            self.angle_y = self._acc_angle_y()
            self._prev_ms = _now()
            self.ok = True
            return 0
        except Exception as e:
            print('[MPU6050] begin failed:', e)
            self.ok = False
            return 1

    # 功能：读取 14 字节原始数据（加速度/温度/陀螺仪）
    def fetch(self):
        try:
            raw = self.i2c.readfrom_mem(self.addr, 0x3B, 14)
        except Exception:
            return
        # 功能：将高低两字节合成有符号 16 位整数（内嵌工具）
        def s16(h, l):
            v = (h << 8) | l
            return v - 65536 if v >= 32768 else v
        ax = s16(raw[0], raw[1])
        ay = s16(raw[2], raw[3])
        az = s16(raw[4], raw[5])
        tp = s16(raw[6], raw[7])
        gx = s16(raw[8], raw[9])
        gy = s16(raw[10], raw[11])
        gz = s16(raw[12], raw[13])
        self.acc[0] = ax / self.acc_lsb - self.acc_off[0]
        self.acc[1] = ay / self.acc_lsb - self.acc_off[1]
        sign = -1.0 if self.upside_down else 1.0
        self.acc[2] = sign * az / self.acc_lsb - self.acc_off[2]
        self.temp = (tp + 12412.0) / 340.0
        self.gyro[0] = gx / self.gyro_lsb - self.gyro_off[0]
        self.gyro[1] = gy / self.gyro_lsb - self.gyro_off[1]
        self.gyro[2] = gz / self.gyro_lsb - self.gyro_off[2]

    # 功能：角度环绕处理：限制在 ±limit 内取最近等效值
    def _wrap(self, angle, limit):
        if angle != angle or angle in (float('inf'), float('-inf')):
            return 0.0
        angle = math.fmod(angle, 2 * limit)
        if angle > limit:
            angle -= 2 * limit
        if angle < -limit:
            angle += 2 * limit
        return angle

    # 功能：由加速度计估算 X 轴倾角
    def _acc_angle_x(self):
        az = self.acc[2]
        sgz = 1.0 if az >= 0 else -1.0
        return math.atan2(self.acc[1], sgz * math.sqrt(az * az + self.acc[0] * self.acc[0])) * 57.29578

    # 功能：由加速度计估算 Y 轴倾角
    def _acc_angle_y(self):
        az = self.acc[2]
        return -math.atan2(self.acc[0], math.sqrt(az * az + self.acc[1] * self.acc[1])) * 57.29578

    # 功能：姿态融合更新：陀螺仪积分 + 加速度计互补滤波
    def update(self):
        self.fetch()
        ax = self._acc_angle_x()
        ay = self._acc_angle_y()
        sgz = 1.0 if self.acc[2] >= 0 else -1.0
        t = _now()
        dt = time.ticks_diff(t, self._prev_ms) * 0.001
        self._prev_ms = t
        # 2026-10-27 修复：dt 钳制阈值 1.0→5.0（整体文件原值在采样间隔≥1s 时
        # 频繁清零，陀螺积分失效→角度退化为低通、偏航完全不动；见 new_test_mpu6050 验证分析）
        if dt > 5.0 or dt < 0.0:
            dt = 0.0
        self.angle_x = self._wrap(self.filter_coef * (ax + self._wrap(
            self.angle_x + self.gyro[0] * dt - ax, 180)) + (1.0 - self.filter_coef) * ax, 180)
        self.angle_y = self._wrap(self.filter_coef * (ay + self._wrap(
            self.angle_y + sgz * self.gyro[1] * dt - ay, 90)) + (1.0 - self.filter_coef) * ay, 90)

        # 航向角积分 (引入 0.12 deg/s 静止死区滤波，彻底消除静止时底噪微漂自增)
        gz_eff = self.gyro[2]
        if abs(gz_eff) < 0.12:
            gz_eff = 0.0
        self.angle_z += gz_eff * dt

    # 功能：静止校准零漂（陀螺仪/加速度计可选）
    def calc_offsets(self, calib_gyro=True, calib_acc=True):
        if calib_gyro:
            self.gyro_off = [0.0, 0.0, 0.0]
        if calib_acc:
            self.acc_off = [0.0, 0.0, 0.0]
        acc = [0.0, 0.0, 0.0]
        gyr = [0.0, 0.0, 0.0]
        # 2026-10-28：100 → 500 样本（≈1s），零偏估计更稳，对齐 config.MPU6050_CALIB_NB
        n = 500
        for _ in range(n):
            self.fetch()
            acc[0] += self.acc[0]
            acc[1] += self.acc[1]
            acc[2] += self.acc[2] - 1.0
            gyr[0] += self.gyro[0]
            gyr[1] += self.gyro[1]
            gyr[2] += self.gyro[2]
            time.sleep_ms(1)
        if calib_acc:
            self.acc_off = [acc[0] / n, acc[1] / n, acc[2] / n]
        if calib_gyro:
            self.gyro_off = [gyr[0] / n, gyr[1] / n, gyr[2] / n]
        self._prev_ms = _now()  # 重置积分时钟，防止校准耗时引发 dt 突变


# 说明：IMU Mixin：初始化/校准/姿态读取/四元数（内联 _MPU6050 驱动）
class MpuMixin(object):

    def _ensure(self):
        """混入类基础桩：若上层组合类没有实现 _ensure 则安全跳过。"""
        pass

    # 功能：初始化 IMU 缓存：四元数/欧拉角/角速度/线加速度占位
    def _init_mpu_state(self):
        # ---------- IMU 缓存（源自整体 __init__ 660-670 行） ----------
        self.quatCache = _Obj()
        self.quatCache.w = 1.0
        self.quatCache.x = 0.0
        self.quatCache.y = 0.0
        self.quatCache.z = 0.0
        self.imuData = _Obj()
        for _n in ('orientation_w', 'orientation_x', 'orientation_y', 'orientation_z',
                   'orientation_euler_x', 'orientation_euler_y', 'orientation_euler_z',
                   'angular_velocity_x', 'angular_velocity_y', 'angular_velocity_z',
                   'linear_acceleration_x', 'linear_acceleration_y', 'linear_acceleration_z'):
            setattr(self.imuData, _n, 0.0)

    # ==================== MPU6050 ====================
    # 功能：扫描 I2C 设备列表
    def i2c_probe(self, sda=I2C_SDA_PIN, scl=I2C_SCL_PIN):
        if not _HAS_MACHINE:
            return []
        try:
            _pscl = Pin(scl, Pin.IN, Pin.PULL_UP)
            _psda = Pin(sda, Pin.IN, Pin.PULL_UP)
            if _pscl.value() == 0 or _psda.value() == 0:
                return []
            if self.i2c is None:
                self.i2c = I2C(0, scl=Pin(scl), sda=Pin(sda), freq=400000)
            return self.i2c.scan()
        except Exception as e:
            print('[S3R] I2C probe failed:', e)
            return []

    # 功能：初始化 IMU：建 I2C、创建驱动并开始（可指定 SDA/SCL）
    def initMPU6050(self, sda=I2C_SDA_PIN, scl=I2C_SCL_PIN):
        self._ensure()
        if not _HAS_MACHINE:
            return 1
        try:
            # 1. 优先复用已有 I2C 总线并检测 MPU6050 (0x68)
            if hasattr(self, 'i2c') and self.i2c is not None:
                try:
                    if 0x68 in self.i2c.scan():
                        self.mpu = _MPU6050(self.i2c)
                        self.mpu.upside_down = self._mpu_upside_down
                        status = self.mpu.begin()
                        self._mpu_init = (status == 0)
                        if self._mpu_init:
                            self._yaw_offset = 0.0
                        return status
                except Exception:
                    pass

            # 2. 智能引脚自适应：同时尝试 (sda, scl) 与反向引脚 (scl, sda)
            cand_pins = [(sda, scl), (scl, sda)]
            for p_sda, p_scl in cand_pins:
                try:
                    temp_i2c = I2C(0, scl=Pin(p_scl), sda=Pin(p_sda), freq=400000)
                    if 0x68 in temp_i2c.scan():
                        self.i2c = temp_i2c
                        sda, scl = p_sda, p_scl
                        break
                except Exception:
                    pass

            if self.i2c is None:
                _pscl = Pin(scl, Pin.IN, Pin.PULL_UP)
                _psda = Pin(sda, Pin.IN, Pin.PULL_UP)
                if _pscl.value() == 0 or _psda.value() == 0:
                    print('[MPU6050] I2C 线路未就绪或未通电 (SCL=%d, SDA=%d)，安全跳过' % (_pscl.value(), _psda.value()))
                    self._mpu_init = False
                    return 1
                self.i2c = I2C(0, scl=Pin(scl), sda=Pin(sda), freq=400000)

            self.mpu = _MPU6050(self.i2c)
            self.mpu.upside_down = self._mpu_upside_down
            status = self.mpu.begin()
            self._mpu_init = (status == 0)
            if self._mpu_init:
                self._yaw_offset = 0.0
            return status
        except Exception as e:
            print('[S3R] MPU6050 init failed:', e)
            self._mpu_init = False
            return 1

    # 功能：IMU 静止校准零漂
    def calibrateMPU6050(self, calib_gyro=True, calib_acc=True, settle_ms=500):
        if not self._mpu_init or self.mpu is None:
            return
        if settle_ms > 0:
            time.sleep_ms(settle_ms)
        self.mpu.calc_offsets(calib_gyro, calib_acc)

    # 功能：刷新 IMU 数据（PID 线程周期调用）
    def updateMPU6050(self):
        if not self._mpu_init or self.mpu is None:
            return
        try:
            self.mpu.update()
        except Exception:
            pass

    # 功能：设置 IMU 安装方向（倒装）
    def setMPU6050UpsideDown(self, upside_down):
        self._mpu_upside_down = bool(upside_down)
        if self._mpu_init and self.mpu is not None:
            self.mpu.upside_down = self._mpu_upside_down

    # 功能：读取 X 轴角度（度）
    def getAngleX(self):
        return self.mpu.angle_x if self._mpu_init and self.mpu else 0.0

    # 功能：读取 Y 轴角度（度）
    def getAngleY(self):
        return self.mpu.angle_y if self._mpu_init and self.mpu else 0.0

    # 功能：读取 Z 轴角度（度）
    def getAngleZ(self):
        if self._mpu_init and self.mpu is not None:
            return self.mpu.angle_z + self._yaw_offset
        return 0.0

    # 功能：读取 X 轴加速度（g）
    def getAccX(self):
        return self.mpu.acc[0] if self._mpu_init and self.mpu else 0.0

    # 功能：读取 Y 轴加速度（g）
    def getAccY(self):
        return self.mpu.acc[1] if self._mpu_init and self.mpu else 0.0

    # 功能：读取 Z 轴加速度（g）
    def getAccZ(self):
        return self.mpu.acc[2] if self._mpu_init and self.mpu else 0.0

    # 功能：读取 X 轴角速度（deg/s）
    def getGyroX(self):
        return self.mpu.gyro[0] if self._mpu_init and self.mpu else 0.0

    # 功能：读取 Y 轴角速度（deg/s）
    def getGyroY(self):
        return self.mpu.gyro[1] if self._mpu_init and self.mpu else 0.0

    # 功能：读取 Z 轴角速度（deg/s）
    def getGyroZ(self):
        return self.mpu.gyro[2] if self._mpu_init and self.mpu else 0.0

    # 功能：读取芯片温度（℃）
    def getMPU6050Temp(self):
        return self.mpu.temp if self._mpu_init and self.mpu else 0.0

    # 功能：欧拉角转四元数（角度输入）
    def euler2Quaternion(self, roll, pitch, yaw):
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        self.quatCache.w = cy * cp * cr + sy * sp * sr
        self.quatCache.x = cy * cp * sr - sy * sp * cr
        self.quatCache.y = sy * cp * sr + cy * sp * cr
        self.quatCache.z = sy * cp * cr - cy * sp * sr

    # 功能：返回 IMU 数据对象（四元数/欧拉角/角速度/线加速度）
    def getImuDriverData(self, item=None):
        ax = self.getAngleX()
        ay = self.getAngleY()
        az = self.getAngleZ()
        self.euler2Quaternion(math.radians(ax), math.radians(ay), math.radians(az))
        self.imuData.orientation_w = self.quatCache.w
        self.imuData.orientation_x = self.quatCache.x
        self.imuData.orientation_y = self.quatCache.y
        self.imuData.orientation_z = self.quatCache.z
        self.imuData.angular_velocity_x = self.getGyroX()
        self.imuData.angular_velocity_y = self.getGyroY()
        self.imuData.angular_velocity_z = self.getGyroZ()
        self.imuData.linear_acceleration_x = self.getAccX()
        self.imuData.linear_acceleration_y = self.getAccY()
        self.imuData.linear_acceleration_z = self.getAccZ()
        if item is None:
            return self.imuData
        it = str(item).lower().strip()
        if it in ('yaw', 'z', 'anglez', 'getanglez'):
            return az
        if it in ('pitch', 'y', 'angley', 'getangley'):
            return ay
        if it in ('roll', 'x', 'anglex', 'getanglex'):
            return ax
        if it in ('accx', 'getaccx'):
            return self.getAccX()
        if it in ('accy', 'getaccy'):
            return self.getAccY()
        if it in ('accz', 'getaccz'):
            return self.getAccZ()
        if it in ('gyrox', 'getgyrox'):
            return self.getGyroX()
        if it in ('gyroy', 'getgyroy'):
            return self.getGyroY()
        if it in ('gyroz', 'getgyroz'):
            return self.getGyroZ()
        if it in ('temp', 'temperature', 'getmpu6050temp'):
            return self.getMPU6050Temp()
        return az
        self.imuData.orientation_x = self.quatCache.x
        self.imuData.orientation_y = self.quatCache.y
        self.imuData.orientation_z = self.quatCache.z
        self.imuData.orientation_euler_x = ax
        self.imuData.orientation_euler_y = ay
        self.imuData.orientation_euler_z = az
        self.imuData.angular_velocity_x = self.getGyroX()
        self.imuData.angular_velocity_y = self.getGyroY()
        self.imuData.angular_velocity_z = self.getGyroZ()
        self.imuData.linear_acceleration_x = self.getAccX()
        self.imuData.linear_acceleration_y = self.getAccY()
        self.imuData.linear_acceleration_z = self.getAccZ()

