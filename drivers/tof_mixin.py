# -*- coding: utf-8 -*-
"""
tof_mixin.py —— TOF050C / VL6180X 激光测距传感器 Mixin
========================================================================
支持：
  - 用户自主配置 I2C 总线号 (0/1)、SDA/SCL 引脚、从机 I2C 地址 (默认 0x29) 与量程倍率 (1x/2x/3x)；
  - 单次 mm/cm 测距、连续测距、状态诊断、环境光 Lux 读取、零点偏移、动态修改从机地址。
"""

from _utils import resolve_i2c_bus, scan_i2c_addr

try:
    from machine import Pin, I2C
    _HAS_MACHINE = True
except ImportError:
    Pin = None
    I2C = None
    _HAS_MACHINE = False

try:
    from tof050c import TOF050C, DEFAULT_I2C_ADDR, ALS_GAIN_5, parse_i2c_addr
except ImportError:
    TOF050C = None
    DEFAULT_I2C_ADDR = 0x29
    ALS_GAIN_5 = 0x02
    def parse_i2c_addr(addr, default=0x29):
        return int(addr, 0) if isinstance(addr, str) else int(addr or default)

from config import DRV8837_TOF_I2C_ID, DRV8837_TOF_SDA, DRV8837_TOF_SCL


class TofMixin(object):
    """TOF050C 激光测距传感器功能 Mixin"""

    def _init_tof_state(self):
        self._tof = None
        self._tof_i2c = None
        self._tof_i2c_id = DRV8837_TOF_I2C_ID
        self._tof_sda = DRV8837_TOF_SDA
        self._tof_scl = DRV8837_TOF_SCL
        self._tof_addr = DEFAULT_I2C_ADDR
        self._tof_scaling = 2
        self._tof_continuous = False

    def init_tof(self, i2c_id=1, sda=8, scl=9, addr=DEFAULT_I2C_ADDR, scaling=2, i2c=None):
        """
        初始化 TOF050C 激光测距传感器
        :param i2c_id: ESP32 I2C 总线编号 (0 或 1，默认 1 避免与 I2C0 颜色传感器地址冲突)
        :param sda: SDA 引脚 (默认 9；注：若迷宫板接线为 SDA=9, SCL=8 请按实际填写)
        :param scl: SCL 引脚 (默认 8)
        :param addr: 7 位 I2C 地址，支持整数或十六进制字符串 (默认 0x29)
        :param scaling: 量程倍率 1(20cm), 2(50cm), 3(60cm)
        """
        if hasattr(self, '_ensure'):
            self._ensure()
        if not hasattr(self, '_tof'):
            self._init_tof_state()

        if TOF050C is None:
            print("[TOF050C] tof050c 驱动未就绪")
            return False

        addr_int = parse_i2c_addr(addr, DEFAULT_I2C_ADDR)
        bus_id = int(i2c_id)
        sda_pin = int(sda)
        scl_pin = int(scl)
        scaling = int(scaling)

        if i2c is None and not _HAS_MACHINE:
            print("[TOF050C] 离线/仿真环境：虚拟初始化完成 (addr=0x%02X, scaling=%dx)" % (addr_int, scaling))
            self._tof_i2c_id = bus_id
            self._tof_sda = sda_pin
            self._tof_scl = scl_pin
            self._tof_addr = addr_int
            self._tof_scaling = scaling
            return True

        try:
            i2c_obj = resolve_i2c_bus(
                self, bus_id, sda_pin, scl_pin,
                i2c_cls=I2C, pin_cls=Pin, i2c_obj=i2c, freq=400000,
            )
        except Exception as e:
            print("[TOF050C] 创建 I2C%d 失败，跳过初始化:" % bus_id, e)
            self._tof = None
            self._tof_continuous = False
            return False

        if i2c_obj is None:
            print("[TOF050C] I2C%d (SDA=%d, SCL=%d) 总线未就绪，跳过初始化" % (bus_id, sda_pin, scl_pin))
            self._tof = None
            self._tof_continuous = False
            return False

        self._tof_i2c = i2c_obj
        self._tof_i2c_id = bus_id
        self._tof_sda = sda_pin
        self._tof_scl = scl_pin
        self._tof_addr = addr_int
        self._tof_scaling = scaling

        devs, found = scan_i2c_addr(i2c_obj, addr_int)
        if not found:
            print("[TOF050C] I2C%d (SDA=%d, SCL=%d) scan=%s 未检测到 0x%02X，跳过初始化" % (
                bus_id, sda_pin, scl_pin, [hex(d) for d in devs], addr_int
            ))
            self._tof = None
            self._tof_continuous = False
            return False

        try:
            self._tof = TOF050C(i2c_obj, address=addr_int, scaling=scaling, auto_init=True)
            self._tof_continuous = False
            print("[TOF050C] 初始化成功 (I2C%d SDA=%d SCL=%d addr=0x%02X scaling=%dx)" % (
                bus_id, sda_pin, scl_pin, addr_int, scaling
            ))
            return True
        except Exception as e:
            print("[TOF050C] 初始化失败:", e)
            self._tof = None
            self._tof_continuous = False
            return False

    def tof_read_mm(self, ignore_error=False, timeout_ms=500):
        """单次读取距离 (mm)，失败或超量程时返回 -1（除非 ignore_error=True）。"""
        if self._tof is None:
            return -1
        try:
            val = self._tof.read_distance(ignore_error=bool(ignore_error), timeout_ms=int(timeout_ms))
            return -1 if val is None else int(val)
        except Exception:
            return -1

    def tof_read_cm(self, ignore_error=False, timeout_ms=500):
        """单次读取距离 (cm)，失败或超量程时返回 -1.0（除非 ignore_error=True）。"""
        if self._tof is None:
            return -1.0
        try:
            val = self._tof.read_distance_cm(ignore_error=bool(ignore_error), timeout_ms=int(timeout_ms))
            return -1.0 if val is None else float(val)
        except Exception:
            return -1.0

    def tof_start_continuous(self, period_ms=40):
        """启动连续测距模式。"""
        if self._tof is None:
            return False
        self._tof.start_continuous(period_ms=int(period_ms))
        self._tof_continuous = True
        return True

    def tof_is_ready(self):
        """查询连续测距新样本是否就绪。"""
        if self._tof is None:
            return False
        try:
            return bool(self._tof.is_continuous_ready())
        except Exception:
            return False

    def tof_read_continuous_mm(self):
        """读取连续测距最新距离 (mm)。"""
        if self._tof is None:
            return -1
        try:
            return int(self._tof.read_continuous())
        except Exception:
            return -1

    def tof_stop_continuous(self):
        """停止连续测距模式。"""
        if self._tof is None:
            return
        try:
            self._tof.stop_continuous()
        finally:
            self._tof_continuous = False

    def tof_is_valid(self):
        """最近一次测距结果是否有效。"""
        if self._tof is None:
            return False
        return bool(self._tof.is_valid())

    def tof_status_code(self):
        """获取最近一次测距状态码 (0 表示成功)。"""
        if self._tof is None:
            return -1
        return int(self._tof.read_range_status())

    def tof_status_message(self, lang='zh'):
        """获取最近一次测距状态中文或英文说明。"""
        if self._tof is None:
            return "未初始化" if lang in ('zh', 'cn') else "Not initialized"
        return self._tof.status_message(lang=lang)

    def tof_read_lux(self, gain=ALS_GAIN_5, integration_ms=100):
        """读取环境光照度 (Lux)。"""
        if self._tof is None:
            return 0.0
        try:
            return float(self._tof.read_lux(gain=int(gain), integration_ms=int(integration_ms)))
        except Exception:
            return 0.0

    def tof_set_scaling(self, scaling):
        """设置测距量程倍率: 1(20cm), 2(50cm), 3(60cm)。"""
        self._tof_scaling = int(scaling)
        if self._tof is not None:
            self._tof.set_scaling(self._tof_scaling)

    def tof_set_offset(self, offset_mm):
        """设置测距零点偏移补偿 (mm)。"""
        if self._tof is not None:
            self._tof.set_offset(int(offset_mm))

    def tof_change_address(self, new_addr):
        """动态修改 TOF050C 从机 I2C 地址（断电前生效，避免与 0x29 冲突）。"""
        if self._tof is None:
            return self._tof_addr
        new_addr_int = parse_i2c_addr(new_addr, self._tof_addr)
        self._tof.change_address(new_addr_int)
        self._tof_addr = new_addr_int
        return new_addr_int

    # 驼峰别名兼容
    initTOF = init_tof
    tofReadMM = tof_read_mm
    tofReadCM = tof_read_cm
    tofStartContinuous = tof_start_continuous
    tofIsReady = tof_is_ready
    tofReadContinuousMM = tof_read_continuous_mm
    tofStopContinuous = tof_stop_continuous
    tofIsValid = tof_is_valid
    tofStatusCode = tof_status_code
    tofStatusMessage = tof_status_message
    tofReadLux = tof_read_lux
    tofSetScaling = tof_set_scaling
    tofSetOffset = tof_set_offset
    tofChangeAddress = tof_change_address
