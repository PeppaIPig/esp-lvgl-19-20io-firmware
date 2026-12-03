"""
MicroPython Driver for TOF050C / VL6180X Time-of-Flight (ToF) Distance Sensor (up to 50cm)
-----------------------------------------------------------------------------------------
Author: PeppaIPig
License: MIT

Supports:
- TOF050C 50CM Laser Ranging Module (VL6180X core)
- Standard VL6180X modules
- Hardware I2C and SoftI2C across ESP32, ESP8266, RP2040 (Raspberry Pi Pico), STM32, Pyboard
- Single-shot & Continuous distance ranging (0 - 500mm / 50cm+)
- Scaling modes (1x: 0-20cm, 2x: 0-50cm, 3x: 0-60cm)
- High-precision Ambient Light Sensing (ALS / Lux)
- Detailed status and error diagnostics (Chinese & English)
"""

try:
    import utime as time
except ImportError:
    import time

# MicroPython timing compatibility shims for standard Python
if not hasattr(time, "ticks_ms"):
    time.ticks_ms = lambda: int(time.time() * 1000)
if not hasattr(time, "ticks_diff"):
    time.ticks_diff = lambda a, b: a - b
if not hasattr(time, "sleep_ms"):
    time.sleep_ms = lambda ms: time.sleep(ms / 1000.0)


# ==============================================================================
# Registers
# ==============================================================================
_REG_IDENTIFICATION_MODEL_ID              = 0x000
_REG_IDENTIFICATION_MODEL_REV_MAJOR       = 0x001
_REG_IDENTIFICATION_MODEL_REV_MINOR       = 0x002
_REG_IDENTIFICATION_MODULE_REV_MAJOR      = 0x003
_REG_IDENTIFICATION_MODULE_REV_MINOR      = 0x004
_REG_IDENTIFICATION_DATE_HI               = 0x006
_REG_IDENTIFICATION_DATE_LO               = 0x007
_REG_IDENTIFICATION_TIME                  = 0x008

_REG_SYSTEM_MODE_GPIO0                    = 0x010
_REG_SYSTEM_MODE_GPIO1                    = 0x011
_REG_SYSTEM_HISTORY_CTRL                  = 0x012
_REG_SYSTEM_INTERRUPT_CONFIG              = 0x014
_REG_SYSTEM_INTERRUPT_CLEAR               = 0x015
_REG_SYSTEM_FRESH_OUT_OF_RESET            = 0x016
_REG_SYSTEM_GROUPED_PARAMETER_HOLD        = 0x017

_REG_SYSRANGE_START                       = 0x018
_REG_SYSRANGE_THRESH_HIGH                 = 0x019
_REG_SYSRANGE_THRESH_LOW                  = 0x01A
_REG_SYSRANGE_INTERMEASUREMENT_PERIOD     = 0x01B
_REG_SYSRANGE_MAX_CONVERGENCE_TIME        = 0x01C
_REG_SYSRANGE_CROSSTALK_COMPENSATION_RATE = 0x01E
_REG_SYSRANGE_CROSSTALK_VALID_HEIGHT      = 0x021
_REG_SYSRANGE_EARLY_CONVERGENCE_ESTIMATE  = 0x022
_REG_SYSRANGE_PART_TO_PART_RANGE_OFFSET   = 0x024
_REG_SYSRANGE_RANGE_IGNORE_VALID_HEIGHT   = 0x025
_REG_SYSRANGE_RANGE_IGNORE_THRESHOLD      = 0x026
_REG_SYSRANGE_MAX_AMBIENT_LEVEL_MULT      = 0x02C
_REG_SYSRANGE_RANGE_CHECK_ENABLES         = 0x02D
_REG_SYSRANGE_VHV_RECALIBRATE             = 0x02E
_REG_SYSRANGE_VHV_REPEAT_RATE             = 0x031

_REG_SYSALS_START                         = 0x038
_REG_SYSALS_THRESH_HIGH                   = 0x03A
_REG_SYSALS_THRESH_LOW                    = 0x03C
_REG_SYSALS_INTERMEASUREMENT_PERIOD       = 0x03E
_REG_SYSALS_ANALOGUE_GAIN                 = 0x03F
_REG_SYSALS_INTEGRATION_PERIOD_HI         = 0x040
_REG_SYSALS_INTEGRATION_PERIOD_LO         = 0x041

_REG_RESULT_RANGE_STATUS                  = 0x04D
_REG_RESULT_INTERRUPT_STATUS_GPIO         = 0x04F
_REG_RESULT_ALS_VAL                       = 0x050
_REG_RESULT_RANGE_VAL                     = 0x062
_REG_RESULT_RANGE_RAW                     = 0x064
_REG_RESULT_RANGE_RETURN_RATE             = 0x066
_REG_RESULT_RANGE_REFERENCE_RATE          = 0x068
_REG_RESULT_RANGE_RETURN_AMB_COUNT        = 0x06C
_REG_RESULT_RANGE_REFERENCE_AMB_COUNT     = 0x070
_REG_RESULT_RANGE_RETURN_CONV_TIME        = 0x074
_REG_RESULT_RANGE_REFERENCE_CONV_TIME     = 0x078

_REG_READOUT_AVERAGING_SAMPLE_PERIOD      = 0x10A
_REG_I2C_SLAVE_DEVICE_ADDRESS             = 0x212
_REG_RANGE_SCALER                         = 0x096


# ==============================================================================
# Constants
# ==============================================================================
DEFAULT_I2C_ADDR = 0x29
EXPECTED_MODEL_ID = 0xB4

# Ambient Light Sensor (ALS) Gain Constants
ALS_GAIN_1       = 0x06  # 1.0x gain
ALS_GAIN_1_25    = 0x05  # 1.25x gain
ALS_GAIN_1_67    = 0x04  # 1.67x gain
ALS_GAIN_2_5     = 0x03  # 2.5x gain
ALS_GAIN_5       = 0x02  # 5.0x gain
ALS_GAIN_10      = 0x01  # 10x gain
ALS_GAIN_20      = 0x00  # 20x gain
ALS_GAIN_40      = 0x07  # 40x gain

_ALS_GAINS = {
    ALS_GAIN_1: 1.0,
    ALS_GAIN_1_25: 1.25,
    ALS_GAIN_1_67: 1.67,
    ALS_GAIN_2_5: 2.5,
    ALS_GAIN_5: 5.0,
    ALS_GAIN_10: 10.0,
    ALS_GAIN_20: 20.0,
    ALS_GAIN_40: 40.0
}

# Range Measurement Error Status Codes
ERROR_NONE               = 0
ERROR_SYSERR_1           = 1
ERROR_SYSERR_2           = 2
ERROR_SYSERR_3           = 3
ERROR_SYSERR_4           = 4
ERROR_SYSERR_5           = 5
ERROR_ECEFAIL            = 6
ERROR_NOCONVERGE         = 7
ERROR_RANGEIGNORE        = 8
ERROR_SNR                = 11
ERROR_RAWUFLOW           = 12
ERROR_RAWOFLOW           = 13
ERROR_RANGEUFLOW         = 14
ERROR_RANGEOFLOW         = 15

# Status descriptions
STATUS_MESSAGES = {
    0:  ("Success", "测量成功"),
    1:  ("System error 1", "系统错误 1"),
    2:  ("System error 2", "系统错误 2"),
    3:  ("System error 3", "系统错误 3"),
    4:  ("System error 4", "系统错误 4"),
    5:  ("System error 5", "系统错误 5"),
    6:  ("Early convergence estimate fail", "早收敛评估失败 (目标信号过弱)"),
    7:  ("No target detected", "未检测到目标物 (超出测量范围)"),
    8:  ("Ignore threshold check failed", "忽略阈值检查失败"),
    11: ("Ambient SNR error (high ambient light)", "环境光干扰过强 / 信噪比错误"),
    12: ("Raw reading underflow", "原始读数下溢"),
    13: ("Raw reading overflow", "原始读数溢出"),
    14: ("Range reading underflow", "测距读数下溢 (< 0mm)"),
    15: ("Range reading overflow", "测距读数上溢 (超出有效量程)"),
}

# Scaler register values according to ST API (ScalerLookUP)
_SCALER_VALUES = {
    1: 253,  # 0x00FD -> 1x scaling (~20cm / 200mm standard, up to 255mm)
    2: 127,  # 0x007F -> 2x scaling (~40-50cm / 500mm, up to 510mm)
    3: 84,   # 0x0054 -> 3x scaling (~50-60cm / 600mm, up to 765mm)
}


def parse_i2c_addr(addr, default=DEFAULT_I2C_ADDR):
    """Parse an integer or hex-string I2C address such as 0x29 or '0x30'."""
    if addr is None or addr == "":
        return int(default)
    if isinstance(addr, str):
        s = addr.strip()
        if s.lower().startswith("0x"):
            return int(s, 16)
        return int(s, 0)
    return int(addr)


# ==============================================================================
# Driver Class
# ==============================================================================
class TOF050C:
    """Driver for TOF050C 50CM Laser Distance Sensor (VL6180X)."""

    def __init__(self, i2c, address=DEFAULT_I2C_ADDR, scaling=2, auto_init=True):
        self.i2c = i2c
        self.address = parse_i2c_addr(address, DEFAULT_I2C_ADDR)
        self.scaling = int(scaling)
        self.ptp_offset = 0
        self.last_status = ERROR_NONE
        self.model_id = 0

        if auto_init:
            self.init()

    # --------------------------------------------------------------------------
    # Low-level I2C Helpers
    # --------------------------------------------------------------------------
    def _write_reg8(self, reg, val):
        val = val & 0xFF
        try:
            self.i2c.writeto_mem(self.address, reg, bytes([val]), addrsize=16)
        except (TypeError, AttributeError):
            buf = bytearray([(reg >> 8) & 0xFF, reg & 0xFF, val])
            self.i2c.writeto(self.address, buf)

    def _write_reg16(self, reg, val):
        hi = (val >> 8) & 0xFF
        lo = val & 0xFF
        try:
            self.i2c.writeto_mem(self.address, reg, bytes([hi, lo]), addrsize=16)
        except (TypeError, AttributeError):
            buf = bytearray([(reg >> 8) & 0xFF, reg & 0xFF, hi, lo])
            self.i2c.writeto(self.address, buf)

    def _read_reg8(self, reg):
        try:
            return self.i2c.readfrom_mem(self.address, reg, 1, addrsize=16)[0]
        except (TypeError, AttributeError):
            reg_buf = bytearray([(reg >> 8) & 0xFF, reg & 0xFF])
            self.i2c.writeto(self.address, reg_buf)
            return self.i2c.readfrom(self.address, 1)[0]

    def _read_reg16(self, reg):
        try:
            data = self.i2c.readfrom_mem(self.address, reg, 2, addrsize=16)
            return (data[0] << 8) | data[1]
        except (TypeError, AttributeError):
            reg_buf = bytearray([(reg >> 8) & 0xFF, reg & 0xFF])
            self.i2c.writeto(self.address, reg_buf)
            data = self.i2c.readfrom(self.address, 2)
            return (data[0] << 8) | data[1]

    # --------------------------------------------------------------------------
    # Initialization and Configuration
    # --------------------------------------------------------------------------
    def init(self):
        model_id = self._read_reg8(_REG_IDENTIFICATION_MODEL_ID)
        self.model_id = model_id
        if model_id != EXPECTED_MODEL_ID:
            raise RuntimeError(
                "Failed to detect VL6180X/TOF050C. Expected Model ID 0x{:02X}, got 0x{:02X}".format(
                    EXPECTED_MODEL_ID, model_id
                )
            )

        fresh = self._read_reg8(_REG_SYSTEM_FRESH_OUT_OF_RESET) & 0x01
        if fresh:
            self._load_tuning_settings()
            self._write_reg8(_REG_SYSTEM_FRESH_OUT_OF_RESET, 0x00)

        self.ptp_offset = self._read_reg8(_REG_SYSRANGE_PART_TO_PART_RANGE_OFFSET)
        self.set_scaling(self.scaling)
        return True

    def _load_tuning_settings(self):
        tuning_table = (
            (0x0207, 0x01),
            (0x0208, 0x01),
            (0x0096, 0x00),
            (0x0097, 0xFD),
            (0x00E3, 0x00),
            (0x00E4, 0x04),
            (0x00E5, 0x02),
            (0x00E6, 0x01),
            (0x00E7, 0x03),
            (0x00F5, 0x02),
            (0x00D9, 0x05),
            (0x00DB, 0xCE),
            (0x00DC, 0x03),
            (0x00DD, 0xF8),
            (0x009F, 0x00),
            (0x00A3, 0x3C),
            (0x00B7, 0x00),
            (0x00BB, 0x3C),
            (0x00B2, 0x09),
            (0x00CA, 0x09),
            (0x0198, 0x01),
            (0x01B0, 0x17),
            (0x01AD, 0x00),
            (0x00FF, 0x05),
            (0x0100, 0x05),
            (0x0199, 0x05),
            (0x01A6, 0x1B),
            (0x01AC, 0x3E),
            (0x01A7, 0x1F),
            (0x0030, 0x00),
            (_REG_SYSTEM_MODE_GPIO1, 0x10),
            (_REG_READOUT_AVERAGING_SAMPLE_PERIOD, 0x30),
            (_REG_SYSALS_ANALOGUE_GAIN, 0x46),
            (_REG_SYSRANGE_VHV_REPEAT_RATE, 0xFF),
            (_REG_SYSALS_INTEGRATION_PERIOD_HI, 0x00),
            (_REG_SYSALS_INTEGRATION_PERIOD_LO, 0x63),
            (_REG_SYSRANGE_VHV_RECALIBRATE, 0x01),
            (_REG_SYSRANGE_INTERMEASUREMENT_PERIOD, 0x09),
            (_REG_SYSALS_INTERMEASUREMENT_PERIOD, 0x31),
            (_REG_SYSTEM_INTERRUPT_CONFIG, 0x24),
        )
        for reg, val in tuning_table:
            self._write_reg8(reg, val)

    def set_scaling(self, scaling):
        scaling = int(scaling)
        if scaling not in _SCALER_VALUES:
            raise ValueError("Scaling factor must be 1, 2, or 3")

        self.scaling = scaling
        scaler_val = _SCALER_VALUES[scaling]
        self._write_reg16(_REG_RANGE_SCALER, scaler_val)
        self._write_reg8(_REG_SYSRANGE_PART_TO_PART_RANGE_OFFSET, self.ptp_offset // scaling)
        self._write_reg8(_REG_SYSRANGE_CROSSTALK_VALID_HEIGHT, 20 // scaling)

        rce = self._read_reg8(_REG_SYSRANGE_RANGE_CHECK_ENABLES)
        if scaling == 1:
            self._write_reg8(_REG_SYSRANGE_RANGE_CHECK_ENABLES, rce | 0x01)
        else:
            self._write_reg8(_REG_SYSRANGE_RANGE_CHECK_ENABLES, rce & 0xFE)

    def get_scaling(self):
        return self.scaling

    # --------------------------------------------------------------------------
    # Distance Ranging (Single-Shot)
    # --------------------------------------------------------------------------
    def read_range(self, timeout_ms=500):
        start_time = time.ticks_ms()
        while not (self._read_reg8(_REG_RESULT_RANGE_STATUS) & 0x01):
            if time.ticks_diff(time.ticks_ms(), start_time) > timeout_ms:
                raise TimeoutError("Timeout waiting for device ready")
            time.sleep_ms(1)

        self._write_reg8(_REG_SYSRANGE_START, 0x01)

        start_time = time.ticks_ms()
        while not (self._read_reg8(_REG_RESULT_INTERRUPT_STATUS_GPIO) & 0x04):
            if time.ticks_diff(time.ticks_ms(), start_time) > timeout_ms:
                raise TimeoutError("Timeout waiting for range measurement complete")
            time.sleep_ms(1)

        raw_range = self._read_reg8(_REG_RESULT_RANGE_VAL)
        self.last_status = (self._read_reg8(_REG_RESULT_RANGE_STATUS) >> 4) & 0x0F
        self._write_reg8(_REG_SYSTEM_INTERRUPT_CLEAR, 0x07)
        return raw_range * self.scaling

    def read_distance(self, ignore_error=False, timeout_ms=500):
        dist_mm = self.read_range(timeout_ms=timeout_ms)
        if self.last_status == ERROR_NONE or ignore_error:
            return dist_mm
        return None

    def read_distance_cm(self, ignore_error=False, timeout_ms=500):
        dist_mm = self.read_distance(ignore_error=ignore_error, timeout_ms=timeout_ms)
        if dist_mm is not None:
            return round(dist_mm / 10.0, 1)
        return None

    def read_range_status(self):
        return self.last_status

    def is_valid(self):
        return self.last_status == ERROR_NONE

    def status_message(self, status=None, lang="zh"):
        if status is None:
            status = self.last_status
        msg_tuple = STATUS_MESSAGES.get(status, ("Unknown error ({})".format(status), "未知错误 ({})".format(status)))
        return msg_tuple[1] if lang in ("zh", "cn") else msg_tuple[0]

    get_status_message = status_message

    # --------------------------------------------------------------------------
    # Continuous Distance Ranging
    # --------------------------------------------------------------------------
    def start_continuous(self, period_ms=100):
        period_ms = int(period_ms)
        if period_ms < 10:
            period_ms = 10
        elif period_ms > 2550:
            period_ms = 2550

        period_reg = max(0, min(254, (period_ms // 10) - 1))
        self._write_reg8(_REG_SYSRANGE_INTERMEASUREMENT_PERIOD, period_reg)
        self._write_reg8(_REG_SYSRANGE_START, 0x03)

    def is_continuous_ready(self):
        return bool(self._read_reg8(_REG_RESULT_INTERRUPT_STATUS_GPIO) & 0x04)

    def read_continuous(self):
        raw_range = self._read_reg8(_REG_RESULT_RANGE_VAL)
        self.last_status = (self._read_reg8(_REG_RESULT_RANGE_STATUS) >> 4) & 0x0F
        self._write_reg8(_REG_SYSTEM_INTERRUPT_CLEAR, 0x07)
        return raw_range * self.scaling

    def stop_continuous(self):
        self._write_reg8(_REG_SYSRANGE_START, 0x01)

    # --------------------------------------------------------------------------
    # Ambient Light Sensor (ALS / Lux)
    # --------------------------------------------------------------------------
    def read_lux(self, gain=ALS_GAIN_5, integration_ms=100, timeout_ms=500):
        reg = self._read_reg8(_REG_SYSTEM_INTERRUPT_CONFIG)
        reg &= ~0x38
        reg |= (0x04 << 3)
        self._write_reg8(_REG_SYSTEM_INTERRUPT_CONFIG, reg)

        self._write_reg8(_REG_SYSALS_INTEGRATION_PERIOD_HI, (integration_ms >> 8) & 0xFF)
        self._write_reg8(_REG_SYSALS_INTEGRATION_PERIOD_LO, integration_ms & 0xFF)

        if gain not in _ALS_GAINS:
            gain = ALS_GAIN_1
        self._write_reg8(_REG_SYSALS_ANALOGUE_GAIN, 0x40 | gain)
        self._write_reg8(_REG_SYSALS_START, 0x01)

        start_time = time.ticks_ms()
        while True:
            status_gpio = (self._read_reg8(_REG_RESULT_INTERRUPT_STATUS_GPIO) >> 3) & 0x07
            if status_gpio == 0x04:
                break
            if time.ticks_diff(time.ticks_ms(), start_time) > timeout_ms:
                raise TimeoutError("Timeout waiting for ALS measurement")
            time.sleep_ms(1)

        raw_als = self._read_reg16(_REG_RESULT_ALS_VAL)
        self._write_reg8(_REG_SYSTEM_INTERRUPT_CLEAR, 0x07)

        gain_factor = _ALS_GAINS.get(gain, 1.0)
        lux = (0.32 * raw_als) / gain_factor * (100.0 / integration_ms)
        return round(lux, 2)

    # --------------------------------------------------------------------------
    # Utility and Calibration
    # --------------------------------------------------------------------------
    def set_offset(self, offset_mm):
        self.ptp_offset = int(offset_mm)
        self._write_reg8(_REG_SYSRANGE_PART_TO_PART_RANGE_OFFSET, self.ptp_offset // self.scaling)

    def change_address(self, new_address):
        new_address = parse_i2c_addr(new_address, self.address)
        if new_address < 0x08 or new_address > 0x77:
            raise ValueError("I2C address out of valid range (0x08 - 0x77)")

        self._write_reg8(_REG_I2C_SLAVE_DEVICE_ADDRESS, new_address & 0x7F)
        self.address = new_address

    def get_device_info(self):
        return {
            "model_id": hex(self._read_reg8(_REG_IDENTIFICATION_MODEL_ID)),
            "model_rev_major": self._read_reg8(_REG_IDENTIFICATION_MODEL_REV_MAJOR),
            "model_rev_minor": self._read_reg8(_REG_IDENTIFICATION_MODEL_REV_MINOR),
            "module_rev_major": self._read_reg8(_REG_IDENTIFICATION_MODULE_REV_MAJOR),
            "module_rev_minor": self._read_reg8(_REG_IDENTIFICATION_MODULE_REV_MINOR),
            "scaling": self.scaling,
            "address": hex(self.address)
        }


VL6180X = TOF050C
