"""
VL6180X compatibility module for TOF050C.
"""
from tof050c import (
    TOF050C,
    VL6180X,
    DEFAULT_I2C_ADDR,
    ALS_GAIN_1,
    ALS_GAIN_1_25,
    ALS_GAIN_1_67,
    ALS_GAIN_2_5,
    ALS_GAIN_5,
    ALS_GAIN_10,
    ALS_GAIN_20,
    ALS_GAIN_40,
    ERROR_NONE,
    STATUS_MESSAGES,
    parse_i2c_addr,
)

__all__ = [
    "TOF050C",
    "VL6180X",
    "DEFAULT_I2C_ADDR",
    "ALS_GAIN_1",
    "ALS_GAIN_1_25",
    "ALS_GAIN_1_67",
    "ALS_GAIN_2_5",
    "ALS_GAIN_5",
    "ALS_GAIN_10",
    "ALS_GAIN_20",
    "ALS_GAIN_40",
    "ERROR_NONE",
    "STATUS_MESSAGES",
    "parse_i2c_addr",
]
