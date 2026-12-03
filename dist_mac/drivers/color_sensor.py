# -*- coding: utf-8 -*-
"""
TCS34725 颜色识别功能模块 (MicroPython)
包含白平衡校准、HSV 转换、颜色判定与 RGB 灯控制纯功能函数。
"""

import time
import math
import json
try:
    from machine import Pin
except ImportError:
    Pin = None

# TCS34725 I2C 地址与寄存器
TCS34725_ADDR = 0x29
CMD_BIT = 0x80
CMD_AUTO_INC = 0x20

REG_ENABLE = 0x00
REG_ATIME = 0x01
REG_CONTROL = 0x0F
REG_ID = 0x12
REG_STATUS = 0x13
REG_CDATAL = 0x14

ENABLE_PON = 0x01
ENABLE_AEN = 0x02

INTEGRATION_50MS = 0xEB
GAIN_4X = 0x01

# 默认白平衡增益系数 (TCS34725 的绿色通道灵敏度远高于红蓝通道，默认补偿)
DEFAULT_WHITE_BALANCE = {
    "kr": 1.65,
    "kg": 1.00,
    "kb": 1.35
}

# 当前生效的白平衡参数
_wb_factors = dict(DEFAULT_WHITE_BALANCE)

# 标准色彩映射表
COLOR_PALETTE = {
    "Red":     (255, 0, 0),
    "Orange":  (255, 100, 0),
    "Yellow":  (255, 220, 0),
    "Green":   (0, 255, 0),
    "Cyan":    (0, 255, 255),
    "Blue":    (0, 0, 255),
    "Purple":  (160, 0, 255),
    "Pink":    (255, 20, 147),
    "White":   (255, 255, 255),
    "Black":   (0, 0, 0),
    "Unknown": (0, 0, 0)
}

COLOR_NAMES_CN = {
    "Red": "红色", "Orange": "橙色", "Yellow": "黄色", "Green": "绿色",
    "Cyan": "青色", "Blue": "蓝色", "Purple": "紫色", "Pink": "粉色",
    "White": "白色", "Black": "黑色/暗态", "Unknown": "未知"
}


def tcs34725_init(i2c, atime=INTEGRATION_50MS, gain=GAIN_4X, led_pin=None):
    """
    初始化 TCS34725 传感器，并尝试载入已保存的白平衡参数
    """
    i2c.writeto(TCS34725_ADDR, bytes([CMD_BIT | REG_ID]), False)
    chip_id = i2c.readfrom(TCS34725_ADDR, 1)[0]
    if chip_id not in (0x44, 0x4D, 0x10):
        print("警告: 传感器 ID 为 0x{:02X} (预期 0x44)".format(chip_id))

    i2c.writeto(TCS34725_ADDR, bytes([CMD_BIT | REG_ATIME, atime]))
    i2c.writeto(TCS34725_ADDR, bytes([CMD_BIT | REG_CONTROL, gain]))

    i2c.writeto(TCS34725_ADDR, bytes([CMD_BIT | REG_ENABLE, ENABLE_PON]))
    time.sleep_ms(5)
    i2c.writeto(TCS34725_ADDR, bytes([CMD_BIT | REG_ENABLE, ENABLE_PON | ENABLE_AEN]))

    if led_pin is not None:
        pin = Pin(led_pin, Pin.OUT)
        pin.value(1)

    load_calibration()
    time.sleep_ms(60)
    return True


def tcs34725_read_raw(i2c):
    """读取传感器原始 16 位 (red, green, blue, clear)"""
    i2c.writeto(TCS34725_ADDR, bytes([CMD_BIT | CMD_AUTO_INC | REG_CDATAL]), False)
    data = i2c.readfrom(TCS34725_ADDR, 8)
    clear = data[0] | (data[1] << 8)
    red   = data[2] | (data[3] << 8)
    green = data[4] | (data[5] << 8)
    blue  = data[6] | (data[7] << 8)
    return red, green, blue, clear


def calibrate_white(i2c, samples=10, save_file="color_calib.json"):
    """
    【白平衡校准功能函数】
    请在探头前 5~10mm 处对准一张白纸，调用本函数进行校准。
    计算使白纸反射时 R ≈ G ≈ B 的增益因子，并持久化到 JSON 文件。
    """
    print("正在进行白平衡采样，请保持探头正对白纸...")
    sum_r, sum_g, sum_b = 0, 0, 0
    valid_samples = 0

    for _ in range(samples):
        r, g, b, c = tcs34725_read_raw(i2c)
        if c > 50:
            sum_r += r
            sum_g += g
            sum_b += b
            valid_samples += 1
        time.sleep_ms(50)

    if valid_samples == 0:
        print("错误: 光线过暗，未能完成白平衡采样！")
        return False

    avg_r = sum_r / valid_samples
    avg_g = sum_g / valid_samples
    avg_b = sum_b / valid_samples

    # 以 G 通道为基准计算红蓝通道补偿比例
    kr = avg_g / avg_r if avg_r > 0 else 1.0
    kg = 1.00
    kb = avg_g / avg_b if avg_b > 0 else 1.0

    _wb_factors["kr"] = round(kr, 3)
    _wb_factors["kg"] = round(kg, 3)
    _wb_factors["kb"] = round(kb, 3)

    print("白平衡校准成功！参数: kr={:.3f}, kg={:.3f}, kb={:.3f}".format(kr, kg, kb))

    try:
        with open(save_file, "w") as f:
            json.dump(_wb_factors, f)
        print("校准参数已保存至", save_file)
    except Exception as e:
        print("保存校准文件失败:", e)

    return True


def load_calibration(save_file="color_calib.json"):
    """从文件载入白平衡校准参数"""
    global _wb_factors
    try:
        with open(save_file, "r") as f:
            data = json.load(f)
            if "kr" in data and "kg" in data and "kb" in data:
                _wb_factors.update(data)
                print("已加载白平衡参数:", _wb_factors)
                return True
    except Exception:
        pass
    _wb_factors = dict(DEFAULT_WHITE_BALANCE)
    return False


def set_white_balance(kr, kg, kb, save=False, save_file="color_calib.json"):
    """手动设置白平衡因子，可选持久化保存至 JSON 文件"""
    _wb_factors["kr"] = float(kr)
    _wb_factors["kg"] = float(kg)
    _wb_factors["kb"] = float(kb)
    if save:
        try:
            with open(save_file, "w") as f:
                json.dump(_wb_factors, f)
        except Exception as e:
            print("保存白平衡校准文件失败:", e)


def rgb_to_hsv(r, g, b):
    """RGB (0~255) 转换为 HSV (H:0~360, S:0~1, V:0~1)"""
    r_n, g_n, b_n = r / 255.0, g / 255.0, b / 255.0
    cmax = max(r_n, g_n, b_n)
    cmin = min(r_n, g_n, b_n)
    diff = cmax - cmin

    if cmax == cmin:
        h = 0.0
    elif cmax == r_n:
        h = (60.0 * ((g_n - b_n) / diff) + 360.0) % 360.0
    elif cmax == g_n:
        h = (60.0 * ((b_n - r_n) / diff) + 120.0) % 360.0
    else:
        h = (60.0 * ((r_n - g_n) / diff) + 240.0) % 360.0

    s = 0.0 if cmax == 0 else (diff / cmax)
    v = cmax
    return h, s, v


def detect_color(i2c):
    """
    【颜色识别功能函数】
    带白平衡校正的颜色识别函数，输出准确颜色及对应的 RGB 灯点亮值
    """
    red, green, blue, clear = tcs34725_read_raw(i2c)

    # 1. 暗光 / 无物体检测
    if clear < 20:
        color_key = "Black"
        return {
            "color_en": color_key,
            "color_cn": COLOR_NAMES_CN[color_key],
            "display_rgb": COLOR_PALETTE[color_key],
            "hsv": (0.0, 0.0, 0.0),
            "raw": (red, green, blue, clear)
        }

    # 2. 应用白平衡增益校正
    r_cal = red * _wb_factors["kr"]
    g_cal = green * _wb_factors["kg"]
    b_cal = blue * _wb_factors["kb"]

    # 3. 归一化到 0~255
    max_val = max(r_cal, g_cal, b_cal)
    if max_val > 0:
        rf = (r_cal / max_val) * 255.0
        gf = (g_cal / max_val) * 255.0
        bf = (b_cal / max_val) * 255.0
    else:
        rf, gf, bf = 0, 0, 0

    r = min(255, int(rf))
    g = min(255, int(gf))
    b = min(255, int(bf))

    h, s, v = rgb_to_hsv(r, g, b)

    # 4. 白色判定: 白平衡后各通道接近平衡，饱和度极低 (s < 0.22) 且有足够亮度
    if s < 0.22 and clear > 80:
        color_key = "White"
    # 5. 根据色相角 H 区分各种标准颜色
    elif h >= 345 or h < 18:
        color_key = "Red"
    elif 18 <= h < 45:
        color_key = "Orange"
    elif 45 <= h < 75:
        color_key = "Yellow"
    elif 75 <= h < 165:
        color_key = "Green"
    elif 165 <= h < 200:
        color_key = "Cyan"
    elif 200 <= h < 265:
        color_key = "Blue"
    elif 265 <= h < 320:
        color_key = "Purple"
    elif 320 <= h < 345:
        color_key = "Pink"
    else:
        color_key = "Unknown"

    return {
        "color_en": color_key,
        "color_cn": COLOR_NAMES_CN.get(color_key, "未知"),
        "display_rgb": COLOR_PALETTE.get(color_key, (r, g, b)),
        "hsv": (h, s, v),
        "raw": (red, green, blue, clear)
    }


def show_color_on_rgb_led(np, color_data, brightness=0.2):
    """
    【RGB灯同步显示功能函数】
    识别到什么颜色，RGB 灯就显示什么颜色
    """
    if isinstance(color_data, dict):
        r, g, b = color_data.get("display_rgb", (0, 0, 0))
    elif isinstance(color_data, str):
        r, g, b = COLOR_PALETTE.get(color_data, (0, 0, 0))
    elif isinstance(color_data, (tuple, list)) and len(color_data) == 3:
        r, g, b = color_data
    else:
        r, g, b = 0, 0, 0

    br = max(0.0, min(1.0, brightness))
    scaled_color = (int(r * br), int(g * br), int(b * br))

    for i in range(len(np)):
        np[i] = scaled_color
    np.write()
