# -*- coding: utf-8 -*-
"""
ESP32-S3 装车外设探测 & 杜邦线回环专项交互测试脚本
====================================================
分段安全设计：
  - 默认阶段 0（纯只读、不动不响）：I2C0 探测 MPU6050/OLED/颜色或TOF、按键/五路灰度读取、手动拧轮 PCNT 计数
  - 确认阶段 A（需输入 'y'）：裸板/断开外设时的 GPIO19/20 推挽输出与 PWM、GPIO19<->20 回环、PWM->PCNT/正交脉冲实测
  - 确认阶段 B（需架空车轮并输入 'YES'）：OLED 亮屏、M1~M4 短时低速正反转、WS2812、蜂鸣器短检

安全承诺：阶段 B 所有电机、蜂鸣器、灯带输出全部包在 try...finally 中，
任何异常或 Ctrl+C 立即将 PWM 归零、拉低电机引脚、静音并释放资源。
"""

import gc

try:
    import utime as time
except ImportError:
    import time

from machine import Pin, PWM, I2C

try:
    from machine import Encoder, Counter
except ImportError:
    Encoder = None
    Counter = None

try:
    import neopixel
except ImportError:
    neopixel = None

# ==============================================================================
# 默认引脚常量（与 drivers/config.py 保持 1:1 对齐，改接线只改这里）
# ==============================================================================
I2C_ID = 0
I2C_SDA_PIN = 20
I2C_SCL_PIN = 19
I2C_FREQ = 400000

MPU6050_ADDR = 0x68
OLED_ADDR = 0x3C
ADDR_0X29 = 0x29                           # TCS34725 或默认地址 TOF050C (VL6180X)

# AT8236 四驱编码电机 (IN1=PWM, IN2=DIR)
MOTOR_PINS = {
    1: (10, 11),
    2: (8, 3),
    3: (15, 16),
    4: (4, 5),
}
MOTOR_DIR = {1: 1, 2: -1, 3: -1, 4: 1}
PWM_FREQ = 25000

# 4路硬件 PCNT 编码器 (unit -> (phase_a, phase_b))，对应 M1~M4
ENCODER_UNITS = (
    (0, 12, 13),                           # M1
    (1, 46, 9),                            # M2 (含 GPIO46 Input-only strapping pin)
    (2, 17, 18),                           # M3
    (3, 6, 7),                             # M4
)

BUZZER_PIN = 14
RGB_PIN = 48
KEY_PINS = (35, 36, 37)                    # 注意: OPI PSRAM (N8R8/N8R16) 上可能与内部引脚冲突
LINE_DIGITAL_PINS = (21, 47, 38, 45, 39)   # HJ-XJ5: S1~S5

# DRV8837 迷宫扩展板备用常量（按需选择）
DRV8837_MPU_I2C_ID = 0
DRV8837_MPU_SDA = 2
DRV8837_MPU_SCL = 1
DRV8837_TOF_I2C_ID = 1
DRV8837_TOF_SDA = 9
DRV8837_TOF_SCL = 8

# SSD1306 初始化序列（与 drivers/ui.py 一致，末尾 0xAE 先关显示）
_SSD1306_INIT = (
    0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40,
    0x8D, 0x14, 0x20, 0x00, 0xA1, 0xC8, 0xDA, 0x12,
    0x81, 0xCF, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0x2E, 0xAE,
)


def _ask(prompt):
    try:
        return input(prompt).strip()
    except EOFError:
        return ""


def _parse_int(s, default):
    if not s:
        return default
    try:
        return int(s)
    except ValueError:
        return default


def _safe_deinit_pwm(p):
    if p is None:
        return
    try:
        p.duty_u16(0)
    except Exception:
        pass
    try:
        p.deinit()
    except Exception:
        pass


def _safe_stop_all(pwms, motor_pin_nums, buzzer_pwm=None, rgb_np=None, encoders=None):
    """紧急停机与资源释放：PWM 归零、释放、电机脚强制拉低、关蜂鸣器与 RGB。"""
    for p in (pwms or ()):
        _safe_deinit_pwm(p)
    if buzzer_pwm is not None:
        _safe_deinit_pwm(buzzer_pwm)
    try:
        Pin(BUZZER_PIN, Pin.OUT).value(0)
    except Exception:
        pass
    for pin_num in (motor_pin_nums or ()):
        try:
            Pin(pin_num, Pin.OUT).value(0)
        except Exception:
            pass
    if rgb_np is not None:
        try:
            rgb_np[0] = (0, 0, 0)
            rgb_np.write()
        except Exception:
            pass
    for enc in (encoders or ()):
        try:
            enc.deinit()
        except Exception:
            pass


# ==============================================================================
# 阶段 0：纯只读探测（不动不响，默认执行）
# ==============================================================================
def stage0_readonly_probe():
    print("\n" + "=" * 64)
    print("[阶段 0] 纯只读硬件探测（不驱动电机、不响蜂鸣器、不做推挽输出）")
    print("=" * 64)

    devs = []
    i2c = None
    try:
        i2c = I2C(I2C_ID, sda=Pin(I2C_SDA_PIN), scl=Pin(I2C_SCL_PIN), freq=I2C_FREQ)
        devs = list(i2c.scan() or ())
        print("[I2C0] SDA=%d SCL=%d scan=%s" % (I2C_SDA_PIN, I2C_SCL_PIN, [hex(d) for d in devs]))

        if MPU6050_ADDR in devs:
            try:
                who = i2c.readfrom_mem(MPU6050_ADDR, 0x75, 1)[0]
                print("  -> 0x68 MPU6050 在线, WHO_AM_I=0x%02X" % who)
            except Exception as e:
                print("  -> 0x68 读取 WHO_AM_I 失败: %s" % e)
        if OLED_ADDR in devs:
            print("  -> 0x3C SSD1306 OLED 在线")
        if ADDR_0X29 in devs:
            # 区分 TCS34725 (cmd 0x80|0x12) 与 VL6180X/TOF050C (16位地址 0x0000)
            desc = "0x29 外设在线"
            try:
                vl_id = i2c.readfrom_mem(ADDR_0X29, 0x0000, 1, addrsize=16)[0]
                if vl_id == 0xB4:
                    desc = "0x29 VL6180X/TOF050C 在线 (model_id=0xB4)"
            except Exception:
                pass
            if "TOF050C" not in desc:
                try:
                    tcs_id = i2c.readfrom_mem(ADDR_0X29, 0x92, 1)[0]
                    if tcs_id in (0x44, 0x4D):
                        desc = "0x29 TCS34725 颜色传感器在线 (ID=0x%02X)" % tcs_id
                    else:
                        desc = "0x29 在线 (TCS reg 0x92=0x%02X)" % tcs_id
                except Exception:
                    pass
            print("  -> " + desc)
    except Exception as e:
        print("[I2C0] 探测失败: %s" % e)

    # 五路数字灰度读取
    try:
        vals = [Pin(p, Pin.IN).value() for p in LINE_DIGITAL_PINS]
        print("[五路灰度] 引脚=%s 当前读数=%s" % (LINE_DIGITAL_PINS, vals))
    except Exception as e:
        print("[五路灰度] 读取失败: %s" % e)

    # 按键读取（异常捕获，兼容 OPI PSRAM 复用脚限制）
    k_vals = []
    for p in KEY_PINS:
        try:
            k_vals.append("%d:%d" % (p, Pin(p, Pin.IN, Pin.PULL_UP).value()))
        except Exception as e:
            k_vals.append("%d:ERR(%s)" % (p, e))
    print("[按键上拉] %s" % ", ".join(k_vals))

    # 可选：手动转动车轮检查 4 路 PCNT 计数
    if Encoder is not None:
        if _ask("\n是否进入 5 秒【手拧车轮】PCNT 编码器观察？(y/N): ").lower() == "y":
            encs = []
            try:
                for u, a, b in ENCODER_UNITS:
                    e = Encoder(u, a, b, phases=4, filter_ns=1000)
                    e.value(0)
                    encs.append(e)
                print("请用手正反转动 4 个轮子（5 秒内实时打印计数值）...")
                t0 = time.ticks_ms()
                while time.ticks_diff(time.ticks_ms(), t0) < 5000:
                    print("  ticks:", ["M%d=%d" % (i + 1, encs[i].value()) for i in range(len(encs))])
                    time.sleep_ms(300)
            except Exception as e:
                print("[PCNT 手动测试] 异常: %s" % e)
            finally:
                for e in encs:
                    try:
                        e.deinit()
                    except Exception:
                        pass
                encs = []
    else:
        print("[PCNT] machine.Encoder 不存在，跳过手动转动观察")

    return i2c, devs


# ==============================================================================
# 阶段 A：确认后执行 GPIO19/20 推挽/PWM & 杜邦线回环测试
# ==============================================================================
def stageA_loopback():
    print("\n" + "=" * 64)
    print("[阶段 A] GPIO19/20 推挽与 PWM + 杜邦线回环（需确认无外部冲突电源/外设）")
    print("=" * 64)
    if _ask("确认已断开 GPIO19/20 外设（或确认裸板），执行推挽与 PWM 实测？(y/N): ").lower() != "y":
        print("已跳过阶段 A。")
        return

    # A1. GPIO19/20 独立推挽输出与 PWM 挂载测试
    pwm19 = None
    pwm20 = None
    try:
        p19 = Pin(19, Pin.OUT)
        p20 = Pin(20, Pin.OUT)
        p19.value(1)
        p20.value(0)
        time.sleep_ms(10)
        p19.value(0)
        p20.value(1)
        time.sleep_ms(10)
        print("[A1] GPIO19/20 推挽高低电平翻转完成")

        pwm19 = PWM(Pin(19), freq=1000, duty_u16=32768)
        pwm20 = PWM(Pin(20), freq=2000, duty_u16=16384)
        time.sleep_ms(50)
        print("[A1] GPIO19/20 PWM 挂载正常 (1kHz/50%, 2kHz/25%)")
    except Exception as e:
        print("[A1] 异常: %s" % e)
    finally:
        _safe_deinit_pwm(pwm19)
        _safe_deinit_pwm(pwm20)
        for pid in (19, 20):
            try:
                Pin(pid, Pin.IN)
            except Exception:
                pass

    # A2. GPIO19 <-> GPIO20 杜邦线回环测试
    if _ask("\n是否已用杜邦线短接 GPIO19 <-> GPIO20？(y/N): ").lower() == "y":
        try:
            ok = True
            for tx_id, rx_id in ((19, 20), (20, 19)):
                tx = Pin(tx_id, Pin.OUT)
                rx = Pin(rx_id, Pin.IN)
                for level in (1, 0, 1, 0):
                    tx.value(level)
                    time.sleep_ms(5)
                    got = rx.value()
                    if got != level:
                        print("  [FAIL] %d->%d 期望=%d 实测=%d" % (tx_id, rx_id, level, got))
                        ok = False
                Pin(tx_id, Pin.IN)
            print("[A2] GPIO19<->20 双向回环: %s" % ("PASS" if ok else "FAIL"))
        except Exception as e:
            print("[A2] 异常: %s" % e)
        finally:
            for pid in (19, 20):
                try:
                    Pin(pid, Pin.IN)
                except Exception:
                    pass

    # A3. PWM -> Counter 精准脉冲计数回环
    if Counter is not None and _ask("\n是否接杜邦线测 PWM -> Counter 脉冲计数？(y/N): ").lower() == "y":
        tx_pin = _parse_int(_ask("  输出 PWM 引脚编号 [默认 2]: "), 2)
        rx_pin = _parse_int(_ask("  输入 Counter 引脚编号 [默认 12]: "), 12)
        pwm = None
        cnt = None
        try:
            cnt = Counter(0, rx_pin, Counter.UP, edge=Counter.RISING, filter_ns=1000)
            cnt.value(0)
            pwm = PWM(Pin(tx_pin), freq=500, duty_u16=32768)
            time.sleep_ms(200)
            _safe_deinit_pwm(pwm)
            pwm = None
            time.sleep_ms(10)
            n = cnt.value()
            ok = (85 <= n <= 115)
            print("[A3] 500Hz x 200ms (理论~100上升沿) -> Counter 实测=%d | %s" % (n, "PASS" if ok else "FAIL"))
        except Exception as e:
            print("[A3] 异常: %s" % e)
        finally:
            _safe_deinit_pwm(pwm)
            if cnt is not None:
                try:
                    cnt.deinit()
                except Exception:
                    pass
            try:
                Pin(tx_pin, Pin.IN)
            except Exception:
                pass

    # A4. 两根杜邦线软件正交脉冲 -> Encoder(1, 46, 9, phases=4) 验证 4 倍频与正反转方向
    if Encoder is not None and _ask("\n是否接两根杜邦线测软件正交波形 -> Encoder 4倍频与方向？(y/N): ").lower() == "y":
        out_a = _parse_int(_ask("  输出 A 相引脚 [默认 2]: "), 2)
        out_b = _parse_int(_ask("  输出 B 相引脚 [默认 1]: "), 1)
        in_a = _parse_int(_ask("  编码器 A 相输入引脚 [默认 46]: "), 46)
        in_b = _parse_int(_ask("  编码器 B 相输入引脚 [默认 9]: "), 9)
        enc = None
        try:
            pa = Pin(out_a, Pin.OUT)
            pb = Pin(out_b, Pin.OUT)
            pa.value(0)
            pb.value(0)
            enc = Encoder(1, in_a, in_b, phases=4, filter_ns=1000)
            enc.value(0)
            seq = ((1, 0), (1, 1), (0, 1), (0, 0))
            for _ in range(10):
                for a_val, b_val in seq:
                    pa.value(a_val)
                    pb.value(b_val)
                    time.sleep_ms(1)
            fwd = enc.value()
            enc.value(0)
            for _ in range(10):
                for a_val, b_val in reversed(seq):
                    pa.value(a_val)
                    pb.value(b_val)
                    time.sleep_ms(1)
            rev = enc.value()
            ok = (abs(fwd) == 40 and rev == -fwd)
            print("[A4] 10周期正交 4倍频 -> 正转=%d (期望±40) 反转=%d | %s" % (fwd, rev, "PASS" if ok else "FAIL"))
        except Exception as e:
            print("[A4] 异常: %s" % e)
        finally:
            if enc is not None:
                try:
                    enc.deinit()
                except Exception:
                    pass
            for pid in (out_a, out_b):
                try:
                    Pin(pid, Pin.IN)
                except Exception:
                    pass


# ==============================================================================
# 阶段 B：架空车轮后确认执行主动输出（全部 try...finally 防失控保护）
# ==============================================================================
def _oled_smoke_test(i2c, devs):
    if i2c is None or OLED_ADDR not in devs:
        print("[B1] 未检测到 OLED (0x3C)，跳过")
        return
    if _ask("\n[B1] 是否执行 OLED (0x3C) 亮屏白框测试？(y/N): ").lower() != "y":
        return
    try:
        i2c.writeto(OLED_ADDR, b"\x00" + bytes(_SSD1306_INIT))
        # 清空全黑
        zeros = b"\x40" + (b"\x00" * 128)
        for page in range(8):
            i2c.writeto(OLED_ADDR, bytes((0x00, 0xB0 + page, 0x00, 0x10)))
            i2c.writeto(OLED_ADDR, zeros)
        i2c.writeto(OLED_ADDR, b"\x00\xAF")
        # 点亮中间 4 页条带 1 秒
        bar = b"\x40" + (b"\xFF" * 128)
        for page in (2, 3, 4, 5):
            i2c.writeto(OLED_ADDR, bytes((0x00, 0xB0 + page, 0x00, 0x10)))
            i2c.writeto(OLED_ADDR, bar)
        time.sleep_ms(1000)
        for page in range(8):
            i2c.writeto(OLED_ADDR, bytes((0x00, 0xB0 + page, 0x00, 0x10)))
            i2c.writeto(OLED_ADDR, zeros)
        print("[B1] OLED 亮屏清屏测试完成")
    except Exception as e:
        print("[B1] OLED 测试异常: %s" % e)


def _drive_motor_at8236(pwm_in1, pwm_in2, cmd_signed):
    """AT8236 对称慢衰减输出（cmd_signed: -1000..1000，0=双高停机/短刹）。"""
    max_u16 = 65535
    if cmd_signed == 0:
        pwm_in1.duty_u16(0)
        pwm_in2.duty_u16(0)
        return
    mag = min(1000, abs(int(cmd_signed)))
    duty = int(mag * max_u16 // 1000)
    if cmd_signed > 0:
        pwm_in1.duty_u16(max_u16 - duty)
        pwm_in2.duty_u16(max_u16)
    else:
        pwm_in1.duty_u16(max_u16)
        pwm_in2.duty_u16(max_u16 - duty)


def stageB_active_car(i2c, devs):
    print("\n" + "=" * 64)
    print("[阶段 B] 主动输出实测（OLED / M1~M4 微转 / WS2812 / 蜂鸣器）")
    print("=" * 64)
    _oled_smoke_test(i2c, devs)

    if _ask("\n[安全确认] 请确保【车轮已完全架空】！输入大写的 YES 继续，其他任意键跳过: ") != "YES":
        print("已跳过电机/灯光/蜂鸣器主动测试。")
        return

    all_motor_pins = []
    for in1, in2 in MOTOR_PINS.values():
        all_motor_pins.extend((in1, in2))

    # B2. 电机低速正反转 + PCNT 计数校验（逐个电机，异常或 Ctrl+C 立即全停）
    if _ask("\n[B2] 是否逐个微转 M1~M4 (约 22% PWM, 400ms 正/反转)？(y/N): ").lower() == "y":
        pwms = []
        encs = []
        try:
            for idx in (1, 2, 3, 4):
                in1, in2 = MOTOR_PINS[idx]
                u, a, b = ENCODER_UNITS[idx - 1]
                p1 = PWM(Pin(in1), freq=PWM_FREQ, duty_u16=0)
                p2 = PWM(Pin(in2), freq=PWM_FREQ, duty_u16=0)
                pwms.extend((p1, p2))
                enc = Encoder(u, a, b, phases=4, filter_ns=1000) if Encoder is not None else None
                if enc is not None:
                    encs.append(enc)
                    enc.value(0)

                d = MOTOR_DIR.get(idx, 1)
                _drive_motor_at8236(p1, p2, 220 * d)
                time.sleep_ms(400)
                _drive_motor_at8236(p1, p2, 0)
                fwd = enc.value() if enc is not None else None
                time.sleep_ms(200)

                if enc is not None:
                    enc.value(0)
                _drive_motor_at8236(p1, p2, -220 * d)
                time.sleep_ms(400)
                _drive_motor_at8236(p1, p2, 0)
                rev = enc.value() if enc is not None else None
                time.sleep_ms(200)

                print("  M%d (PWM=%d/%d, Unit=%d %d/%d): 正转=%s 反转=%s" % (idx, in1, in2, u, a, b, fwd, rev))
                # 立即释放当前电机，防止下一路异常影响
                _safe_deinit_pwm(p1)
                _safe_deinit_pwm(p2)
                Pin(in1, Pin.OUT).value(0)
                Pin(in2, Pin.OUT).value(0)
                if enc is not None:
                    enc.deinit()
            pwms = []
            encs = []
            print("[B2] M1~M4 微转测试完成（已全部停机释放）")
        except KeyboardInterrupt:
            print("\n[B2] 收到 Ctrl+C，紧急停机释放！")
        except Exception as e:
            print("[B2] 异常，已紧急停机: %s" % e)
        finally:
            _safe_stop_all(pwms, all_motor_pins, encoders=encs)

    # B3. WS2812 RGB (GPIO48) 短闪与蜂鸣器 (GPIO14) 短鸣
    if _ask("\n[B3] 是否测试 WS2812 (GPIO%d) 短闪与蜂鸣器 (GPIO%d) 200ms 短鸣？(y/N): " % (RGB_PIN, BUZZER_PIN)).lower() == "y":
        np = None
        buz = None
        try:
            if neopixel is not None:
                np = neopixel.NeoPixel(Pin(RGB_PIN), 1)
                for color in ((30, 0, 0), (0, 30, 0), (0, 0, 30), (0, 0, 0)):
                    np[0] = color
                    np.write()
                    time.sleep_ms(250)
                print("[B3] WS2812 (GPIO%d) R/G/B/灭 完成" % RGB_PIN)
            else:
                print("[B3] 未内置 neopixel，跳过灯带测试")

            buz = PWM(Pin(BUZZER_PIN), freq=2000, duty_u16=13000)
            time.sleep_ms(200)
            _safe_deinit_pwm(buz)
            buz = None
            Pin(BUZZER_PIN, Pin.OUT).value(0)
            print("[B3] 蜂鸣器 (GPIO%d) 短鸣完成" % BUZZER_PIN)
        except KeyboardInterrupt:
            print("\n[B3] 收到 Ctrl+C，立即关灯静音！")
        except Exception as e:
            print("[B3] 异常: %s" % e)
        finally:
            _safe_stop_all((), (), buzzer_pwm=buz, rgb_np=np)


def main():
    print("=" * 64)
    print("ESP32-S3 装车外设与回环交互验收 (verify_car_loopback.py)")
    print("提示: 随时按 Ctrl+C 可中断，阶段 B 会立即停机归零并释放资源")
    print("=" * 64)
    i2c, devs = stage0_readonly_probe()
    stageA_loopback()
    stageB_active_car(i2c, devs)
    gc.collect()
    print("\n=== 专项交互测试结束 ===")


if __name__ == "__main__":
    main()
