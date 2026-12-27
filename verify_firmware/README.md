# ESP32-S3 定制固件验收测试包使用说明

本测试包包含 3 份**零 `drivers/` 源码依赖**的独立验收脚本，用于在不考虑是否将 Python 业务驱动编译进固件的前提下，验证新编译或第三方交付的 ESP32-S3 MicroPython 固件是否完全兼容当前定制版本的**硬件引脚释放、存储分区、PCNT 硬件编码器、中断安全、运行时模块与软复位可靠性**。

---

## 一、目录结构

| 文件 / 目录 | 运行位置 | 说明与安全级别 |
| --- | --- | --- |
| [README.md](README.md) | — | 本说明文档 |
| [requirements.txt](requirements.txt) | PC | PC 端依赖清单（仅 `pyserial>=3.5`） |
| [verify_firmware.py](verify_firmware.py) | ESP32-S3 板端 | **基线验收主脚本**：裸板与已装车均安全运行。不做 GPIO19/20 推挽输出或 PWM 挂载，不驱动电机/蜂鸣器/RGB；所有资源均在 `try...finally` 中释放，支持同一 REPL 会话幂等重复运行。 |
| [verify_car_loopback.py](verify_car_loopback.py) | ESP32-S3 板端 | **交互式专项实测脚本**：默认纯只读探测（I2C0 扫 `19/20`、五路灰度、按键、可选手拧 PCNT）；输入 `y` 测 GPIO19/20 推挽/PWM 与杜邦线回环；架空车轮并输入 `YES` 测电机/OLED/WS2812/蜂鸣器（全 `try...finally` 紧急停机）。 |
| [verify_soft_reset_pc.py](verify_soft_reset_pc.py) | PC 端 Python 3 | **PC 端全自动串口验收脚本**：硬复位抓取冷启动横幅、读取板子 MAC、在 raw REPL 中内存执行 `verify_firmware.py`（不写入/不覆盖板载 `boot.py`/`main.py`）、连续 3 轮 friendly REPL `Ctrl+D` 软复位压测（支持 BLE 时自动含「BLE + 4路 PCNT 同时开启 → 软复位 → 全部重建」组合轮），并自动按 MAC 保存 `.log` 与 `.json` 报告。 |
| `reference_logs/` | — | 交付包内附带的实机参考基线日志（2 台 `N8R2` 旧固件基线板 + 整车实测），方便对照输出格式。 |

> 运行 `verify_soft_reset_pc.py` 时，会自动在 `--log-dir`（默认为当前脚本目录下的 `logs/`）生成 `<MAC>_<YYYYMMDD_HHMMSS>_<PASS|FAIL>.log` 和 `.json`。

---

## 二、环境准备

1. **硬件连接**：必须使用开发板上的 **UART USB 接口**（由板载 CH340 / CP2102 转串口芯片连接至 `GPIO43/TX`、`GPIO44/RX`）。
   - 注意：`GPIO19/20` 已释放为普通 IO，原生 USB 口无串口响应属于预期行为。
2. **关闭占用串口的软件**：运行 PC 端验收脚本前，务必关闭 Thonny、Mixly、串口助手等工具。
3. **安装 PC 端依赖**（Python 3.8+，Windows / macOS / Linux 通用）：
   ```bash
   python3 -m pip install -r requirements.txt
   ```
   （Windows 若未配置 `python3`，请改用 `python -m pip install -r requirements.txt`。）

---

## 三、快速开始

### 1. PC 端全自动串口验收（推荐）

```bash
# ① 严格验收新固件（默认必过 bluetooth 深度校验）
python3 verify_soft_reset_pc.py --expected-psram N8R8

# ② 指定其他 PSRAM 档位（可选: N8R2 / N8R8 / N8R16）
python3 verify_soft_reset_pc.py --expected-psram N8R16
python3 verify_soft_reset_pc.py --expected-psram N8R2

# ③ 兼容当前旧固件基线测试（旧固件 MICROPY_PY_BLUETOOTH=0）
python3 verify_soft_reset_pc.py --allow-no-ble

# ④ 指定串口 / 自定义日志目录 / 不落盘
python3 verify_soft_reset_pc.py --port /dev/cu.usbserial-xxx --expected-psram N8R8 --log-dir ./logs
python3 verify_soft_reset_pc.py --port COM3 --expected-psram N8R8
python3 verify_soft_reset_pc.py --allow-no-ble --no-log
```

**常用参数说明**：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `--port` | 自动探测 | 指定串口号（自动优先识别 CH340/CH341/CP2102/FTDI 等 UART0 口） |
| `--baud` | `115200` | 串口波特率 |
| `--expected-psram` | 自动识别 | 严格校验目标档位：`N8R2` / `N8R8` / `N8R16`（不指定时自动识别，PSRAM 为 `0` 直接 `FAIL`） |
| `--allow-no-ble` | 关闭 | 开启后将 `bluetooth` 缺失/失败降级为 `WARN`（仅用于旧固件基线回归） |
| `--rounds` | `3` | 连续 `Ctrl+D` 软复位压测轮数（强制至少 3 轮） |
| `--skip-hard-reset` | 关闭 | 跳过开头 `RTS` 硬复位抓冷启动横幅 |
| `--log-dir` | `./logs` | 绑定 MAC 的 `.log` / `.json` 自动保存目录 |
| `--no-log` | 关闭 | 禁用自动落盘 |
| `--json-out` | 无 | 额外导出 JSON 到指定路径 |

### 2. 板端直接运行（Thonny / REPL）

- 打开 [verify_firmware.py](verify_firmware.py) 直接运行即可。
  - 顶部可配置 `EXPECTED_PSRAM`（默认 `None`）、`ALLOW_NO_BLE`（默认 `False`，测旧固件时改 `True`）。
  - 也可作为模块导入调用：`run_tests(expected_psram='N8R8', allow_no_ble=False)`。
- 如需做 **杜邦线回环** 或 **装车外设/执行器实测**，运行 [verify_car_loopback.py](verify_car_loopback.py) 并按终端提示分段确认：
  - **阶段 0（默认只读、不动不响）**：扫 `I2C0 (SDA=20, SCL=19)` 识别 `0x68` MPU6050 / `0x3C` OLED / `0x29` TCS34725 或 VL6180X(TOF050C)、读取五路灰度 `(21, 47, 38, 45, 39)` 与按键 `(35, 36, 37)`，可选 5 秒手拧车轮观察 PCNT 计数。
  - **阶段 A（输入 `y` 确认）**：需断开 GPIO19/20 外设（或裸板）。实测推挽翻转、PWM 挂载、可选 `GPIO19 ↔ GPIO20` 互读、可选 `PWM → Counter`（默认 `2 → 12`）与软件正交波形 → `Encoder(1, 46, 9, phases=4)`（默认 `2 → 46, 1 → 9`）验证 4 倍频与正反转方向。
  - **阶段 B（架空车轮并输入大写 `YES` 确认）**：可选 OLED 亮屏、M1~M4 低速正反转（22% PWM × 400ms）+ PCNT 计数方向核对、WS2812 (`GPIO48`) 短闪、蜂鸣器 (`GPIO14`) 短鸣；全程 `try...finally` 保护，任意异常或 `Ctrl+C` 立即归零停机并释放资源。

---

## 四、验收项与分级判据

结果分级为 `PASS` / `FAIL` / `WARN` / `INFO` / `SKIP`；**存在任意 `FAIL` 项即总结论为未通过（PC 脚本退出码 `1`），`WARN` 与 `INFO` 不阻塞通过。**

| 模块 | 校验内容 | 分级 | 说明 / 当前基线 |
| --- | --- | --- | --- |
| **系统与 Flash** | `sys.platform == 'esp32'`、`os.uname()`、`machine.freq()`、`machine.unique_id()`、`esp.flash_size() >= 8MB` | `PASS/FAIL` | 三板型（N8R2/N8R8/N8R16）均为 8MB Flash（兼容更大 Flash） |
| **PSRAM** | 总堆识别档位（为 `0` 直接 `FAIL`）；指定 `--expected-psram` 严格匹配；按实测档位做连续 `bytearray` 双特征页写入 + 全量回读 + `del` 后 `gc.collect()` 回收检查（差额 ≤ 16KB） | `PASS/FAIL` | N8R2: 256KB / N8R8: 1MB / N8R16: 2MB 连续块 |
| **分区表与 VFS** | `esp32.Partition` 枚举 `factory` / `vfs`（兼容 v1.19.1 无 `SUBTYPE_DATA_FAT` 常量，兜底 `0x81`）；`os.statvfs('/')` 对照分区大小（75%~105% 且 ≥ 4.5MB）；1024B 文件读写删 | `PASS/FAIL`（App 偏小为 `WARN`） | 标准布局：`factory=0x2F0000`、`vfs=0x500000` |
| **GPIO19 / 20 释放** | 读取 `USB_SERIAL_JTAG_CONF0_REG (0x60038018)` 确认 `USB_PAD_ENABLE (bit14) == 0`；输入上下拉读数；只读 `I2C(0, sda=20, scl=19).scan()`（即使空扫描也绝不做推挽/PWM，避免装车误伤） | `PASS/FAIL` | 若扫到外设，外部上拉压过弱下拉判 `PASS`；推挽/PWM 在 `verify_car_loopback.py` 阶段 A 验证 |
| **GPIO45~48 中断** | 仅以 `Pin.IN` 模式注册/注销 `Pin.irq()`（避开 43/44 控制台脚与 strapping 输出风险），配合 256B RAM `bytearray` + VFS 文件双哨兵校验无越界踩踏 | `PASS/FAIL` | 修复官方 40 引脚中断数组越界 Bug（需扩展至 `SOC_GPIO_PIN_COUNT=49`） |
| **4路 PCNT 与生命周期** | `Encoder/encoder/Counter/counter` 及常量导出；4 路同时初始化（含 `GPIO46`）；32 位 `±2e9`/`filter_ns`/`pause`/`resume`/`status`；5 类非法参数预校验不破坏旧单元；同会话接管与 5 个失效方法保护；`del`+`gc.collect()` finaliser 回收；`Counter` 基础模式 | `PASS/FAIL` | **64 位 setter (`value(10000000000)`) 独立记 `WARN`**：当前 `machine_encoder.c` 用 `mp_obj_get_int_truncated` 会截断为 `1410065408`，不阻断基线通过 |
| **核心运行时模块** | `machine.PWM` API、`network`、`neopixel`、`framebuf`、`_thread`（锁与子线程）、`json`/`uselect`/`struct`/`re`/`math`/`ticks_ms` | `PASS/FAIL` | — |
| **Bluetooth 深度校验** | `BLE()` → `irq()` → `active(True)` → 6 字节 MAC → `gap_name`/`mtu`/`gap_advertise(None)`/`gap_scan(None)` → `active(False)` | **默认 `FAIL`** | 传入 `--allow-no-ble`（或 `ALLOW_NO_BLE=True`）降级为 `WARN`；旧固件 `MICROPY_PY_BLUETOOTH=0` |
| **LVGL 8.3 契约** | 按 `drivers/ui.py` 实际依赖验证 `lv.color_t.__SIZE__ == 4`、`disp_draw_buf_t`/`disp_drv_t`、离线 `flush_cb` 与 `color_p.__dereference__`/`flush_ready`（同会话幂等） | `WARN`（非阻塞） | 缺失或不兼容仅提示 `WARN`；`ili9XXX` 为 `INFO` 探测 |
| **`espnow` 模块** | 探测 `espnow.ESPNow` | `WARN`（非阻塞） | 当前 `lv_micropython` v1.19.1 基线原本未内置，新固件带了则报 `PASS` |
| **PC 端软复位压测** | 至少 3 轮：初始化 4 路 `Encoder(0..3)` 不 `deinit` → 退出 raw REPL 回到 friendly REPL → 发 `\x04` 确认出现 `MPY: soft reboot` → `\x03` 打断 `boot.py`/`main.py` → 重建 4 路单元；若固件支持 BLE，第 2 轮自动执行「`BLE active(True)` + 4 路 `Encoder` 同时开启 → 软复位 → 全部重建」组合压测 | `PASS/FAIL` | 严格区分 raw REPL 执行符 `\x04` 与 friendly REPL 软复位符 `\x04` |

---

## 五、已完成的参考基线实测（`N8R2` 旧固件）

交付包内 `reference_logs/`（仓库中可参见本地测试记录）已验证以下两台实机：

1. **裸板 `98:88:E0:A8:23:2C`**（`YugegeRobot S3-N8R2 v1.1`，`--expected-psram N8R2 --allow-no-ble`）
   - 冷启动抓包成功（`rst:0x1 (POWERON),boot:0x8 (SPI_FAST_FLASH_BOOT)`）
   - 寄存器变化实证：`JTAG_CONF0=0x00004200 (PAD_EN=1)` → `0x00000100 (PAD_EN=0)`
   - 汇总：`PASS=26 FAIL=0 WARN=3 INFO=13 SKIP=0`；3 轮 `Ctrl+D` 软复位压测 `PASS`；同会话连跑两遍幂等 `PASS`
   - 反向校验（`--expected-psram N8R8` 且不开 `--allow-no-ble`）：正确报 `FAIL`（PSRAM 档位不匹配 + `bluetooth` 缺失），退出码 `1`
2. **悬空整车 `10:BD:A3:62:66:70`**（`YugegeRobot S3-N8R2 v1.1`，接 MPU6050 + 五路灰度 + 4WD 电机）
   - 基线验收：`PASS=27 FAIL=0 WARN=3 INFO=12 SKIP=0`（`I2C0` 直接扫到 `0x68`），3 轮软复位 `PASS`
   - 整车专项：`MPU6050 WHO_AM_I=0x68`（`|accel|=1.001g`, `20.1℃`）、五路灰度读数稳定、M1~M4（含 **M2 `GPIO46/9`**）正反转计数对称且符号相反、WS2812 (`GPIO48`) 与蜂鸣器 (`GPIO14`) 均 `PASS`

**待接收方/新固件补测项**：
- `N8R8` / `N8R16` 硬件档位实机验证；
- 新固件编入 `bluetooth` 后，去掉 `--allow-no-ble` 执行完整验收（自动触发第 2 轮「BLE + 4路 PCNT」组合软复位压测）；
- 如新固件支持 `OLED` / `0x29` 传感器或需要硬件杜邦线脉冲精度校验，请运行 `verify_car_loopback.py` 阶段 A/B 并回传日志。

---

## 六、常见问题排查

1. **未识别到串口 / 提示 `VID=0x303A`**：请确认数据线插在板载 CH340/CP2102 对应的 **UART USB 口**，而非 ESP32-S3 原生 USB 口，并确认电脑已安装对应串口驱动且关闭了 Thonny。
2. **DTR/RTS 未抓到冷启动横幅**：部分开发板未焊接自动复位三极管，脚本会自动兜底调用 `machine.reset()` 抓横幅，并主动发送 `\x03` 打断可能阻塞的 `boot.py`/`main.py`。
3. **跑 `verify_firmware.py` 提示 `bluetooth` 失败**：默认按新固件标准严格判 `FAIL`；验证旧版基线固件时请加上 `--allow-no-ble`（PC 端）或修改顶部 `ALLOW_NO_BLE = True`（板端）。
4. **需要回传测试结果**：直接把 `logs/` 目录下对应的 `<MAC>_<时间戳>_<PASS|FAIL>.log` 和 `.json` 文件发回即可。
