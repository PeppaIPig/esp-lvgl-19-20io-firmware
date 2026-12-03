# -*- coding: utf-8 -*-
"""
ESP32-S3 小车 MicroPython —— 全局配置（唯一真相源）
====================================================
2026-10-27 拆分：由 单独文件/config.py（实测量产）与 整体文件/esp32s3robot.py（唯一蓝本）
头部常量合并而成。换引脚、调参只改本文件一处。

规则：
- config.py 不 import 任何模块，只提供常量；
- 硬件模块只依赖 config.py，禁止反向依赖；
- 公共 API 驼峰、常量大写、内部工具 snake_case。

已拍板差异（2026-10-27 蓝图决策）：
- 蜂鸣器/按键/LED 引脚以整体大文件为准（决策#3），本板实测替代值见文内注释；
- PWM 频率整体 25kHz vs 单独 1kHz 待上板实测定，当前取整体值 25000（蓝图第九节待核）。
"""

# =============================================================
# 〇·甲、手头三个陀螺仪（MPU6050）标度系数实测记录表
# -------------------------------------------------------------
# 注意：不同硬件底盘对应不同的 MPU6050 芯片个体误差与安装方向，切勿混用：
#   1. 【1号陀螺仪 — 四驱麦轮 / AT8236 主板】 -> 对应 calib.json
#      - calib.json 主写入系数        : 0.998   (mpu_upside_down = False)
#      - 同文件单次 90°/双向校准明细   : 1.0134  (cw=1.0129, ccw=1.0128, ols=1.0137)
#      - pid/ 早期 5 轮大样本历史记录  : 1.0154
#   2. 【2号陀螺仪 — 两轮差速 AT8236 底盘】   -> 对应 calib_diff.json
#      - 2026-11-26 3 轮双向实测均值  : 1.0091  (mpu_upside_down = True 倒置贴装)
#      - 轮次明细: [1.006, 1.0109, 1.0103], ols=1.0071, ccw=1.0065, cw=1.0116
#   3. 【3号陀螺仪 — 迷宫双轮 DRV8837 扩展板】 -> 对应 maze_calib.json
#      - 当前默认出厂占位值            : 1.0     (mpu_upside_down = False 正放)
#      - 待实测标定：请用 calib_gyro_maze.py 或陀螺仪校准积木实测后写入 maze_calib.json
# =============================================================
GYRO_SCALE_MECANUM = 0.998
GYRO_SCALE_SKID = 1.0
GYRO_SCALE_DIFF_2WD = 1.0091
GYRO_SCALE_MAZE_DRV8837 = 1.0

# =============================================================
# 〇·乙、当前各车型 I2C 端口、GPIO 引脚与从机地址标定汇总
# -------------------------------------------------------------
# 【AT8236 编码电机主板 (mecanum / skid / diff)】
#   - I2C0 主总线: SDA = GPIO 20, SCL = GPIO 19, freq = 400kHz (支持 19/20 正反插自适应探测)
#       * MPU6050 六轴陀螺仪  : 0x68
#       * SSD1306 OLED 显示屏 : 0x3C
#       * TCS34725 颜色传感器 : 0x29  (⚠️ 与未改址的 TOF050C 默认地址 0x29 相同！)
#   - I2C1 扩展总线: 外接 TOF050C 若挂在同一总线必须先改址 (如 0x30)，或另选空闲引脚独立 I2C1
#
# 【DRV8837 迷宫双轮扩展板 (diff + drv8837 / MazeCar)】
#   - I2C0 (MPU 专用总线): SCL = GPIO 1, SDA = GPIO 2, freq = 400kHz
#       * MPU6050 六轴陀螺仪  : 0x68  (⚠️ 与 AT8236 的 DM1=IO1/IO2 重叠，不可混开)
#   - I2C1 (TOF 专用总线): SCL = GPIO 8, SDA = GPIO 9, freq = 400kHz
#       * TOF050C (VL6180X)   : 0x29  (可动态改址为 0x30/0x31; ⚠️ 与 AT8236 的 M2_IN1=8 / M2_ENC_B=9 重叠)
# =============================================================

# =============================================================
# 〇、网格地图建模与全图自主导航物理参数 (实测基准)
# =============================================================
# 1. 传感器前探臂长 (底盘旋转几何中心到车头五路寻迹模块探头排的直线物理距离)
SENSOR_ARM_LENGTH_CM = 10.8          # cm
SENSOR_ARM_LENGTH_MM = 108.0         # mm (对应底层 TICKS_PER_MM 换算)

# 2. 预留待实地测量的网格与局部地形尺寸常量 (先填入估算默认值)
GRID_STD_DIST_CM = 50.0              # 标准网格间距 (50cm，实际地图贴线存在 ±4cm 制造公差)
GRID_STD_DIST_MM = 500.0             # mm

TIAN_HALF_SIZE_CM = 12.5             # (3,2) 田字格中心十字到外边框的距离 (实测 125mm)
TIAN_HALF_SIZE_MM = 125.0            # mm

SQUARE_BOX_SIZE_CM = 37.0            # (2,1) 空心方框总边长 (实测 370mm)
SQUARE_BOX_SIZE_MM = 370.0           # mm

ZIGZAG_STEP_WIDTH_CM = 14.0          # (4,1)/(4,2) 阶梯折线向右凸出的宽度
ZIGZAG_STEP_WIDTH_MM = 140.0         # mm

BOTTOM_GAP_WIDTH_CM = 18.0           # 底部 (3,3) 与 (4,3) 之间白色断路空白区宽度 (实测 180mm)
BOTTOM_GAP_WIDTH_MM = 180.0          # mm

# 3. 导航盲区屏蔽与定位宽窗口配置 (厘米与毫米对齐)
NAV_BLIND_DIST_CM = 38.0             # 离开节点后的标准绝对盲区屏蔽距离 (38cm)
NAV_BLIND_DIST_MM = 380.0            # mm
NAV_TIAN_BLIND_DIST_CM = 43.0        # 进入 (3,2) 田字格收紧的盲区屏蔽距离 (43cm，避开38cm外框)
NAV_TIAN_BLIND_DIST_MM = 430.0       # mm
NAV_PASS_CROSS_BLIND_CM = 15.0       # 直行穿过路口或出框的防重触发屏蔽盲区 (15cm)
NAV_PASS_CROSS_BLIND_MM = 150.0      # mm
NAV_WINDOW_MAX_CM = 58.0             # 宽窗口上限 (58cm)
NAV_WINDOW_MAX_MM = 580.0            # mm
NAV_LOST_PROTECT_CM = 62.0           # 防丢星强制对齐超距阈值 (62cm)
NAV_LOST_PROTECT_MM = 620.0          # mm

# 4. 横线检测严格对称掩码与容错门槛
CROSS_LINE_MASK_REQ = 0b10001        # 必须检查 S1(最左) 与 S5(最右)
CROSS_LINE_MASK_VAL = 0b10001        # S1 与 S5 必须同时为 1 (压黑电平为 1)
CROSS_MIN_BLACK_HITS = 4             # 压黑探头数至少 >= 4

# =============================================================
# 一、电机引脚（M1~M4 + MD1/MD2，PWM+DIR 接法，2026-10-26 上板实测确认）
#     IN1=PWM(速度占空比), IN2=DIR(高=正转/低=反转)
# =============================================================
M1_IN1, M1_IN2, M1_ENC_A, M1_ENC_B = 10, 11, 12, 13
M2_IN1, M2_IN2, M2_ENC_A, M2_ENC_B = 8, 3, 46, 9
M3_IN1, M3_IN2, M3_ENC_A, M3_ENC_B = 15, 16, 17, 18
M4_IN1, M4_IN2, M4_ENC_A, M4_ENC_B = 4, 5, 6, 7
DM1_IN1, DM1_IN2 = 1, 2
DM2_IN1, DM2_IN2 = 42, 41

# 按电机编号(1~4)索引的引脚映射（供旧模块 motor.py 循环初始化，别名兼容）
M1_PWM, M1_DIR = M1_IN1, M1_IN2
M2_PWM, M2_DIR = M2_IN1, M2_IN2
M3_PWM, M3_DIR = M3_IN1, M3_IN2
M4_PWM, M4_DIR = M4_IN1, M4_IN2
PWM_PINS   = {1: M1_PWM,   2: M2_PWM,   3: M3_PWM,   4: M4_PWM}
DIR_PINS   = {1: M1_DIR,   2: M2_DIR,   3: M3_DIR,   4: M4_DIR}
ENC_A_PINS = {1: M1_ENC_A, 2: M2_ENC_A, 3: M3_ENC_A, 4: M4_ENC_A}
ENC_B_PINS = {1: M1_ENC_B, 2: M2_ENC_B, 3: M3_ENC_B, 4: M4_ENC_B}

# ESP32-S3 共有 8 个 LEDC PWM 通道。当前四轮麦克纳姆轮底盘启用 M1/M2/M3/M4 各 2 通道 (4×2=8 通道全满)
ENCODER_MOTOR_PWM = (1, 2, 3, 4)

# =============================================================
# 二、其他外设引脚
# =============================================================
# 以整体大文件为准（蓝图决策#3）：RMT 蜂鸣器 + 普通 LED + 三 GPIO 按键
BUZZER_PIN, LED_PIN = 14, None  # 蜂鸣器 GPIO 14，无普通 LED
# 按键引脚映射：
#   - AT8236 标准底盘默认 3 键：KEY1=IO35, KEY2=IO36, KEY3=IO37（IO38/IO39 用于五路灰度 S3/S5）
#   - 迷宫双轮扩展板 (MazeCar / DRV8837) 完整 5 键：KEY1=IO35, KEY2=IO36, KEY3=IO37, KEY4=IO38, KEY5=IO39
KEY1_PIN, KEY2_PIN, KEY3_PIN = 35, 36, 37
KEY4_PIN, KEY5_PIN = 38, 39
KEY_PINS = (KEY1_PIN, KEY2_PIN, KEY3_PIN)
MAZE_KEY_PINS = (KEY1_PIN, KEY2_PIN, KEY3_PIN, KEY4_PIN, KEY5_PIN)
# AT8236 主板 MPU6050 / OLED / TCS34725 共用 I2C0 (SDA=GPIO20, SCL=GPIO19，400kHz)
I2C_SDA_PIN, I2C_SCL_PIN = 20, 19
# 五路数字量灰度寻迹信号线 (HJ-XJ5: S1=21, S2=47, S3=38, S4=45, S5=39)
LINE_DIGITAL_PINS = (21, 47, 38, 45, 39)
LINE_SENS_PINS = LINE_DIGITAL_PINS   # 别名兼容

PWM_FREQ = 25000   # PWM 频率 Hz（整体大文件值；单独版曾用 1kHz，待上板实测定，见蓝图第九节）
# 2026-10-28 速度刻度 0~255 → 0~1000（步进 0.39% → 0.10%，低速区更细腻）。
# 硬件上限（别超过它）：LEDC 时钟 80MHz，25kHz 时 80e6/25e3 = 3200 个时间片，
# MicroPython 取 11 bit（2048 级）→ 0~1000 正好把硬件级数用满；再往上（如 4095）
# 只是数字变长、实际 duty 仍被量化回 2048 级。若要真更细，得把 PWM_FREQ 降到 10kHz
# （8000 时间片 → 12 bit），代价是可能听到啸叫。
# motor_mixin 里所有"255 时代"的常量都用 _s() 换算，改这个值不用改业务代码。
PWM_RES = 1000
SPEED_MAX = PWM_RES     # 速度/PWM 全域（0~SPEED_MAX），全工程唯一刻度
# 把"255 刻度时代"的常量换到当前刻度：新值 = scale(旧值)
SPEED_SCALE = SPEED_MAX / 255.0


def scale(v):
    """0~255 刻度的常量 → 当前刻度（只用于输出侧：PWM/速度、以及“度/tick → PWM”的增益）。

    编码器 tick、角度、百分比、时间这些输入侧的量不要套 scale()。
    例：BALANCE_KP = scale(2.5)、SPEED_SYNC_KP = scale(8.0)
    """
    return v * SPEED_SCALE

# =============================================================
# 三、电机基础参数
# =============================================================
# 电机方向修正系数（根据 4WD 实测校准结果：M1=1, M2=-1, M3=-1, M4=1，全轮向前旋转）
# 注意：2026-11 机械物理调换 M3/M4：M3 安装在左前 LF (dir=-1)，M4 安装在右前 RF (dir=1)
MOTOR_DIR = {1: 1, 2: -1, 3: -1, 4: 1}
# 编码器反相修正（实测 4 轮向前旋转读数均为正增量，无需反相）
ENCODER_INVERT = {1: 1, 2: 1, 3: 1, 4: 1}
# 编码器每圈脉冲数：13 PPR × 20.4 减速比 × 4 倍频 = 1060.8 ticks/圈
ENC_PPR = 13
ENC_RATIO = 20.4
TICKS_PER_REV = 1060.8  # 理论 1060.8 ticks/圈 (硬件 PCNT 4倍频解码)

# =============================================================
# 四、MPU6050 姿态传感器参数（对齐原 C++ MPU6050_light.h）
# =============================================================
I2C_FREQ = 400000  # Hz，MPU6050 支持 400kHz Fast Mode（I2C 引脚见第二节）
MPU6050_ADDR = 0x68
MPU6050_REG_SMPLRT_DIV   = 0x19
MPU6050_REG_CONFIG       = 0x1A
MPU6050_REG_GYRO_CONFIG  = 0x1B
MPU6050_REG_ACCEL_CONFIG = 0x1C
MPU6050_REG_PWR_MGMT_1   = 0x6B
MPU6050_REG_ACCEL_OUT    = 0x3B  # 连续读 14 字节：ax,ay,az,temp,gx,gy,gz
MPU6050_GYRO_LSB   = (131.0, 65.5, 32.8, 16.4)          # bit/(deg/s)
MPU6050_ACCEL_LSB  = (16384.0, 8192.0, 4096.0, 2048.0) # bit/g
MPU6050_CFG_REG_VAL = (0x00, 0x08, 0x10, 0x18)
MPU6050_RAD_2_DEG         = 57.29578
MPU6050_CALIB_NB          = 500
MPU6050_TEMP_LSB_2_DEG    = 340.0
MPU6050_TEMP_LSB_OFFSET   = 12412.0
MPU6050_DEFAULT_GYRO_COEFF = 0.98
MPU6050_DEFAULT_GYRO_CFG   = 1
MPU6050_DEFAULT_ACCEL_CFG   = 0
MPU6050_UPSIDE_DOWN = False  # 2026-10-27 当前硬件正放（平放 acc_z≈+1g），由用户同步修正（原 True 倒装）

# MPU6050 安装方向适配（轴映射/符号，单独版增强驱动使用；整体内联驱动不使用但保留）
MPU6050_AXIS_MAP  = (0, 1, 2)
MPU6050_AXIS_SIGN = (1, 1, 1)  # 2026-10-27 正放修正（原 (1,1,-1) 倒装）
MPU6050_GYRO_SIGN = (1, 1, 1)

# =============================================================
# 五、巡线传感器配置（五路数字量灰度传感器模块，HJ-XJ5）
# =============================================================
LINE_SENSOR_COUNT = 5

# 五路数字灰度寻迹信号引脚（S1~S5 物理映射）
#   S1 (左外, L2) = GPIO 21
#   S2 (左内, L1) = GPIO 47
#   S3 (居中, M ) = GPIO 38
#   S4 (右内, R1) = GPIO 45
#   S5 (右外, R2) = GPIO 39
LINE_DIGITAL_PINS = (21, 47, 38, 45, 39)
LINE_SENS_PINS = LINE_DIGITAL_PINS   # 别名兼容

# 数字电平有效极性（根据 HJ-XJ5 模块手册：感应到黑线输出高电平 1，感应到白底输出低电平 0）
LINE_ACTIVE_LEVEL = 1      # 压在黑线上 = 1 (HIGH)；白底/地面 = 0 (LOW)

# 左右方向极性翻转（S1为左外、S5为右外，正向安装设为 False）
LINE_INVERT_DIR = False

# 探头实际物理间距 (毫米，源自 HJ-XJ5 模块图纸：28mm - 15mm - 15mm - 28mm)
LINE_PROBE_POS_MM = (-43.0, -15.0, 0.0, 15.0, 43.0)

LINE_ERROR_SIGN = 1        # 误差极性翻转开关
LINE_LOST_EXTREME = 2.0
LINE_LEFT_MOTOR = 1
LINE_RIGHT_MOTOR = 2

# =============================================================
# 六、事件与模式枚举（整体大文件，模块间共享）
# =============================================================
EVENT_NONE = 0
EVENT_CLICK = 1
EVENT_DOUBLE_CLICK = 2
EVENT_LONG_PRESS_START = 3
EVENT_LONG_PRESSING = 4
EVENT_LONG_PRESS_END = 5

MODE_SINGLE = 'single'
MODE_ENCODER_BALANCE = 'encoder'
MODE_IMU_BALANCE = 'imu'
MODE_ROTATE = 'rotate'
MODE_ORBIT = 'orbit'
MODE_S_PATH = 'spath'
MODE_SINE_WAVE = 'sine'
MODE_V_OMEGA = 'vomega'
MODE_GOTO = 'goto'
MODE_MEC_RUN = 'mec_run'
MODE_MEC_DRIVE = 'mec_drive'
MODE_MEC_NAV = 'mec_nav'
MODE_MEC_LINE = 'mec_line'
MODE_MEC_CONT = 'mec_cont'
MODE_MEC_ORBIT = 'mec_orbit'
MODE_MEC_SPIRAL = 'mec_spiral'
MODE_MEC_INFINITY = 'mec_infinity'
MODE_MEC_FIELD = 'mec_field'

# =============================================================
# 七、人机交互外设参数（按键 / LED / RGB / 蜂鸣器）
# =============================================================
# 按键：三 GPIO 数字输入，上拉，按下接 GND=0（整体大文件状态机；消抖/双击/长按参数见第十二节）
KEY_ACTIVE_LEVEL = 0

# LED：普通 LED（整体大文件 LED_PIN=38）；本板实测无普通 LED，唯一可编程灯为 GPIO48 WS2812
LED1_PIN = LED_PIN          # 板载 LED（整体大文件引脚）
LED2_PIN = 4                # TODO: 占位，外部 LED，待硬件确认
LED_PINS = (LED1_PIN, LED2_PIN)
LED_ON_LEVEL = 1

# RGB 灯（板载 WS2812 NeoPixel 单总线 = GPIO 48，已从寻迹释放回归状态灯）
RGB_PIN = 48
RGB_COUNT = 1
RGB_MAX_BRIGHTNESS = 255

# 蜂鸣器（整体大文件 BUZZER_PIN=14；本板实测为 45，见第二节注释）
BUZZER_PASSIVE = True
BUZZER_DEFAULT_FREQ = 4000
BUZZER_DUTY = 512

# =============================================================
# 八、电机闭环 PID 默认系数（对齐原 C++ _motorKp/Ki/Kd；对应单独文件/config.py 第七节）
# -------------------------------------------------------------
# 索引 0 未用，1~4 = M1~M4，5~6 = DM1~DM2（无编码器，系数为 0）
# 现场实调后改这里即可，不散落在业务代码里。
# 单位：本表仍是"255 刻度"下的增益，motor_mixin.setMotorPID() 会乘 SPEED_MAX/255 换算，
# 所以这里填的数沿用原来的手感（1.0 还是原来那个 1.0）。
# =============================================================
MOTOR_PID_KP = 1.0
MOTOR_PID_KI = 0.02
MOTOR_PID_KD = 0.4

# 最小启动速度（0~SPEED_MAX 刻度），低于此值电机无法克服静摩擦
# 2026-10-28 随刻度换算：原 30.0/255 = 11.8% → 118/1000（同一物理占空比）
MIN_START_SPEED = 118.0

# 多电机速度同步 Kp（差速/麦轮时左右轮速度差闭环）
SPEED_SYNC_KP = 8.0

# =============================================================
# 九、双轮差速底盘参数（对应单独文件/config.py 第八节）
# -------------------------------------------------------------
# wheelTrack: 左右轮中心距 (mm)
# wheelCircumference: 轮子周长 (mm)，按实物轮径改
# =============================================================
WHEEL_TRACK = 174.0
WHEEL_CIRCUMFERENCE = 154.0  # 真实物理直尺接地测量值：154.0mm (轮径 49.0mm)
TICKS_PER_MM = float(TICKS_PER_REV) / float(WHEEL_CIRCUMFERENCE)  # 1060.8 / 154.0 ≈ 6.8883 tick/mm (硬件PCNT 4倍频基准)



# IMU 平衡（直行纠偏）默认 PID
BALANCE_KP = 2.5
BALANCE_KI = 0.02
BALANCE_KD = 0.35

# 旋转到位死区（度）：|目标角度 - 当前角度| < 此值即判定到位
ROTATE_DEADZONE = 2.0

# 默认左/右电机编号（两轮差速）
# 2026-11 实物调换：M3 为左前轮，M4 为右前轮
CHASSIS_LEFT_MOTOR = 3
CHASSIS_RIGHT_MOTOR = 4

# =============================================================
# 十、麦轮（Mecanum）参数（对应单独文件/config.py 第九节）
# -------------------------------------------------------------
# lf/rf/lr/rr: 四轮编号（左前/右前/左后/右后）
# track: 左右轮中心距 (mm)；base: 前后轮中心距 (mm)
# circumference: 轮子周长 (mm)；K: (track + base) / 2，运动学换算常数
# =============================================================
MECANUM_LF_MOTOR = 3   # 左前 (M3，物理调换至左前，方向系数 -1)
MECANUM_RF_MOTOR = 4   # 右前 (M4，物理调换至右前，方向系数 1)
MECANUM_LR_MOTOR = 2   # 左后 (M2，方向系数 -1)
MECANUM_RR_MOTOR = 1   # 右后 (M1，方向系数 1)
MECANUM_TRACK = 174.0  # 左右轮距 174.0mm
MECANUM_BASE = 144.5   # 前后轴距 144.5mm
MECANUM_CIRCUMFERENCE = 154.0  # 真实物理轮子接地有效周长 154.0mm
MECANUM_K = 159.25     # (track + base) / 2 = (174.0 + 144.5) / 2 = 159.25mm

# =============================================================
# 十一、五路 ADC 巡线传感器（TCRT5000 直连 ADC；对应单独文件/config.py 第十节）
# -------------------------------------------------------------
# 与第五节 I2C 巡线模块二选一：
#   - I2C 模块：板载 MCU 做阈值比较，ESP32 只读结果（当前主用）
#   - ADC 直连：5 路 TCRT5000 直接接 ESP32 ADC1（成本更低）
# 注意：ADC 必须用 ADC1（GPIO1~10），ADC2 在 WiFi 开启时不可用。
# 注：整体大文件默认 LINE_SENS_PINS=(47,48,45,0,39) 含非 ADC1 引脚，上板以 LINE_ADC_PINS 为准。
# =============================================================
LINE_ADC_PINS = (1, 2, 3, 4, 7)   # 按实际接线改（必须全部 ADC1 通道）
LINE_ADC_COUNT = len(LINE_ADC_PINS)

# True = 巡黑线（反射小 = 压线）；False = 巡白线
LINE_IS_BLACK = True

# 滤波方式：0=无  1=滑动均值(窗5)  2=中值(窗5)  3=EMA
LINE_FILTER_TYPE = 1
LINE_FILTER_WINDOW = 5

# 灵敏度 1~10：压线阈值 = sensitivity * 100（0~1000 标度）
LINE_SENSITIVITY = 5

# =============================================================
# 十二、按键事件状态机参数（ADC 分压三按键 / GPIO 数字按键通用；对应单独文件/config.py 第十一节）
# -------------------------------------------------------------
# 与第二节 KEY_PINS 配合使用。
# =============================================================
# 消抖时间 (ms)：连续读到稳定状态超过此值才认为按下/松开
KEY_DEBOUNCE_MS = 80

# 双击判定窗口 (ms)：两次点击间隔 < 此值即判定为双击
KEY_DOUBLE_CLICK_MS = 400

# 长按判定阈值 (ms)：按住超过此值触发 LONG_PRESS_START
KEY_LONG_PRESS_MS = 1000

# ADC 滑动滤波窗口（ADC 分压按键方案用，GPIO 方案忽略）
KEY_FILTER_WINDOW = 10

# =============================================================
# 十三、底盘标准运动速度常量（0~1000 标度，平稳标准档 210~250）
# =============================================================
CONFIG_STRAIGHT_SPEED = 230         # 直行/倒车巡航 PWM 速度 (23% 平稳标准档)
CONFIG_STRAFE_SPEED = 250           # 横向平移巡航 PWM 速度 (25% 平稳标准档)
CONFIG_DIAG_SPEED = 220             # 斜向平移巡航 PWM 速度 (22% 平稳标准档)
CONFIG_SPIN_SPEED = 210             # 原地旋转巡航 PWM 速度 (21% 平稳标准档)
CONFIG_MIN_RUN_SPEED = 160          # 四轮最小启动/爬行防失速阈值 (靠站减速底线)
CONFIG_TURN_TOLERANCE_DEG = 1.2     # 旋转定位容差死区 (度)

# 左右横移前后跑偏精准对冲系数 (根据 420 速度实测后退 2.0cm/4.8cm 精密拟合真值)
CONFIG_STRAFE_COMP_LEFT = 0.014       # 左横移对冲 (1.4% 微反接分力，消除 2.0cm 后退过冲)
CONFIG_STRAFE_COMP_RIGHT = 0.004      # 右横移对冲 (0.4% 微反接分力，消除 4.8cm 后退过冲)

# 直行/倒车纯侧向微平移对冲系数 (消解地面横向微坡度与轴荷不对称导致的直行侧向滑移)
CONFIG_FORWARD_LATERAL_TRIM = 0.000   # 前进直行侧向对冲 (当前前进跑偏已在1cm内，无需对冲)
CONFIG_REVERSE_LATERAL_TRIM = 0.015   # 倒车直行侧向对冲 (1.5% 左向对冲，精准抵消 3.7cm/250cm 偏右滑移)

# 麦克纳姆轮横移物理接地距离补偿参数 (实测 100mm/200mm 仿射拟合真值)
# 45°辊子侧向接地效率: 100mm 达成 81.0mm, 200mm 达成 167.5mm, 左右对称度 > 98%
# 地面实走距离公式: Y_real = 0.865 * X_wheel - 5.5mm
# 反求轮子指令转动: X_cmd = CONFIG_STRAFE_SCALE_M * D_target + CONFIG_STRAFE_SCALE_C
CONFIG_STRAFE_SCALE_M = 1.156       # 侧向对地传动损耗斜率放大系数 (1 / 0.865)
CONFIG_STRAFE_SCALE_C = 6.36        # 启动静摩擦与缓停区间脉冲补偿常数 (mm)

# =============================================================
# 十四、麦轮全向寻迹参数（路线 B：横移流/大师流，移植自原作者 ESP32S3Robot_mecanum）
# =============================================================
# 流派选择：
#   - 'strafe'    : 纯横移流（车头由陀螺仪锁死绝不旋转，100% 依赖左右横向平移贴线）
#   - 'master'    : 大师流（70% 横移平移 + 50% 差速旋转结合，过弯更灵动）
#   - 'imitation' : 模仿流（纯差速旋转纠偏）
MEC_LINE_STYLE = 'master'

# 巡航与软启动速度 (0~1000 标度，降速以保证麦轮侧向剪切抓地力)
MEC_LINE_CRUISE_SPEED = 90        # 巡航目标 PWM (适度慢速，给横移贴线预留充分抓地力)
MEC_LINE_START_SPEED = 65         # 起步初速度 (软启动初始 PWM)
MEC_LINE_MIN_SPEED = 50           # 大偏离/急弯底线速度 (防电机死区)
MEC_LINE_RAMP_STEP = 1.0          # 软启动每控制周期 (15ms) 递增 PWM 步进

# 横向纠偏 (Vy) PID 参数 (强力横向剪切驱动，克服 45° 麦轮辊子地面静摩擦)
MEC_LINE_STRAFE_KP = 220.0        # 横向平移比例增益 (偏差 1.0 时产生 220 PWM 强力平移)
MEC_LINE_STRAFE_KD = 45.0         # 横向平移微分阻尼增益 (抑制横向摆动过冲)
MEC_LINE_MAX_STRAFE = 250.0       # 最大横移速度限幅 PWM (对齐 square.py 实测有效平移值 250)
MEC_LINE_DEADBAND = 0.04          # 中心微死区 (|Error| < 此值视为完全对准，Vy=0)

# MPU6050 航向角闭环纠偏参数
MEC_LINE_USE_IMU = True           # 是否启用 IMU 辅助抗扭
MEC_LINE_YAW_KP = 3.5             # 航向偏航修正系数
MEC_LINE_MAX_ROT_CORR = 80.0      # 最大航向修正扭矩限幅 PWM

# 安全与终点规则
MEC_LINE_LOST_TIMEOUT_MS = 2500   # 连续全白脱线保护超时 (毫秒)
MEC_LINE_MAX_RUN_TIME_S = 60      # 单次运行最大安全上限 (秒)
MEC_LINE_STOP_ON_FINISH = True    # 遇终点横线 (4路以上压黑) 是否自动靠站停机

# 最小起步死区补偿 (使用 calib.json 中实测的 min_run_per_motor: M1=90, M2=60, M3=60, M4=60)
MEC_LINE_DEADZONE_COMP = True     # 是否启用单轮最小起步死区跨越补偿 (杜绝低转速单轮停转卡滞)
MEC_LINE_DEADZONE_MIN_CMD = 12    # 忽略的微小抖动阈值 (低于此值视作完全停转 0)

# =============================================================
# 十五、方案 A：智能弯道识别与稳态保偏寻迹参数 (双跳动判弯 + 稳态划弧 + 单边制动)
# =============================================================
MATURE_CRUISE_SPEED = 175         # 直道巡航基准速度 (0~1000 标度，平稳标准档 175)
MATURE_TURN_BASE_SPEED = 0        # 弯道内轮速度 (极限深弯停转抱闸 0，作为转向支点)
MATURE_MAX_TURN_DIFF = 240        # 最大转向差速力矩

# 智能弯道模式检测状态机参数 (根据 S3 与 S2/S4 来回跳动频率自动判定弯道)
MATURE_CURVE_TRIGGER_COUNT = 2    # 同侧连续跳动进弯阈值 (达到 2 次判定进入弯道模式)
MATURE_CURVE_WINDOW_MS = 450      # 跳动检测滑动时间窗口 (毫秒)
MATURE_CURVE_EXIT_HOLD_MS = 180   # S3 持续稳定居中出弯判定时长 (毫秒，超过此时间确认回归直道)
MATURE_CURVE_HOLD_INNER = 95      # 弯道模式下 S3 居中时的内轮稳态保弯速度 (PWM，契合圆弧向心力矩)
MATURE_CURVE_HOLD_OUTER = 185     # 弯道模式下 S3 居中时的外轮稳态保弯速度 (PWM，杜绝向外甩动)
MATURE_CURVE_PIVOT_OUTER = 210    # C弯/急弯外侧推进速度 (PWM，低前冲高自转)
MATURE_CURVE_PIVOT_INNER = -60    # C弯/急弯内侧微反转速度 (PWM，抵消麦轮前滑，实现极小半径原地抱转迎线)
MATURE_CURVE_SHARP_OUTER = MATURE_CURVE_PIVOT_OUTER

# 兼容性占位常量 (外轮加速法中无需使用，保留供外部模块导入兼容)
MATURE_DEADBAND_ERR = 0.06
MATURE_KP_LINEAR = 38.0
MATURE_KP_QUAD = 25.0
MATURE_KD_STEER = 1.2
MATURE_D_EMA_ALPHA = 0.30
MATURE_ERR_ALPHA = 0.35
MATURE_STEER_ALPHA = 0.30
MATURE_INNER_REVERSE_ENABLE = False
MATURE_INNER_REV_MIN_PWM = 0

# 原地 360° 自旋寻线机制 (In-Place 360 Spin Search on Lost Line)
MATURE_SPIN_SEARCH_ENABLE = True     # 是否启用脱线全丢后原地 360° 旋转寻线
MATURE_SPIN_SEARCH_SPEED  = 180      # 原地自转寻线 PWM 速度 (推荐 160~200，平稳匀速防探头漏检)
MATURE_SPIN_CONFIRM_MS    = 60       # 确认全白脱线防抖延时 (毫秒，连续全白达此时间才触发自旋寻线)
MATURE_SPIN_SEARCH_MAX_DEG= 360.0    # 最大原地寻线旋转角度 (度，默认 360.0 整圈)
MATURE_SPIN_SEARCH_TIMEOUT= 3500     # 寻线最大保护超时时间 (毫秒，防陀螺仪未接或漂移死循环)

MATURE_SLEW_RATE_PWM = 25         # 轮速斜率滤波步进 (单步 15ms 变化不超过 25 PWM，平滑过渡且响应灵敏)
MATURE_LOST_TIMEOUT_MS = 2500     # 脱线最大回旋搜索超时 (毫秒)，超时则安全停机
MATURE_MAX_RUN_TIME_S = 60        # 单次运行最大允许安全保护时长 (秒)
MATURE_STOP_ON_FINISH = True      # 遇终点横线是否减速刹停靠站 (True=靠站, False=十字路口直接穿过)

# =============================================================
# 十八、WiFi AP 与手机 Web 控制台配置
# =============================================================
WIFI_AP_SSID = "ESP32S3-Car"      # 板载热点名称 (手机搜索此名称连接)
WIFI_AP_CHANNEL = 6               # WiFi 2.4G 信道
WIFI_WEB_PORT = 80                # HTTP 服务端口 (默认 80)
WIFI_AUTO_START = True            # 开机是否自动拉起 WiFi 手机控制台

# =============================================================
# 十九、四轮编码器底层同步闭环与高速自适应纠偏 (方案2: 4-Wheel Speed & Position Sync)
# -------------------------------------------------------------
# 解决 800 极速及长距离下由于电机物理离散度、走线压降引起的左右轮动力不均及走偏问题
# =============================================================
SYNC_KP = 1.0              # 左右轮累积脉冲同步 P 增益 (ticks -> PWM)
SYNC_KI = 0.03             # 左右轮累积脉冲同步 I 增益 (消除持续硬件电机推力不均)
SYNC_KD = 0.15             # 左右轮差分速度同步 D 增益
SYNC_MAX_CORR_RATIO = 0.35 # 左右同步纠偏最大占空比比例 (例: 800 * 0.35 = 280 PWM 充裕调整空间)

DIAG_SYNC_KP = 0.6         # 麦轮对角剪切力平衡 P 增益 (消除麦轮高速侧滑合力)
DIAG_SYNC_MAX_RATIO = 0.20 # 对角剪切平衡最大比例 (例: 800 * 0.20 = 160 PWM)

# 陀螺仪自适应高速纠偏动态限幅比例 (解除 35 硬编码，提供随速度扩容的控制权威)
YAW_ADAPTIVE_RATIO = 0.25  # 陀螺仪纠偏最大可调用速度的 25% (800 时为 200 PWM)
YAW_MIN_LIMIT = 40.0       # 最低纠偏保底限幅

# =============================================================
# 十一、车型与差速驱动（2WD / 4WD 麦轮 / DRV8837 迷宫扩展板多构型支持）
# =============================================================
CAR_KIND = 'mecanum'              # 'mecanum' = 四轮麦轮 | 'skid' = 四轮普通 | 'diff' = 两轮差速
MECANUM_CALIB_FILE = 'calib.json'
SKID_CALIB_FILE = 'calib_skid.json'   # 四轮普通底盘标定
DIFF_CALIB_FILE = 'calib_diff.json'   # 两轮差速 AT8236 底盘标定
MAZE_CALIB_FILE = 'maze_calib.json'   # 两轮迷宫 DRV8837 扩展板标定
COLOR_CALIB_FILE = 'color_calib.json' # TCS34725 颜色白平衡标定

# ---- 两轮差速车型预设参数 (AT8236 编码器板) ----
DIFF_LEFT_MOTOR = 2               # 左轮默认电机编号 (M2)
DIFF_RIGHT_MOTOR = 1              # 右轮默认电机编号 (M1)
DIFF_MOTOR_DIR = {1: 1, 2: -1}    # 正向系数 (右轮M1=1, 左轮M2=-1)
DIFF_ENCODER_INVERT = {1: -1, 2: -1}
DIFF_WHEEL_CIRCUMFERENCE = 300.0  # mm/圈
DIFF_TICKS_PER_REV = 680          # ticks/圈 (520电机 425RPM 11PPR × 4倍频 × ~15.4减速比)
DIFF_WHEEL_TRACK = 160.0          # 轮距 (mm)

# ---- 四轮普通驱动车型预设参数 (AT8236 编码器板) ----
SKID_LF_MOTOR = 3
SKID_RF_MOTOR = 4
SKID_LR_MOTOR = 2
SKID_RR_MOTOR = 1
SKID_WHEEL_CIRCUMFERENCE = 154.0
SKID_TICKS_PER_REV = 1060.8
SKID_WHEEL_TRACK = 174.0
SKID_WHEEL_BASE = 144.5

# ---- 迷宫双轮扩展板预设参数 (DRV8837 无编码器 + TOF050C + 圆形 WS2812B) ----
DRV8837_LEFT_IN1 = 5
DRV8837_LEFT_IN2 = 6
DRV8837_LEFT_DIR = -1
DRV8837_RIGHT_IN1 = 16
DRV8837_RIGHT_IN2 = 17
DRV8837_RIGHT_DIR = 1
DRV8837_MPU_I2C_ID = 0
DRV8837_MPU_SDA = 2
DRV8837_MPU_SCL = 1
DRV8837_TOF_I2C_ID = 1
DRV8837_TOF_SDA = 9
DRV8837_TOF_SCL = 8
DRV8837_TOF_ADDR = 0x29
DRV8837_RING_PIN = 21
DRV8837_RING_LEDS = 16
DRV8837_WHEEL_CIRCUMFERENCE = 200.0
DRV8837_WHEEL_TRACK = 120.0

