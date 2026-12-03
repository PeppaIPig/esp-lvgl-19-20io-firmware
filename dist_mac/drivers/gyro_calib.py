# -*- coding: utf-8 -*-
"""
gyro_calib.py —— MPU6050 陀螺仪比例系数多轮双向离线校准 Mixin (沿用迷宫标定策略)
================================================================================
兼容：
  - DRV8837 迷宫双轮扩展板（默认确认键 KEY4=IO38、取消键 KEY5=IO39）
  - AT8236 底盘 (四轮麦轮 / 四轮普通 / 双轮差速，确认键 KEY1=IO35、取消键 KEY3=IO37)
核心特性（完全对齐 calib_gyro_maze.py）：
  1. 支持全矩阵 (±90°, ±180°, ±360°) 与快速整圈 (±360°) 双向采集；
  2. 粗转预留 15° 先 11 短刹车消惯性、再 00 coast 断电松轮，方便人工轻推贴尺对齐；
  3. 累计存档历史多轮数据到 `<prefix>_gyro_runs.json`（如 maze_gyro_runs.json），支持按轮交互续测或 `s` 提前保存退出；
  4. 采用最小二乘 OLS 拟合 (`sum(t*m) / sum(m*m)`) 保留 6 位小数写入目标标定 JSON（含 rounds/points/symmetry_pct）。
"""

import time
import json
import sys

try:
    from machine import Pin
    _HAS_MACHINE = True
except ImportError:
    Pin = None
    _HAS_MACHINE = False

try:
    import uselect
    _HAS_SELECT = True
except ImportError:
    _HAS_SELECT = False

from _utils import _now, _elapsed

_FULL_STEPS = (
    ("+90° (逆时针左转 1/4 圈)",   90.0, "CCW", "左转 90°（可贴紧直角尺/墙壁）"),
    ("-90° (顺时针右转 1/4 圈)",  -90.0, "CW",  "右转 90°（可贴紧直角尺/墙壁）"),
    ("+180° (逆时针左转半圈)",     180.0, "CCW", "逆时针掉头半圈，反面贴平基准边"),
    ("-180° (顺时针右转半圈)",    -180.0, "CW",  "顺时针掉头半圈，反面贴平基准边"),
    ("+360° (逆时针左转一整圈)",   360.0, "CCW", "逆时针转满整圈，重新贴回基准边"),
    ("-360° (顺时针右转一整圈)",  -360.0, "CW",  "顺时针转满整圈，重新贴回基准边"),
)

_QUICK_STEPS = (
    ("+360° (逆时针左转一整圈)",   360.0, "CCW", "逆时针转满整圈，重新贴回基准边"),
    ("-360° (顺时针右转一整圈)",  -360.0, "CW",  "顺时针转满整圈，重新贴回基准边"),
)


def _archive_file_for(calib_file):
    """根据目标标定 JSON 名称生成对应的多轮历史数据集文件名。"""
    name = str(calib_file or "calib.json")
    if name == "maze_calib.json":
        return "maze_gyro_runs.json"
    if name.endswith(".json"):
        base = name[:-5]
        return "%s_gyro_runs.json" % base
    return "%s_gyro_runs.json" % name


def _analyze_gyro_runs(runs):
    """按迷宫标定方式计算 OLS 拟合系数、加权均值系数与 CCW/CW 对称度。"""
    if not runs:
        return None
    all_t, all_m, ccw_f, cw_f = [], [], [], []
    for r in runs:
        steps = r.get("steps", [])
        if "ccw_factor" in r:
            ccw_f.append(float(r["ccw_factor"]))
        if "cw_factor" in r:
            cw_f.append(float(r["cw_factor"]))
        for s in steps:
            all_t.append(abs(float(s["target_deg"])))
            all_m.append(abs(float(s["measured_deg"])))
    if not all_t:
        return None

    sum_xy = sum(t * m for t, m in zip(all_t, all_m))
    sum_xx = sum(m * m for m in all_m)
    ols_factor = sum_xy / sum_xx if sum_xx > 0 else 1.0
    total_t = sum(all_t)
    total_m = sum(all_m)
    weighted_factor = total_t / total_m if total_m > 0 else 1.0
    mean_ccw = (sum(ccw_f) / len(ccw_f)) if ccw_f else weighted_factor
    mean_cw = (sum(cw_f) / len(cw_f)) if cw_f else weighted_factor
    sym = (1.0 - abs(mean_ccw - mean_cw) / weighted_factor) * 100.0 if weighted_factor > 0 else 100.0
    return {
        "round_count": len(runs),
        "total_points": len(all_t),
        "ols_factor": ols_factor,
        "weighted_factor": weighted_factor,
        "mean_ccw": mean_ccw,
        "mean_cw": mean_cw,
        "symmetry_pct": sym,
    }


class _CalibKeyInput(object):
    """支持双按键引脚 (OK / CANCEL) + 串口 Enter/s/q 输入的交互读取器。"""

    def __init__(self, ok_pin=38, cancel_pin=39):
        self.ok_pin_num = ok_pin
        self.cancel_pin_num = cancel_pin
        self._ok = Pin(int(ok_pin), Pin.IN, Pin.PULL_UP) if (_HAS_MACHINE and ok_pin is not None) else None
        self._cancel = Pin(int(cancel_pin), Pin.IN, Pin.PULL_UP) if (_HAS_MACHINE and cancel_pin is not None) else None
        self._poll = None
        if _HAS_SELECT:
            try:
                p = uselect.poll()
                p.register(sys.stdin, uselect.POLLIN)
                self._poll = p
            except Exception:
                self._poll = None

    def is_ok_down(self):
        return self._ok is not None and self._ok.value() == 0

    def is_cancel_down(self):
        return self._cancel is not None and self._cancel.value() == 0

    def is_any_down(self):
        return self.is_ok_down() or self.is_cancel_down()

    def wait_release(self):
        while self.is_any_down():
            time.sleep_ms(20)

    def poll_once(self):
        if self.is_cancel_down():
            self.wait_release()
            return "cancel"
        if self.is_ok_down():
            time.sleep_ms(25)
            if self.is_ok_down():
                self.wait_release()
                return "ok"
        if self._poll is not None:
            try:
                if self._poll.poll(0):
                    line = sys.stdin.readline().strip().lower()
                    if line in ("q", "quit", "exit"):
                        return "cancel"
                    if line in ("s", "save", "done", "stop"):
                        return "save"
                    return "ok"
            except Exception:
                pass
        return None

    def wait_action(self, update_fn=None):
        self.wait_release()
        while True:
            if update_fn is not None:
                update_fn()
            act = self.poll_once()
            if act is not None:
                return act
            time.sleep_ms(10)


class GyroCalibMixin(object):
    """MPU6050 陀螺仪比例系数校准 Mixin (迷宫 OLS 多轮方案)"""

    def setGyroScaleFactor(self, factor, save=False, calib_file=None):
        """设置陀螺仪比例系数，可选写入标定 JSON 文件。"""
        factor = float(factor)
        if factor <= 0:
            raise ValueError("gyro_scale_factor must be positive")
        self.gyro_scale_factor = factor
        if getattr(self, '_maze_car', None) is not None:
            self._maze_car.gyro_scale = factor
        if save:
            target_file = calib_file or getattr(self, 'calib_file', 'calib.json')
            self._patch_calib_json(target_file, {"gyro_scale_factor": round(factor, 6)})
        return self.gyro_scale_factor

    def getGyroScaleFactor(self):
        """获取当前生效的陀螺仪比例系数。"""
        return float(getattr(self, 'gyro_scale_factor', 1.0))

    def calibrateGyroScaleFromAngle(self, target_deg, measured_deg, save=True, calib_file=None):
        """
        根据已知物理旋转角与陀螺仪实测角计算标度系数:
          factor = |target_deg| / |measured_deg| (保留 6 位小数)
        """
        t_deg = abs(float(target_deg))
        m_deg = abs(float(measured_deg))
        if t_deg < 1e-3 or m_deg < 1e-3:
            print("[GyroCalib] 角度无效，跳过系数计算")
            return self.getGyroScaleFactor()
        factor = round(t_deg / m_deg, 6)
        self.setGyroScaleFactor(factor, save=bool(save), calib_file=calib_file)
        print("[GyroCalib] 目标 %.2f° / 实测 %.2f° -> 标度系数 = %.6f" % (t_deg, m_deg, factor))
        return factor

    def _patch_calib_json(self, filename, updates):
        """安全合并更新标定 JSON 中的指定字段，保留其余字段。"""
        data = {}
        try:
            with open(filename, "r") as f:
                loaded = json.loads(f.read())
                if isinstance(loaded, dict):
                    data = loaded
        except Exception:
            data = {}
        data.update(updates)
        try:
            with open(filename, "w") as f:
                f.write(json.dumps(data))
            print("[GyroCalib] 已写入 %s" % filename)
            return True
        except Exception as e:
            print("[GyroCalib] 写入 %s 失败: %s" % (filename, e))
            return False

    def _load_gyro_archive(self, archive_file):
        try:
            with open(archive_file, "r") as f:
                data = json.loads(f.read())
            if isinstance(data, dict) and isinstance(data.get("runs"), list):
                return data
        except Exception:
            pass
        return {"runs": []}

    def _save_gyro_archive(self, archive_file, data):
        try:
            with open(archive_file, "w") as f:
                f.write(json.dumps(data))
            print("[GyroCalib] 已保存历史标定数据集 -> %s" % archive_file)
            return True
        except Exception as e:
            print("[GyroCalib] 保存 %s 失败: %s" % (archive_file, e))
            return False

    def _calib_spin_raw(self, speed_pct, direction_sign):
        """统一底层旋转调用（兼容 2WD/4WD AT8236 与 DRV8837）。"""
        spd = abs(float(speed_pct))
        if getattr(self, 'driver_chip', 'at8236') == 'drv8837':
            if direction_sign > 0:
                self.diffDrive(-spd, spd, closed_loop=False)
            else:
                self.diffDrive(spd, -spd, closed_loop=False)
        elif getattr(self, 'kind', 'mecanum') == 'diff':
            if direction_sign > 0:
                self.diffDrive(-spd, spd, closed_loop=False)
            else:
                self.diffDrive(spd, -spd, closed_loop=False)
        elif getattr(self, 'kind', 'mecanum') == 'skid':
            if direction_sign > 0:
                self.skidDrive(-spd, spd, closed_loop=False)
            else:
                self.skidDrive(spd, -spd, closed_loop=False)
        else:
            if direction_sign > 0:
                self.mecanumSpinContinuous(spd, direction=-1)
            else:
                self.mecanumSpinContinuous(spd, direction=1)

    def _calib_release_motors(self):
        """先 11 短刹车消惯性，再 00 coast/释放电机，方便人工手推贴尺微调。"""
        if getattr(self, 'driver_chip', 'at8236') == 'drv8837':
            self.diffStop(brake=True)
            time.sleep_ms(150)
            self.diffStop(brake=False)
        else:
            self.allStop(immediate=True)
            time.sleep_ms(120)
        time.sleep_ms(100)

    def _auto_spin_coarse_calib(self, start_yaw, target_delta, margin_deg, key_input):
        """自动粗转至 (target_delta - margin_deg)，对齐迷宫档位与松轮释放时序。"""
        if abs(target_delta) <= margin_deg:
            return self.getAngleZ(), False

        coarse_delta = target_delta - margin_deg if target_delta > 0 else target_delta + margin_deg
        dir_sign = 1 if target_delta > 0 else -1
        t0 = _now()
        timeout_ms = 28000 if abs(target_delta) > 200 else 15000

        while _elapsed(t0) < timeout_ms:
            if key_input.poll_once() in ("cancel", "save") or key_input.is_any_down():
                self._calib_release_motors()
                return self.getAngleZ(), True

            self.updateMPU6050()
            cur_delta = self.getAngleZ() - start_yaw
            remaining = coarse_delta - cur_delta

            if (dir_sign > 0 and cur_delta >= coarse_delta) or (dir_sign < 0 and cur_delta <= coarse_delta):
                break

            rem_abs = abs(remaining)
            if getattr(self, 'driver_chip', 'at8236') == 'drv8837':
                spd = 95.0 if rem_abs > 45.0 else (75.0 if rem_abs > 20.0 else 60.0)
            else:
                spd = 22.0 if rem_abs > 45.0 else (18.0 if rem_abs > 20.0 else 14.5)

            self._calib_spin_raw(spd, dir_sign)
            time.sleep_ms(10)

        self._calib_release_motors()
        self.updateMPU6050()
        return self.getAngleZ(), False

    def _bind_calib_hardware(self, chassis='current', i2c_id=None, sda=None, scl=None):
        """在独立调用校准时按需绑定对应小车车型、驱动轮、I2C 与默认标定档案。"""
        c = str(chassis or 'current').lower().strip()
        if c in ('maze', 'drv8837', 'diff_drv8837', 'maze_drv8837'):
            if hasattr(self, 'init'):
                self.init(
                    chassis_type='diff', driver_chip='drv8837',
                    i2c_id=i2c_id, sda=sda, scl=scl, load_calib=True,
                )
        elif c in ('diff', '2wd', 'at8236_diff'):
            if hasattr(self, 'init'):
                self.init(
                    chassis_type='diff', driver_chip='at8236',
                    i2c_id=i2c_id, sda=sda, scl=scl, load_calib=True,
                )
        elif c in ('mecanum', '4wd_mecanum', 'mac'):
            if hasattr(self, 'init'):
                self.init(
                    chassis_type='mecanum', driver_chip='at8236',
                    i2c_id=i2c_id, sda=sda, scl=scl, load_calib=True,
                )
        elif c in ('skid', '4wd', 'normal'):
            if hasattr(self, 'init'):
                self.init(
                    chassis_type='skid', driver_chip='at8236',
                    i2c_id=i2c_id, sda=sda, scl=scl, load_calib=True,
                )
        else:
            # 'current': 保留上方已初始化的自定义轮位与配置；仅当尚未初始化任何底盘与MPU时才执行默认初始化
            if not getattr(self, '_inited', False) and not getattr(self, '_mpu_init', False):
                if hasattr(self, 'init'):
                    self.init(i2c_id=i2c_id, sda=sda, scl=scl, load_calib=True)
            elif i2c_id is not None or sda is not None or scl is not None:
                if hasattr(self, 'initMPU6050'):
                    self.initMPU6050(
                        sda=int(sda) if sda is not None else getattr(self, 'i2c_sda', 20),
                        scl=int(scl) if scl is not None else getattr(self, 'i2c_scl', 19),
                        i2c_id=int(i2c_id) if i2c_id is not None else getattr(self, '_i2c_id', 0),
                    )

    def calibrateGyroScaleInteractive(
        self,
        mode='full',
        rounds=1,
        key_ok_pin=None,
        key_cancel_pin=None,
        auto_margin_deg=15.0,
        save=True,
        calib_file=None,
        append_archive=True,
        reset_archive=False,
        chassis='current',
        i2c_id=None,
        sda=None,
        scl=None,
    ):
        """
        出厂调试 / 更换传感器：交互式半自动陀螺仪比例系数校准（采用迷宫 OLS 拟合 + 累计存档策略）。
        支持单独拖出积木使用：指定 chassis ('diff'/'maze'/'mecanum'/'skid') 后会自动绑定该车型电机/驱动轮、I2C 与按键。
        """
        self._bind_calib_hardware(chassis=chassis, i2c_id=i2c_id, sda=sda, scl=scl)

        if not getattr(self, '_mpu_init', False) or getattr(self, 'mpu', None) is None:
            if self.initMPU6050() != 0:
                print("[GyroCalib] MPU6050 未就绪，无法校准")
                return self.getGyroScaleFactor()

        if key_ok_pin is None:
            key_ok_pin = 38 if getattr(self, 'driver_chip', 'at8236') == 'drv8837' else 35
        if key_cancel_pin is None:
            key_cancel_pin = 39 if getattr(self, 'driver_chip', 'at8236') == 'drv8837' else 37

        target_file = calib_file or getattr(self, 'calib_file', 'calib.json')
        archive_file = _archive_file_for(target_file)
        steps = _QUICK_STEPS if str(mode).lower().strip() in ('quick', 'fast', '360') else _FULL_STEPS
        req_rounds = int(rounds)
        unlimited = (req_rounds <= 0)
        prev_scale = self.getGyroScaleFactor()
        keys = _CalibKeyInput(ok_pin=key_ok_pin, cancel_pin=key_cancel_pin)

        print("=" * 64)
        print("  MPU6050 双向多轮离线标定 (%s 模式 -> %s)" % (mode, target_file))
        print("  操作: 确认键(IO%s)/Enter=继续  取消键(IO%s)/q=取消  s=保存退出" % (key_ok_pin, key_cancel_pin))
        print("=" * 64)

        archive = {"runs": []} if (reset_archive or not append_archive) else self._load_gyro_archive(archive_file)
        completed_new_rounds = 0
        aborted = False

        try:
            # 标定时必须强制 gyro_scale=1.0 以采集裸陀螺仪读数
            self.gyro_scale_factor = 1.0
            self.rgb.purple()
            print("\n请将小车静止放置在基准直尺/直角边旁，准备校准零偏...")
            if keys.wait_action(self.updateMPU6050) == "cancel":
                self.gyro_scale_factor = prev_scale
                self.rgb.off()
                return prev_scale

            print("正在校准陀螺仪零偏（请保持静止）...")
            self.calibrateMPU6050()
            print("[OK] 零偏校准完成，当前航向 = %.2f°\n" % self.getAngleZ())

            round_idx = len(archive["runs"])
            while unlimited or completed_new_rounds < req_rounds:
                round_idx += 1
                print("\n--- 开始第 %d 轮标定（共 %d 步）---" % (round_idx, len(steps)))
                round_steps = []

                for step_i, (title, target_deg, direction, hint) in enumerate(steps, 1):
                    self.rgb.yellow()
                    print("\n[第%d轮 %d/%d] %s" % (round_idx, step_i, len(steps), title))
                    print("  请先将小车对齐基准边，按确认键(IO%s)/Enter 开始..." % key_ok_pin)
                    act = keys.wait_action(self.updateMPU6050)
                    if act in ("cancel", "save"):
                        aborted = True
                        break

                    time.sleep_ms(80)
                    self.updateMPU6050()
                    y0 = self.getAngleZ()

                    if auto_margin_deg > 0.5 and abs(target_deg) > auto_margin_deg:
                        self.rgb.blue()
                        print("  -> 自动粗转（预留 %.0f° 手动微调）..." % auto_margin_deg)
                        _, spin_abort = self._auto_spin_coarse_calib(y0, target_deg, auto_margin_deg, keys)
                        if spin_abort:
                            print("  [中断] 用户急停，本步取消。")
                            self.rgb.red()
                            aborted = True
                            break

                    self.rgb.yellow()
                    print("  已松轮(coast)！请手动轻推微调：%s，对齐后按确认键记录..." % hint)
                    res = keys.wait_action(self.updateMPU6050)
                    if res in ("cancel", "save"):
                        aborted = True
                        break

                    self.updateMPU6050()
                    measured = self.getAngleZ() - y0
                    self.rgb.green()
                    print("  [记录] 目标: %+6.1f° | 陀螺仪实测: %+7.2f°" % (target_deg, measured))
                    round_steps.append({
                        "target_deg": target_deg,
                        "measured_deg": round(measured, 2),
                        "dir": direction,
                    })
                    time.sleep_ms(200)

                if round_steps and len(round_steps) == len(steps):
                    ccw_t = sum(abs(s["target_deg"]) for s in round_steps if s["dir"] == "CCW")
                    ccw_m = sum(abs(s["measured_deg"]) for s in round_steps if s["dir"] == "CCW")
                    cw_t = sum(abs(s["target_deg"]) for s in round_steps if s["dir"] == "CW")
                    cw_m = sum(abs(s["measured_deg"]) for s in round_steps if s["dir"] == "CW")
                    archive["runs"].append({
                        "round": round_idx,
                        "steps": round_steps,
                        "ccw_factor": (ccw_t / ccw_m) if ccw_m > 0 else 1.0,
                        "cw_factor": (cw_t / cw_m) if cw_m > 0 else 1.0,
                    })
                    completed_new_rounds += 1
                    if append_archive:
                        self._save_gyro_archive(archive_file, archive)

                stats_now = _analyze_gyro_runs(archive["runs"])
                if stats_now:
                    print("\n" + "-" * 56)
                    print("  累计轮数: %d | 样本点数: %d" % (stats_now["round_count"], stats_now["total_points"]))
                    print("  OLS 拟合系数 : %.6f" % stats_now["ols_factor"])
                    print("  加权平均系数 : %.6f" % stats_now["weighted_factor"])
                    print("  CCW/CW 对称度: %.2f%% (CCW=%.5f, CW=%.5f)" % (
                        stats_now["symmetry_pct"], stats_now["mean_ccw"], stats_now["mean_cw"]
                    ))
                    print("-" * 56)

                if aborted:
                    break
                if unlimited:
                    print("\n继续下一轮按确认键(IO%s)/Enter，保存并退出按取消键(IO%s)/s/q: " % (key_ok_pin, key_cancel_pin))
                    if keys.wait_action(self.updateMPU6050) in ("cancel", "save"):
                        break

            stats = _analyze_gyro_runs(archive["runs"])
            if not stats:
                self.gyro_scale_factor = prev_scale
                self.rgb.red()
                print("[GyroCalib] 未完成完整一轮，已恢复原系数 %.6f" % prev_scale)
                return prev_scale

            recommended = round(stats["ols_factor"], 6)
            self.gyro_scale_factor = recommended
            print("\n" + "=" * 64)
            print("  [GyroCalib] 校准完成! 轮数=%d 点数=%d | OLS=%.6f | 对称度=%.2f%%"
                  % (stats["round_count"], stats["total_points"], recommended, stats["symmetry_pct"]))
            print("=" * 64)

            if save:
                self._patch_calib_json(target_file, {
                    "gyro_scale_factor": recommended,
                    "rounds": stats["round_count"],
                    "points": stats["total_points"],
                    "symmetry_pct": round(stats["symmetry_pct"], 2),
                    "gyro_multirun_stats": {
                        "round_count": stats["round_count"],
                        "total_points": stats["total_points"],
                        "ols_factor": recommended,
                        "weighted_factor": round(stats["weighted_factor"], 6),
                        "ccw_mean": round(stats["mean_ccw"], 5),
                        "cw_mean": round(stats["mean_cw"], 5),
                        "symmetry_pct": round(stats["symmetry_pct"], 2),
                    },
                })
            self.rgb.celebrate()
            return recommended
        except Exception as e:
            self.gyro_scale_factor = prev_scale
            print("[GyroCalib] 校准异常:", e)
            return prev_scale

    # 别名兼容
    set_gyro_scale_factor = setGyroScaleFactor
    get_gyro_scale_factor = getGyroScaleFactor
    calibrate_gyro_scale_from_angle = calibrateGyroScaleFromAngle
    calibrate_gyro_scale_interactive = calibrateGyroScaleInteractive
