#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""升降机驱动（MG996R 剪叉，BOARD Pin 32，50Hz 硬件 PWM）。

任务按实测 CSV 查询最接近的台面高度档位。
占空比(%) = pulse_us / 200。启动 PWM 后清 CNF 寄存器对应 bit。
无高度传感器，只能按标定换算目标脉宽，不确认实际到位。
"""

from __future__ import annotations

import csv
import math
from typing import Optional

from .gpio_env import GpioEnv


def load_lift_table(path, min_pulse_us, max_pulse_us, startup_pulse_us):
    """载入实测 (height_mm, pulse_us)。"""
    points = []
    with open(path, newline="", encoding="utf-8-sig") as handle:
        rows = csv.DictReader(handle)
        if not {"pulse_us", "height_mm"}.issubset(rows.fieldnames or []):
            raise ValueError(f"升降台实测表缺少 pulse_us 或 height_mm 列：{path}")
        for row in rows:
            pulse = float(row["pulse_us"] or "nan")
            height = float(row["height_mm"] or "nan")
            if not (min_pulse_us <= pulse <= max_pulse_us
                    and math.isfinite(height) and height > 0):
                raise ValueError(f"升降台实测表第 {rows.line_num} 行超出有效范围：{path}")
            points.append((height, pulse))
    pulses = {pulse for _, pulse in points}
    if (len(points) < 2 or len(points) != len(pulses)
            or not {min_pulse_us, max_pulse_us, startup_pulse_us}.issubset(pulses)):
        raise ValueError(f"升降台实测表缺少行程边界、启动档，或脉宽重复：{path}")
    return tuple(sorted(points))


def tag1_lift_target(points, tag1_z_m, height_datum_above_ground_mm):
    """将 Tag1 离地高度换算到升降台实测表，再选择最近档。"""
    target_mm = tag1_z_m * 1000.0 - height_datum_above_ground_mm - 30.0
    if not math.isfinite(target_mm):
        raise ValueError("Tag1 高度无效")
    height, pulse = min(points, key=lambda point: (abs(point[0] - target_mm), point))
    return target_mm, height, pulse


class Lift:
    def __init__(self, cfg, env: GpioEnv, logger=None):
        self.cfg = cfg
        self.env = env
        self.log = logger if logger is not None else print
        self.pwm = None
        self.current_pulse_us: Optional[float] = None
        self._cnf_original: Optional[int] = None

    # ---- 初始化 / 清理 ----
    def start(self) -> None:
        """只初始化 GPIO/PWM，不先发 1500us 或其它位置脉宽。

        HOME 状态再发送 startup_pulse_us；在此之前 0% 占空比，不主动转舵机。
        """
        self.current_pulse_us = None
        if self.env.dry_run:
            self.log("[dry-run] 升降机 GPIO 就绪 Pin %d，%d Hz（未发位置脉冲）"
                     % (self.cfg.pin_board, self.cfg.pwm_hz))
            return

        GPIO = self.env.GPIO
        GPIO.setmode(GPIO.BOARD)
        GPIO.setup(self.cfg.pin_board, GPIO.OUT)
        self.pwm = GPIO.PWM(self.cfg.pin_board, self.cfg.pwm_hz)
        self.pwm.start(0.0)  # 延迟到 HOME 再发首次定位脉宽
        self._cnf_original, _ = self.env.devmem_clear_bits(
            self.cfg.cnf_addr, 1 << self.cfg.cnf_bit
        )
        self.log("升降机已准备：Pin %d，等待 HOME 发送归位脉冲（CNF bit %d 已清）"
                 % (self.cfg.pin_board, self.cfg.cnf_bit))

    def move_to_pulse(self, pulse_us: float) -> None:
        """输出指定脉宽并保持。"""
        if not (0.0 < pulse_us < 20000.0):
            raise ValueError("升降机脉宽 %.1f µs 超出 (0, 20000)" % pulse_us)
        if self.env.dry_run:
            self.log("[dry-run] 升降机输出脉宽 %.1f µs（占空比 %.4f%%）"
                     % (pulse_us, pulse_us / 200.0))
        else:
            self.pwm.ChangeDutyCycle(pulse_us / 200.0)
        self.current_pulse_us = pulse_us

    def to_startup(self) -> None:
        """每次发车前归位到 startup_pulse_us；只指令 PWM，不代表有编码器到位证明。"""
        self.move_to_pulse(self.cfg.startup_pulse_us)
        self.log("升降机归位指令：%.1f µs" % self.cfg.startup_pulse_us)

    def to_max(self) -> None:
        if self.cfg.max_pulse_us is None:
            raise RuntimeError("未配置 lift.max_pulse_us，无法抬升到最高")
        self.move_to_pulse(self.cfg.max_pulse_us)

    def to_min(self) -> None:
        if self.cfg.min_pulse_us is None:
            raise RuntimeError("未配置 lift.min_pulse_us，无法复位到最低")
        self.move_to_pulse(self.cfg.min_pulse_us)

    def stop(self) -> None:
        """停止 PWM 并清理 GPIO；尽量恢复 CNF bit 原值。"""
        if self.env.dry_run:
            self.log("[dry-run] 升降机停止（未访问硬件）")
            self.pwm = None
            return
        if self.pwm is not None:
            try:
                self.pwm.stop()
            except Exception as exc:
                self.log("警告: 停止升降机 PWM 出错: %s" % exc)
        try:
            self.env.GPIO.cleanup(self.cfg.pin_board)
        except Exception:
            pass
        if self._cnf_original is not None:
            try:
                self.env.devmem_write(self.cfg.cnf_addr, self._cnf_original)
            except Exception as exc:
                self.log("警告: 恢复升降机 CNF 出错: %s" % exc)
        self.pwm = None
        self.log("升降机 PWM 已停止，GPIO 已清理")
