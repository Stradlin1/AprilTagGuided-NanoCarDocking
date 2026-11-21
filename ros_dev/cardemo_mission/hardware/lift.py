#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""升降机驱动（MG996R 剪叉，BOARD Pin 32，50Hz 硬件 PWM）。

标定：pulse_us = ref_pulse_us + (H_mm - ref_height_mm) * 100 / mm_per_100us
占空比(%) = pulse_us / 200。启动 PWM 后清 CNF 寄存器对应 bit。
无高度传感器，只能按标定换算目标脉宽，不确认实际到位。
"""

from __future__ import annotations

import signal
import time
from typing import Optional

from .gpio_env import GpioEnv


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
