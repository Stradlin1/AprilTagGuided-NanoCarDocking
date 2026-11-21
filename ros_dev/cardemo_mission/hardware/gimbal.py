#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""云台驱动（pan 水平 Pin 33 硬件 PWM；tilt 俯仰 Pin 18 软件位脉冲）。

pan 用 GPIO.PWM(50Hz) 持续保持；tilt 用后台线程按 period_sec 周期发
tilt_us 高电平，持续 tilt_move_seconds 后停发（避免持续软件 PWM 抖动）。
启动 pan 前需清 0x6000d100 的 0x40（PE6）。
"""

from __future__ import annotations

import threading
import time
from typing import Optional

from .gpio_env import GpioEnv


class Gimbal:
    def __init__(self, cfg, env: GpioEnv, logger=None):
        self.cfg = cfg
        self.env = env
        self.log = logger if logger is not None else print
        self.pan_pwm = None
        self.pan_started = False
        self.tilt_thread: Optional[threading.Thread] = None
        self._tilt_us: Optional[float] = None
        self._tilt_until = 0.0
        self._stop = threading.Event()
        self._tilt_lock = threading.Lock()
        self.current_pose: Optional[str] = None

    # ---- tilt 软件 PWM ----
    def _tilt_worker(self) -> None:
        while not self._stop.is_set():
            with self._tilt_lock:
                width_us = self._tilt_us
                deadline = self._tilt_until
            if width_us is None or time.monotonic() >= deadline:
                break  # 当前动作结束后退出线程；不能残留多个软件 PWM 线程
            frame_start = time.perf_counter()
            self.env.GPIO.output(self.cfg.tilt_pin, self.env.GPIO.HIGH)
            try:
                pulse_end = time.perf_counter() + width_us / 1_000_000
                while time.perf_counter() < pulse_end:
                    pass
            finally:
                self.env.GPIO.output(self.cfg.tilt_pin, self.env.GPIO.LOW)
            remaining = frame_start + self.cfg.period_sec - time.perf_counter()
            if remaining > 0:
                self._stop.wait(remaining)

    # ---- 初始化 / 清理 ----
    def start(self) -> None:
        """初始化 pan/tilt 引脚。tilt 初始低电平。"""
        if self.env.dry_run:
            self.log("[dry-run] 云台初始化 pan Pin %d，tilt Pin %d"
                     % (self.cfg.pan_pin, self.cfg.tilt_pin))
            return
        GPIO = self.env.GPIO
        GPIO.setmode(GPIO.BOARD)
        GPIO.setup(self.cfg.pan_pin, GPIO.OUT)
        GPIO.setup(self.cfg.tilt_pin, GPIO.OUT, initial=GPIO.LOW)
        self.pan_pwm = GPIO.PWM(self.cfg.pan_pin, self.cfg.pwm_hz)

    def _ensure_pan(self, pan_us: float) -> None:
        if self.env.dry_run:
            return
        duty = pan_us / 200.0
        if not self.pan_started:
            self.pan_pwm.start(duty)
            self.pan_started = True
            self.env.devmem_clear_bits(self.cfg.pan_clear_addr, self.cfg.pan_clear_bit)
        else:
            self.pan_pwm.ChangeDutyCycle(duty)

    def move(self, pose_name: str) -> None:
        """切到指定档位。pan 立即到位；tilt 仅当目标俯仰变化时才重新发脉冲。"""
        if pose_name not in self.cfg.poses:
            raise ValueError("未知云台档位 %r，可选 %s"
                             % (pose_name, list(self.cfg.poses)))
        spec = self.cfg.poses[pose_name]
        if self.current_pose is None or spec.pan_us != self.cfg.poses[self.current_pose].pan_us:
            self._ensure_pan(spec.pan_us)

        with self._tilt_lock:
            tilt_changed = (self._tilt_us is None) or (spec.tilt_us != self._tilt_us)

        if tilt_changed:
            if self.is_moving():
                raise RuntimeError("云台俯仰仍在运动，请稍候")
            if self.tilt_thread is not None and self.tilt_thread.is_alive():
                self.tilt_thread.join(timeout=self.cfg.period_sec * 4)
                if self.tilt_thread.is_alive():
                    raise RuntimeError("上一次俯仰 PWM 线程尚未停止")
            with self._tilt_lock:
                self._tilt_us = spec.tilt_us
                self._tilt_until = time.monotonic() + self.cfg.tilt_move_seconds
            if self.env.dry_run:
                self.log("[dry-run] 云台 -> %s：pan %.0f µs，tilt %.0f µs"
                         % (pose_name, spec.pan_us, spec.tilt_us))
            else:
                self.tilt_thread = threading.Thread(
                    target=self._tilt_worker, name="gimbal-tilt", daemon=True
                )
                self.tilt_thread.start()
        else:
            if self.env.dry_run:
                self.log("[dry-run] 云台 -> %s：pan %.0f µs（俯仰不变 %.0f µs）"
                         % (pose_name, spec.pan_us, spec.tilt_us))
        self.current_pose = pose_name

    def to_forward(self) -> None:
        """复位到前视水平 0,0。"""
        self.move("0,0")

    def is_moving(self) -> bool:
        if self.env.dry_run:
            return False
        if self.tilt_thread is None or not self.tilt_thread.is_alive():
            return False
        with self._tilt_lock:
            return time.monotonic() < self._tilt_until

    def close(self) -> None:
        self._stop.set()
        if self.tilt_thread is not None:
            self.tilt_thread.join(timeout=1.0)
        if self.env.dry_run:
            self.log("[dry-run] 云台停止（未访问硬件）")
            return
        try:
            self.env.GPIO.output(self.cfg.tilt_pin, self.env.GPIO.LOW)
        finally:
            try:
                if self.pan_started:
                    try:
                        self.pan_pwm.ChangeDutyCycle(0.0)
                        time.sleep(1.0 / self.cfg.pwm_hz)
                    finally:
                        self.pan_pwm.stop()
            finally:
                self.env.GPIO.cleanup([self.cfg.pan_pin, self.cfg.tilt_pin])
        self.log("云台两轴 PWM 已停止")
