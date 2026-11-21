#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""GPIO / devmem 环境解析。

实机：从 `gimbal_vendor/`（容器内经 PYTHONPATH 提供）或系统导入 Jetson.GPIO，
用 busybox devmem（或 devmem）读写寄存器。
dry-run：不导入 Jetson.GPIO、不访问 /dev/mem，所有操作只打印日志。
"""

from __future__ import annotations

import shutil
import subprocess
from typing import Optional, Tuple


class GpioEnv:
    """统一封装 Jetson.GPIO 与 devmem，dry-run 时全部空操作。"""

    def __init__(self, dry_run: bool, logger=None):
        self.dry_run = dry_run
        self.log = logger if logger is not None else print
        self.GPIO = None
        self.devmem = None
        if not dry_run:
            self._init_real()

    def _init_real(self) -> None:
        try:
            import Jetson.GPIO as GPIO  # noqa: F401
        except ImportError as exc:
            raise RuntimeError(
                "无法导入 Jetson.GPIO。容器内请设置 PYTHONPATH=/cardemo/gimbal_vendor，"
                "或宿主机安装 Jetson.GPIO==2.0.17。原始错误: %s" % exc
            ) from exc
        self.GPIO = GPIO

        busybox = shutil.which("busybox")
        devmem = shutil.which("devmem")
        self.devmem = None
        if busybox:
            try:
                applets = subprocess.check_output(
                    [busybox, "--list"], text=True, timeout=2
                ).split()
            except (OSError, subprocess.SubprocessError):
                applets = []
            if "devmem" in applets:
                self.devmem = [busybox, "devmem"]
        if self.devmem is None and devmem:
            self.devmem = [devmem]
        if self.devmem is None:
            raise RuntimeError("未找到 busybox devmem 或 devmem，无法配置引脚复用")

    def devmem_read(self, addr: str) -> int:
        if self.dry_run:
            return 0
        raw = subprocess.check_output(self.devmem + [addr, "32"], timeout=2)
        return int(raw.decode("utf-8").strip(), 0)

    def devmem_write(self, addr: str, value: int) -> None:
        if self.dry_run:
            self.log("[dry-run] devmem %s = 0x%08X" % (addr, value))
            return
        subprocess.check_call(
            self.devmem + [addr, "32", "0x%08X" % (value & 0xFFFFFFFF)], timeout=2
        )

    def devmem_clear_bits(self, addr: str, mask: int) -> Tuple[int, int]:
        """读改写：清除 mask 中置位的位，保留其他位；返回 (old, new)。"""
        old = self.devmem_read(addr)
        new = old & ~mask
        if new != old:
            self.devmem_write(addr, new)
        readback = self.devmem_read(addr)
        if not self.dry_run and (readback & mask):
            raise RuntimeError(
                "寄存器 %s 清位失败：期望清除 0x%X，读回 0x%X" % (addr, mask, readback)
            )
        return old, readback
