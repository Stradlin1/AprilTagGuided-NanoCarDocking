#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""麦轮视觉伺服控制器。

原则：**尽量平移、尽量减少自转；先对齐，再直走。**

输入：tag 中心像素偏差 dx_px、PnP 朝向误差 yaw_error_deg、当前模式。
输出：(vx, vy, wz)，对应 /cmd_vel 的 linear.x / linear.y / angular.z。

符号约定：
  dx_px > 0 表示 tag 在画面右；需向右平移 -> vy < 0（ROS linear.y 正=左）。
  yaw_error_deg > 0 表示车需左转(CCW) -> wz > 0。
"""

from __future__ import annotations

import math
from typing import Optional, Tuple

from ..perception.pose_estimator import TagPose

MODE_ALIGN = "ALIGN"
MODE_APPROACH = "APPROACH"


def _clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


class MecanumController:
    def __init__(self, nav_cfg, fx: float, cx: float):
        self.cfg = nav_cfg
        self.fx = fx
        self.cx = cx

    def bearing_from_dx(self, dx_px: float) -> float:
        """像素偏差 -> 视线方位角（rad，正=目标在左=CCW）。"""
        return -math.atan2(dx_px, self.fx)

    def strafe_from_dx(self, dx_px: float) -> float:
        """像素偏差 -> 横向平移速度（vy）。"""
        vy = -self.cfg.k_strafe * (dx_px / self.fx)
        return _clamp(vy, -self.cfg.max_linear_y, self.cfg.max_linear_y)

    def yaw_from_error(self, yaw_error_deg: float) -> float:
        """朝向误差 -> 自转速度（wz）。

        pose_estimator 的 yaw_error 定义为 tag 法线偏离车体 -x 的角度：
        yaw_error > 0 时 tag 法线偏向车体 +y（左），此时车需**右转**（wz<0）
        才能对正，故此处取负号。
        """
        wz = -self.cfg.k_yaw * math.radians(yaw_error_deg)
        return _clamp(wz, -self.cfg.max_angular_z, self.cfg.max_angular_z)

    def compute(self, dx_px: Optional[float], pose: Optional[TagPose],
                mode: str) -> Tuple[float, float, float]:
        """返回 (vx, vy, wz)。"""
        if mode == MODE_APPROACH:
            return self._compute_approach(dx_px, pose)
        return self._compute_align(dx_px, pose)

    def _compute_align(self, dx_px: Optional[float],
                       pose: Optional[TagPose]) -> Tuple[float, float, float]:
        # 无目标：停止。
        if dx_px is None and (pose is None or not pose.valid):
            return (0.0, 0.0, 0.0)

        yaw_err = pose.yaw_error_deg if pose is not None and pose.valid else None
        wz = self.yaw_from_error(yaw_err) if yaw_err is not None else 0.0
        vy = self.strafe_from_dx(dx_px) if dx_px is not None else 0.0

        # 耦合补偿：原地旋转会让远处 tag 横向漂移（dy_l/dt = -wz * x_f），
        # 反向横移抵消，使车近似绕 tag 转动，避免大朝向修正时把 tag 甩出视野。
        if pose is not None and pose.valid:
            x_f = max(0.3, pose.position_body[0])
            vy -= wz * x_f

        vy = _clamp(vy, -self.cfg.max_linear_y, self.cfg.max_linear_y)
        return (0.0, vy, wz)

    def _compute_approach(self, dx_px: Optional[float],
                          pose: Optional[TagPose]) -> Tuple[float, float, float]:
        # 目标丢失：慢速直走盲区（由状态机控制时长）。
        if dx_px is None and (pose is None or not pose.valid):
            return (_clamp(self.cfg.approach_speed, 0.0, 0.035), 0.0, 0.0)

        yaw_err = pose.yaw_error_deg if pose is not None and pose.valid else None
        vx = self.cfg.approach_speed
        wz = self.yaw_from_error(yaw_err) if yaw_err is not None else 0.0
        vy = self.strafe_from_dx(dx_px) if dx_px is not None else 0.0

        # 边前进边对齐：麦轮易打滑，旋转时反向横移抵消（耦合补偿），持续视觉修正。
        if pose is not None and pose.valid:
            x_f = max(0.3, pose.position_body[0])
            vy -= wz * x_f

        vy = _clamp(vy, -self.cfg.max_linear_y, self.cfg.max_linear_y)
        return (vx, vy, wz)
