#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Cardemo 全自动任务状态机（ROS2 节点）。

流程：
  POWER_ON -> LIFT_UP -> SCAN_TAG0 -> RESET_POSE -> ALIGN_TAG0
  -> APPROACH_TAG0 -> SWITCH_TILT -> SEARCH_TAG1 -> COLLECT_TAG1 -> DONE
任何一步失败进入 FAIL（安全停车）。

全部在 `CarDemo` 容器内运行：ROS2 底盘 + GPIO 云台/升降机 + AprilTag HTTP。
"""

from __future__ import annotations

import json
import math
import os
import signal
import time
from typing import Optional, Tuple

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from ..hardware.gimbal import Gimbal
from ..hardware.gpio_env import GpioEnv
from ..hardware.lift import Lift
from ..navigation.mecanum import MODE_ALIGN, MODE_APPROACH, MecanumController
from ..perception.apriltag_client import AprilTagClient, TagObservation
from ..perception.pose_estimator import (
    Extrinsics,
    estimate_tag_pose,
    load_all_extrinsics,
    tag1_relative_height,
)

# 状态名
ST_POWER_ON = "POWER_ON"
ST_LIFT_UP = "LIFT_UP"
ST_SCAN_TAG0 = "SCAN_TAG0"
ST_RESET_POSE = "RESET_POSE"
ST_TURN_TO_TAG = "TURN_TO_TAG"
ST_DRIVE_STRAIGHT = "DRIVE_STRAIGHT"
ST_ALIGN_TAG0 = "ALIGN_TAG0"
ST_APPROACH_TAG0 = "APPROACH_TAG0"
ST_SWITCH_TILT = "SWITCH_TILT"
ST_SEARCH_TAG1 = "SEARCH_TAG1"
ST_COLLECT_TAG1 = "COLLECT_TAG1"
ST_LIFT_TO_MAX = "LIFT_TO_MAX"
ST_DONE = "DONE"
ST_FAIL = "FAIL"

TAG_DOCK = 0
TAG_HEIGHT = 1


def _clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def _wrap_pi(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class MissionNode(Node):
    def __init__(self, cfg, dry_run: bool, arm: bool, no_motion: bool = False,
                 start_from: Optional[str] = None):
        super().__init__("cardemo_mission")
        self.cfg = cfg
        self.dry_run = dry_run
        self.arm = arm
        self.no_motion = no_motion
        # 实机感知（加载外参、做 PnP）
        self.perception_enabled = not dry_run
        # 实机动作（驱动 GPIO 云台/升降机 + 发布 /cmd_vel）
        self.motion_enabled = arm and not dry_run and not no_motion

        # ROS2 接口
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.sub_imu = self.create_subscription(
            Imu, "/cardemo/imu/mpu6050/data_raw", self.on_imu,
            qos_profile_sensor_data)
        self.sub_odom = self.create_subscription(
            Odometry, "/cardemo/odom/wheel/data_raw", self.on_odom,
            qos_profile_sensor_data)

        # 硬件
        self.env = GpioEnv(dry_run=(dry_run or no_motion), logger=self.get_logger().info)
        self.lift = Lift(cfg.lift, self.env, logger=self.get_logger().info)
        self.gimbal = Gimbal(cfg.gimbal, self.env, logger=self.get_logger().info)
        # 初始化 GPIO/PWM（dry-run/no-motion 下 start() 内部会直接跳过）
        self.lift.start()
        self.gimbal.start()

        # 感知
        self.poller = AprilTagClient(
            cfg.perception.april_status_url,
            cfg.perception.image_width,
            cfg.perception.poll_period_sec,
            cfg.perception.http_timeout_sec,
            logger=self.get_logger().info,
        )
        self.poller.start()
        self.extrinsics: dict = {}
        self._load_extrinsics_or_fail()

        # 导航
        k = next(iter(self.extrinsics.values())).K if self.extrinsics else None
        fx = float(k[0, 0]) if k is not None else cfg.perception.image_width
        cx = float(k[0, 2]) if k is not None else cfg.perception.image_width / 2.0
        self.controller = MecanumController(cfg.navigation, fx, cx)

        # 状态机变量
        self.state = ST_POWER_ON
        self.state_t = time.monotonic()
        self.created_at = self.state_t
        self.done_at: Optional[float] = None
        self.last_step = self.state_t
        self.last_info_at = 0.0
        self.state_acted = False

        # IMU / 里程计
        self.last_imu_z: Optional[float] = None
        self.last_imu_time = 0.0
        self.imu_bias = 0.0
        self.imu_zero_samples = []
        self.heading = 0.0
        self.odom_yaw: Optional[float] = None
        self.turn_start_yaw: Optional[float] = None
        self.drive_start_yaw: Optional[float] = None

        # 扫描状态
        self.scan_index = 0
        self.scan_pose_started_at = 0.0

        # tag0 初始位姿 / 朝向
        self.tag0_bearing: Optional[float] = None
        self.initial_tag0_pose = None

        # 对齐 / 直走
        self.center_stable_at: Optional[float] = None
        self.missing_since: Optional[float] = None
        self.approach_missing_frames = 0
        self.approach_last_seq: Optional[int] = None
        self.align_retries = 0
        self.restart_count = 0

        # tag1 位姿 / 相对高度（本阶段只记录，供后续升降机标定）
        self.tag1_pose = None
        self.tag1_relative_height_m: Optional[float] = None
        # tag1 位姿连续采集（持续前进时实时记录）
        self.tag1_samples = []
        self._tag1_log_fh = None
        self._tag1_log_path = None
        self.collect_phase = "creep"
        self.collect_missing_frames = 0

        self.timer = self.create_timer(0.05, self.step)
        self.get_logger().info(
            "cardemo_mission 启动：dry_run=%s arm=%s" % (dry_run, arm))

        # 断点续跑：跳过前面的流程，直接从指定状态开始。
        if start_from is not None:
            valid_states = {
                ST_LIFT_UP, ST_SCAN_TAG0, ST_RESET_POSE, ST_TURN_TO_TAG,
                ST_DRIVE_STRAIGHT, ST_ALIGN_TAG0, ST_APPROACH_TAG0,
                ST_SWITCH_TILT, ST_SEARCH_TAG1, ST_COLLECT_TAG1,
                ST_LIFT_TO_MAX,
            }
            if start_from not in valid_states:
                raise ValueError("无效的 --start-from 状态 %r，可选 %s"
                                 % (start_from, sorted(valid_states)))
            self.state = start_from
            self.state_t = self.created_at
            self.state_acted = False
            self.get_logger().info("断点续跑：直接从 %s 开始" % start_from)

    # ------------------------------------------------------------------
    # 感知辅助
    # ------------------------------------------------------------------
    def _load_extrinsics_or_fail(self) -> None:
        if not self.perception_enabled:
            self.get_logger().info("[dry-run] 跳过外参加载")
            return
        try:
            self.extrinsics = load_all_extrinsics(self.cfg)
        except Exception as exc:
            self.get_logger().error("外参加载失败: %s" % exc)
            raise
        self.get_logger().info("已加载四档相机外参：%s" % list(self.extrinsics))

    def _ext_for(self, pose_name: str) -> Optional[Extrinsics]:
        if not self.perception_enabled:
            return None
        return self.extrinsics.get(pose_name)

    def _snapshot(self):
        return self.poller.snapshot()

    def _get_tag(self, snap, tag_id: int, need_corners: bool = True):
        obs = snap.tags.get(tag_id)
        if obs is None:
            return None
        if need_corners and obs.corners_px is None:
            return None
        return obs

    def _pose_of(self, obs: TagObservation, pose_name: str, tag_size_m: float):
        ext = self._ext_for(pose_name)
        if ext is None or obs.corners_px is None:
            return None
        return estimate_tag_pose(obs.corners_px, ext, tag_size_m)

    # ------------------------------------------------------------------
    # ROS2 回调
    # ------------------------------------------------------------------
    def on_imu(self, msg):
        z = msg.angular_velocity.z
        if not math.isfinite(z) or abs(z) > 6.0:
            return
        self.last_imu_z = z
        self.last_imu_time = time.monotonic()
        if self.state == ST_POWER_ON:
            self.imu_zero_samples.append(z)

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.odom_yaw = yaw * self.cfg.navigation.odom_yaw_sign

    def publish(self, vx=0.0, vy=0.0, wz=0.0):
        if not self.motion_enabled:
            return
        cmd = Twist()
        cmd.linear.x = float(vx)
        cmd.linear.y = float(vy)
        cmd.angular.z = float(wz)
        self.pub.publish(cmd)

    def _measure_rotation(self, dt: float) -> None:
        if self.last_imu_z is not None and time.monotonic() - self.last_imu_time < 0.35:
            self.heading += (self.last_imu_z - self.imu_bias) * dt

    # ------------------------------------------------------------------
    # 状态切换
    # ------------------------------------------------------------------
    def transition(self, new_state: str, message: str) -> None:
        self.state = new_state
        self.state_t = time.monotonic()
        self.state_acted = False
        self.center_stable_at = None
        self.missing_since = None
        if new_state == ST_SCAN_TAG0:
            self.scan_index = 0
            self.scan_pose_started_at = self.state_t
            self.tag0_bearing = None
            self.initial_tag0_pose = None
            self._start_scan_pose(0)
        if new_state == ST_APPROACH_TAG0:
            self.approach_missing_frames = 0
            self.approach_last_seq = None
            self.missing_since = None
        if new_state in (ST_TURN_TO_TAG, ST_ALIGN_TAG0):
            self.turn_start_yaw = None
        if new_state == ST_DRIVE_STRAIGHT:
            self.drive_start_yaw = None
            self.approach_missing_frames = 0
            self.approach_last_seq = None
            self.missing_since = None
        if new_state == ST_COLLECT_TAG1:
            self.collect_phase = "creep"
            self.collect_missing_frames = 0
        if new_state in (ST_DONE, ST_FAIL):
            self.done_at = self.state_t
            self.publish()
        self.get_logger().info("%s: %s" % (new_state, message))

    def _restart_flow(self, reason: str) -> None:
        """tag0 丢失/对齐失败时，重新跑全流程（从 LIFT_UP 重新扫描找 tag0）。"""
        self.restart_count += 1
        if self.restart_count > self.cfg.mission.max_restarts:
            self.transition(ST_FAIL, reason + "（重启 %d 次后仍失败）" % self.restart_count)
        else:
            self.get_logger().warn("%s：重新跑全流程（第 %d 次）"
                                   % (reason, self.restart_count))
            self.transition(ST_LIFT_UP, reason + "，重新跑全流程")

    def _start_scan_pose(self, index: int) -> None:
        pose = self.cfg.gimbal.scan_order[index]
        if self.motion_enabled:
            self.gimbal.move(pose)
        else:
            self.get_logger().info("[dry-run] 云台切扫描档 %s" % pose)
        self.scan_pose_started_at = time.monotonic()

    # ------------------------------------------------------------------
    # 主循环
    # ------------------------------------------------------------------
    def step(self):
        now = time.monotonic()
        dt = _clamp(now - self.last_step, 0.0, 0.15)
        self.last_step = now
        self._measure_rotation(dt)

        if self.state in (ST_DONE, ST_FAIL):
            self.publish()
            if self.done_at is not None and now - self.done_at > 0.6:
                if rclpy.ok():
                    rclpy.shutdown()
            return

        snap = self._snapshot()
        fresh = now - snap.received_at < 0.45
        schema_ok = bool(fresh and not snap.problem)

        handler = getattr(self, "_st_" + self.state.lower().replace("-", "_"), None)
        if handler is None:
            self.transition(ST_FAIL, "未知状态 %s" % self.state)
            return
        handler(now, snap, schema_ok)

    # ---- POWER_ON ----
    def _st_power_on(self, now, snap, schema_ok):
        self.publish()
        elapsed = now - self.created_at
        if elapsed < 1.5:
            return
        # /status 与 /cmd_vel 订阅者都依赖 DDS/网络发现，给一个宽限期再判失败。
        if not schema_ok:
            if elapsed > 5.0:
                self.transition(ST_FAIL, "AprilTag /status 不可用: %s" % snap.problem)
            return
        if self.count_subscribers("/cmd_vel") < 1:
            if elapsed > 5.0:
                self.transition(ST_FAIL, "无 /cmd_vel 订阅者：底盘可能未运行")
            elif now - self.last_info_at > 1.0:
                self.last_info_at = now
                self.get_logger().warn("等待 /cmd_vel 订阅者（DDS 发现中）...")
            return
        if self.imu_zero_samples:
            self.imu_bias = sum(self.imu_zero_samples) / len(self.imu_zero_samples)
        self.transition(ST_LIFT_UP, "升降机抬升到扫描高度")

    # ---- LIFT_UP ----
    def _st_lift_up(self, now, snap, schema_ok):
        if not self.state_acted:
            self.state_acted = True
            if self.dry_run:
                self.get_logger().info("[dry-run] 升降机抬升到扫描高度 %.0f µs"
                                       % self.cfg.lift.scan_pulse_us)
            elif self.motion_enabled:
                self.lift.move_to_pulse(self.cfg.lift.scan_pulse_us)
        if now - self.state_t >= self.cfg.lift.settle_seconds:
            self.transition(ST_SCAN_TAG0, "抬升完成，开始云台水平扫描")

    # ---- SCAN_TAG0 ----
    def _st_scan_tag0(self, now, snap, schema_ok):
        obs = self._get_tag(snap, TAG_DOCK, need_corners=True)
        if obs is not None:
            # 用当前扫描档的外参解算初始位姿。
            pose_name = self.cfg.gimbal.scan_order[self.scan_index]
            pose = self._pose_of(obs, pose_name, self.cfg.perception.tag0_size_m)
            if pose is not None and pose.valid:
                self.initial_tag0_pose = pose
                self.tag0_bearing = math.atan2(pose.lateral_m, pose.position_body[0])
                self.get_logger().info(
                    "找到 tag0（档 %s）：前向 %.2f m，左向 %.2f m，朝向 %.1f°"
                    % (pose_name, pose.position_body[0], pose.position_body[1],
                       pose.yaw_error_deg))
                self.transition(ST_RESET_POSE, "已解算 tag0 初始位姿，复位云台/升降机")
                return

        if now - self.state_t > self.cfg.mission.max_scan_seconds:
            self.transition(ST_FAIL, "扫描 tag0 超时")
            return

        # 每档停稳观察 scan_hold_seconds 后切下一档（循环）。
        if now - self.scan_pose_started_at >= self.cfg.gimbal.scan_hold_seconds:
            self.scan_index = (self.scan_index + 1) % len(self.cfg.gimbal.scan_order)
            self._start_scan_pose(self.scan_index)

    # ---- RESET_POSE ----
    def _st_reset_pose(self, now, snap, schema_ok):
        if not self.state_acted:
            self.state_acted = True
            if self.dry_run:
                self.get_logger().info("[dry-run] 云台复位 0,0，升降机复位最低")
            elif self.motion_enabled:
                self.gimbal.to_forward()
                self.lift.to_min()
        # 等云台俯仰停 + 升降机停稳。
        moving = self.gimbal.is_moving()
        if not moving and now - self.state_t >= self.cfg.lift.settle_seconds:
            self.transition(ST_ALIGN_TAG0, "已复位到前视水平 + 最低档")

    # ---- TURN_TO_TAG ----
    def _st_turn_to_tag(self, now, snap, schema_ok):
        """按扫描解算的 tag0 方位角转正车头（里程计 yaw 反馈，符号已校正）。"""
        if self.tag0_bearing is None or abs(self.tag0_bearing) < math.radians(3.0):
            self.publish()
            self.transition(ST_DRIVE_STRAIGHT, "已朝向 tag0（或无需转向），开始直走")
            return

        if self.odom_yaw is None:
            # 无里程计反馈：按时间开环转（兜底）。
            speed = max(0.1, self.cfg.navigation.max_angular_z)
            duration = abs(self.tag0_bearing) / speed
            wz = math.copysign(speed, self.tag0_bearing)
            if now - self.state_t >= duration:
                self.publish()
                self.transition(ST_DRIVE_STRAIGHT, "定时转向完成，开始直走")
            else:
                self.publish(0.0, 0.0, wz)
            return

        if self.turn_start_yaw is None:
            self.turn_start_yaw = self.odom_yaw
        delta = _wrap_pi(self.odom_yaw - self.turn_start_yaw)
        remaining = _wrap_pi(self.tag0_bearing - delta)
        if abs(remaining) < math.radians(3.0):
            self.publish()
            self.transition(ST_DRIVE_STRAIGHT, "已转正车头朝向 tag0，开始直走")
            return
        wz = _clamp(0.8 * remaining, -self.cfg.navigation.max_angular_z,
                    self.cfg.navigation.max_angular_z)
        self.publish(0.0, 0.0, wz)

    # ---- DRIVE_STRAIGHT ----
    def _st_drive_straight(self, now, snap, schema_ok):
        """直走：保持航向（里程计 yaw 轻微修正防滑），直到 tag0 消失。"""
        if now - self.state_t > self.cfg.mission.max_approach_seconds:
            self.transition(ST_DONE, "直走达到时间上限")
            return

        if self.odom_yaw is not None and self.drive_start_yaw is None:
            self.drive_start_yaw = self.odom_yaw

        # tag0 消失判定（到达门口）。
        obs = self._get_tag(snap, TAG_DOCK, need_corners=False)
        seq = snap.seq
        if seq is not None and seq != self.approach_last_seq:
            self.approach_last_seq = seq
            if obs is None:
                self.approach_missing_frames += 1
                if self.approach_missing_frames >= self.cfg.navigation.loss_frames:
                    self.transition(ST_SWITCH_TILT, "tag0 连续 %d 帧消失，到达门口"
                                    % self.cfg.navigation.loss_frames)
                    return
            else:
                self.approach_missing_frames = 0

        # 航向保持：里程计 yaw 漂移则反向修正。
        wz = 0.0
        if self.odom_yaw is not None and self.drive_start_yaw is not None:
            drift = _wrap_pi(self.odom_yaw - self.drive_start_yaw)
            wz = _clamp(-0.8 * drift, -self.cfg.navigation.max_angular_z,
                        self.cfg.navigation.max_angular_z)
        self.publish(self.cfg.navigation.approach_speed, 0.0, wz)
        self._log_periodic(now, "DRIVE_STRAIGHT: vx=%.2f missing=%d/%d"
                           % (self.cfg.navigation.approach_speed,
                              self.approach_missing_frames,
                              self.cfg.navigation.loss_frames))

    # ---- ALIGN_TAG0 ----
    def _st_align_tag0(self, now, snap, schema_ok):
        if now - self.state_t > self.cfg.mission.max_align_seconds:
            self._restart_flow("对齐 tag0 超时")
            return

        obs = self._get_tag(snap, TAG_DOCK, need_corners=True)
        pose = None
        if obs is not None:
            pose = self._pose_of(obs, "0,0", self.cfg.perception.tag0_size_m)

        dx_px = obs.dx_px if obs is not None else None

        # tag0 不在前视画面：用里程计 yaw 反馈转车头朝向 tag0 方位角（可处理大角度）。
        if obs is None:
            self.center_stable_at = None
            if self.tag0_bearing is None:
                # 无朝向信息：等待后重启。
                if self.missing_since is None:
                    self.missing_since = now
                elif now - self.missing_since > 5.0:
                    self._restart_flow("tag0 丢失且无朝向信息")
                else:
                    self.publish()
                return

            if self.odom_yaw is not None:
                if self.turn_start_yaw is None:
                    self.turn_start_yaw = self.odom_yaw
                delta = _wrap_pi(self.odom_yaw - self.turn_start_yaw)
                remaining = _wrap_pi(self.tag0_bearing - delta)
                if abs(remaining) < math.radians(3.0):
                    self.publish()
                    self.turn_start_yaw = None
                    self.missing_since = now
                    return
                wz = _clamp(0.8 * remaining, -self.cfg.navigation.max_angular_z,
                            self.cfg.navigation.max_angular_z)
                self.publish(0.0, 0.0, wz)
            else:
                # 无里程计：按时间开环转（兜底）。
                speed = max(0.1, self.cfg.navigation.max_angular_z)
                duration = abs(self.tag0_bearing) / speed
                wz = math.copysign(speed, self.tag0_bearing)
                if now - self.state_t >= duration:
                    self.publish()
                    self.turn_start_yaw = None
                else:
                    self.publish(0.0, 0.0, wz)
            self._log_periodic(now, "ALIGN: 转车头朝向 tag0（方位 %.1f°）"
                               % math.degrees(self.tag0_bearing))
            return

        self.missing_since = None
        self.turn_start_yaw = None
        self.tag0_bearing = None  # 已可见，改由视觉伺服
        vx, vy, wz = self.controller.compute(dx_px, pose, MODE_ALIGN)

        aligned_yaw = pose is None or not pose.valid or abs(pose.yaw_error_deg) <= self.cfg.navigation.yaw_align_deg
        aligned_center = dx_px is None or abs(dx_px) <= self.cfg.navigation.center_align_px

        if aligned_yaw and aligned_center:
            self.publish()
            if self.center_stable_at is None:
                self.center_stable_at = now
            elif now - self.center_stable_at >= 0.45:
                self.transition(ST_APPROACH_TAG0, "tag0 已对齐，开始直走")
            return
        self.center_stable_at = None
        self.publish(vx, vy, wz)
        self._log_periodic(now, "ALIGN: dx=%.0f, yaw=%+.1f°"
                           % (dx_px or 0.0, pose.yaw_error_deg if pose else 0.0))

    # ---- APPROACH_TAG0 ----
    def _st_approach_tag0(self, now, snap, schema_ok):
        if now - self.state_t > self.cfg.mission.max_approach_seconds:
            self.transition(ST_DONE, "直走达到时间上限（按设计应已到门口）")
            return

        obs = self._get_tag(snap, TAG_DOCK, need_corners=True)
        pose = None
        if obs is not None:
            pose = self._pose_of(obs, "0,0", self.cfg.perception.tag0_size_m)
        dx_px = obs.dx_px if obs is not None else None

        # 按 /status 的 seq 计数“新帧”，判定 tag0 消失。
        seq = snap.seq
        if seq is not None and seq != self.approach_last_seq:
            self.approach_last_seq = seq
            if obs is None:
                self.approach_missing_frames += 1
                if self.approach_missing_frames >= self.cfg.navigation.loss_frames:
                    self.transition(ST_SWITCH_TILT, "tag0 连续 %d 帧消失，到达门口"
                                    % self.cfg.navigation.loss_frames)
                    return
            else:
                self.approach_missing_frames = 0

        vx, vy, wz = self.controller.compute(dx_px, pose, MODE_APPROACH)
        self.publish(vx, vy, wz)
        self._log_periodic(now, "APPROACH: vx=%.2f missing=%d/%d"
                           % (vx, self.approach_missing_frames,
                              self.cfg.navigation.loss_frames))

    # ---- SWITCH_TILT ----
    def _st_switch_tilt(self, now, snap, schema_ok):
        self.publish()
        if not self.state_acted:
            self.state_acted = True
            if self.dry_run:
                self.get_logger().info("[dry-run] 云台切前视上抬档 0,1")
            elif self.motion_enabled:
                self.gimbal.move("0,1")
        moving = self.gimbal.is_moving()
        if not moving and now - self.state_t >= self.cfg.gimbal.tilt_move_seconds:
            self.transition(ST_SEARCH_TAG1, "已切前视上抬档，搜索 tag1")

    # ---- SEARCH_TAG1 ----
    def _st_search_tag1(self, now, snap, schema_ok):
        if now - self.state_t > self.cfg.mission.max_search_tag1_seconds:
            self.transition(ST_FAIL, "搜索 tag1 超时")
            return
        obs = self._get_tag(snap, TAG_HEIGHT, need_corners=True)
        if obs is not None:
            pose = self._pose_of(obs, "0,1", self.cfg.perception.tag1_size_m)
            if pose is not None and pose.valid:
                self.publish()
                self.tag1_pose = pose
                ext = self._ext_for("0,1")
                self.tag1_relative_height_m = (
                    tag1_relative_height(ext, pose) if ext is not None else None)
                self.get_logger().info(
                    "tag1 解算：前向 %.2f m 左向 %.2f m 高 %.3f m，"
                    "相对相机高度 %.3f m"
                    % (pose.position_body[0], pose.position_body[1],
                       pose.position_body[2],
                       self.tag1_relative_height_m or 0.0))
                self.transition(ST_COLLECT_TAG1, "找到 tag1，持续前进并实时记录位姿")
                return
        # 未找到 tag1：缓慢前进继续搜索（门框较矮，需再往前钻进一点）。
        self.publish(self.cfg.navigation.search_tag1_speed, 0.0, 0.0)
        self._log_periodic(now, "SEARCH_TAG1: 未检测到 tag1，缓慢前进继续找")

    # ---- COLLECT_TAG1 ----
    def _st_collect_tag1(self, now, snap, schema_ok):
        """找到 tag1 后持续前进并实时记录位姿；tag1 消失则停车并自动倒车找回。"""
        if now - self.state_t > self.cfg.mission.max_collect_tag1_seconds:
            self.publish()
            self.transition(ST_DONE, "tag1 位姿采集达到时间上限")
            return

        obs = self._get_tag(snap, TAG_HEIGHT, need_corners=True)

        if self.collect_phase == "creep":
            if obs is not None:
                self.collect_missing_frames = 0
                pose = self._pose_of(obs, "0,1", self.cfg.perception.tag1_size_m)
                if pose is not None and pose.valid:
                    ext = self._ext_for("0,1")
                    rel_h = tag1_relative_height(ext, pose) if ext is not None else None
                    self._record_tag1_sample(now, pose, rel_h)
                self.publish(self.cfg.navigation.collect_tag1_speed, 0.0, 0.0)
            else:
                self.collect_missing_frames += 1
                if self.collect_missing_frames >= self.cfg.navigation.loss_frames:
                    # tag1 消失：停车，转倒车找回（不再盲走）。
                    self.publish()
                    self.collect_phase = "recover"
                    self.get_logger().warn("tag1 消失，停车并自动倒车找回")
                else:
                    self.publish(self.cfg.navigation.collect_tag1_speed, 0.0, 0.0)
        else:  # recover
            if obs is not None:
                self.collect_missing_frames = 0
                self.collect_phase = "creep"
                self.get_logger().info("tag1 已找回，恢复前进采集")
                self.publish()
            else:
                self.publish(-self.cfg.navigation.recover_tag1_speed, 0.0, 0.0)

        self._log_periodic(now, "COLLECT_TAG1[%s]: 已采集 %d 样本"
                           % (self.collect_phase, len(self.tag1_samples)))

    def _record_tag1_sample(self, now, pose, rel_h):
        """把当前 tag1 位姿写一条 JSONL 并立即落盘（进程被强杀也不丢）。"""
        if self._tag1_log_fh is None:
            log_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                   "..", "..", "log")
            os.makedirs(log_dir, exist_ok=True)
            stamp = time.strftime("%Y%m%d_%H%M%S")
            self._tag1_log_path = os.path.join(log_dir, "tag1_collect_%s.jsonl" % stamp)
            self._tag1_log_fh = open(self._tag1_log_path, "w", encoding="utf-8")
            self.get_logger().info("tag1 采集文件: %s" % self._tag1_log_path)
        sample = {
            "t": round(now - self.state_t, 3),
            "x": round(float(pose.position_body[0]), 4),
            "y": round(float(pose.position_body[1]), 4),
            "z": round(float(pose.position_body[2]), 4),
            "rel_height": round(float(rel_h), 4) if rel_h is not None else None,
        }
        self.tag1_samples.append(sample)
        self._tag1_log_fh.write(json.dumps(sample) + "\n")
        self._tag1_log_fh.flush()

    # ---- LIFT_TO_MAX ----
    def _st_lift_to_max(self, now, snap, schema_ok):
        self.publish()
        if not self.state_acted:
            self.state_acted = True
            if self.dry_run:
                self.get_logger().info("[dry-run] 升降机抬升到最高（占位脉宽）")
            elif self.motion_enabled:
                self.lift.to_max()
        if now - self.state_t >= self.cfg.lift.settle_seconds:
            self.transition(ST_DONE, "全流程完成")

    # ---- FAIL ----
    def _st_fail(self, now, snap, schema_ok):
        self.publish()

    def _log_periodic(self, now, msg):
        if now - self.last_info_at > 1.0:
            self.last_info_at = now
            self.get_logger().info(msg)

    # ------------------------------------------------------------------
    # 清理
    # ------------------------------------------------------------------
    def shutdown(self):
        self.poller.stop()
        for _ in range(8):
            self.publish()
            time.sleep(0.04)
        try:
            self.gimbal.close()
        except Exception as exc:
            self.get_logger().warn("关闭云台出错: %s" % exc)
        try:
            self.lift.stop()
        except Exception as exc:
            self.get_logger().warn("关闭升降机出错: %s" % exc)
        if self._tag1_log_fh is not None:
            try:
                self._tag1_log_fh.close()
            except Exception:
                pass
            self._tag1_log_fh = None
            self.get_logger().info("tag1 采集已保存: %s（%d 样本）"
                                   % (self._tag1_log_path, len(self.tag1_samples)))
