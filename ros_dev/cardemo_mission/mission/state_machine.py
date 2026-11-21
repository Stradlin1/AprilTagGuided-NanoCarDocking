#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""仅前视双 AprilTag 自动任务。

POWER_ON -> HOME -> SEARCH_TAG0 -> ALIGN_TAG0 -> APPROACH_TAG0
-> SWITCH_TILT -> SEARCH_TAG1 -> DOCK_TAG1 -> PASS_TAG1 -> ADVANCE_AFTER_TAG1 -> LIFT_TO_TARGET -> DONE

相机只使用 0,0 (水平前视) 和 0,1 (前视上抬)；不左右扫描。
默认 dry-run 只模拟状态转移；--no-motion 真实感知不驱动硬件；
--arm 才允许真实运动。所有实际运动须有鲜活且逐帧更新的 /status。
"""

from __future__ import annotations

import json
import math
import os
import time
from statistics import median
from typing import Optional

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from ..hardware.gimbal import Gimbal
from ..hardware.gpio_env import GpioEnv
from ..hardware.lift import Lift, load_lift_table, tag1_lift_target
from ..navigation.mecanum import (MODE_APPROACH, AlignmentSmoother,
                                  MecanumController, alignment_command)
from ..perception.apriltag_client import AprilTagClient
from ..perception.pose_estimator import estimate_tag_pose, load_all_extrinsics

POWER_ON = "POWER_ON"
HOME = "HOME"
SEARCH_TAG0 = "SEARCH_TAG0"
ALIGN_TAG0 = "ALIGN_TAG0"
APPROACH_TAG0 = "APPROACH_TAG0"
SWITCH_TILT = "SWITCH_TILT"
SEARCH_TAG1 = "SEARCH_TAG1"
DOCK_TAG1 = "DOCK_TAG1"
PASS_TAG1 = "PASS_TAG1"
ADVANCE_AFTER_TAG1 = "ADVANCE_AFTER_TAG1"
LIFT_TO_TARGET = "LIFT_TO_TARGET"
DONE = "DONE"
FAIL = "FAIL"

STATES = (POWER_ON, HOME, SEARCH_TAG0, ALIGN_TAG0, APPROACH_TAG0,
          SWITCH_TILT, SEARCH_TAG1, DOCK_TAG1, PASS_TAG1, ADVANCE_AFTER_TAG1, LIFT_TO_TARGET, DONE, FAIL)
SIM_STATES = (POWER_ON, HOME, SEARCH_TAG0, ALIGN_TAG0, APPROACH_TAG0,
              SWITCH_TILT, SEARCH_TAG1, DOCK_TAG1, PASS_TAG1, ADVANCE_AFTER_TAG1, LIFT_TO_TARGET, DONE)


def clamp(value, lo, hi):
    return max(lo, min(hi, value))


def _valid_number(x):
    return isinstance(x, (float, int)) and math.isfinite(x)


def load_dock_reference(path):
    """明确载入人工确认的 Tag1 停车位置，绝不使用猜测的目标位置。"""
    with open(path, "r", encoding="utf-8") as handle:
        raw = json.load(handle)
    if raw.get("gimbal_pose") != "0,1" or abs(float(raw.get("tag1_size_m", 0)) - 0.06) > 1e-6:
        raise ValueError("Tag1 停车参考的云台档位或 Tag 尺寸与本任务不符")
    xyz = raw["tag1_pose_body"]
    result = (float(xyz["x_forward_m"]), float(xyz["y_left_m"]),
              float(xyz["z_up_m"]))
    if not all(math.isfinite(x) for x in result) or result[0] <= 0:
        raise ValueError("停车参考位姿非法")
    return result


def docking_command(pose, target, cfg):
    """车体系误差 -> 有界麦轮速度；只控制 XY，Z 仅用于停车校验。

    观察值是 Tag 在车体系的位置：x 当前比目标大则前进；
    y 当前比目标大则向左横移。进入阈值后轴向速度归零。
    """
    x, y, z = pose.position_body
    if not all(_valid_number(v) for v in (x, y, z)):
        raise ValueError("Tag1 位姿含非有限数")
    ex, ey, ez = (x - target[0], y - target[1], z - target[2])
    within_xy = abs(ex) <= cfg.x_tolerance_m and abs(ey) <= cfg.y_tolerance_m
    within_z = abs(ez) <= cfg.z_tolerance_m
    vx = 0.0 if abs(ex) <= cfg.x_tolerance_m else clamp(
        cfg.kp_x * ex, -cfg.max_reverse_speed, cfg.max_forward_speed)
    vy = 0.0 if abs(ey) <= cfg.y_tolerance_m else clamp(
        cfg.kp_y * ey, -cfg.max_strafe_speed, cfg.max_strafe_speed)
    return vx, vy, within_xy, within_z, (ex, ey, ez)


class MissionNode(Node):
    def __init__(self, cfg, dry_run=False, arm=False, no_motion=False,
                 start_from: Optional[str] = None, skip_lift: bool = False,
                 skip_final_lift: bool = False):
        super().__init__("cardemo_mission")
        if arm and (dry_run or no_motion or start_from is not None):
            raise ValueError("实机 --arm 不允许 dry-run/no-motion/跳状态")
        if (skip_lift or skip_final_lift) and not arm:
            raise ValueError("--skip-lift / --skip-final-lift 仅供 --arm 实机测试使用")
        if skip_lift and skip_final_lift:
            raise ValueError("--skip-lift 与 --skip-final-lift 不可同时使用")
        self.cfg = cfg
        self.dry_run = bool(dry_run)
        self.arm = bool(arm)
        self.no_motion = bool(no_motion)
        self.skip_lift = bool(skip_lift)
        self.skip_final_lift = bool(skip_final_lift)
        self.motion_enabled = bool(arm and not dry_run and not no_motion)
        self.perception_enabled = not dry_run
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.sub_odom = self.create_subscription(
            Odometry, "/cardemo/odom/wheel/data_raw", self.on_odom,
            qos_profile_sensor_data)
        self.sub_imu = self.create_subscription(
            Imu, "/cardemo/imu/mpu6050/data_raw", self.on_imu,
            qos_profile_sensor_data)
        self.odom_yaw = None
        self.wheel_odom = None
        self.tag1_advance_origin = None
        self.last_imu_at = 0.0

        self.state = POWER_ON
        self.state_t = time.monotonic()
        self.created_at = self.state_t
        self.last_log = 0.0
        self.state_acted = False
        self.done_at = None
        self.last_seq = None
        self.last_seq_at = time.monotonic()
        self.search_tag0_count = 0
        self.search_tag1_count = 0
        self.aligned_since = None
        self.align_missing_since = None
        self.tag0_lost_frames = 0
        self.tag0_lost_at = None
        self.dock_last_sample_seq = None
        self.dock_bad_height_since = None
        self.dock_reference = None
        self.dock_z_samples = []
        self.final_lift_target = None
        self.lift_started_at = None
        self.pass_tag1_start_x = None
        self.pass_tag1_latest_x = None
        self.pass_tag1_last_seq = None
        self.pass_tag1_direction_verified = False
        self.pass_tag1_missing_count = 0
        self.pass_tag1_last_seen_at = None
        self.pass_tag1_forward_distance_cmd = 0.0
        self.pass_tag1_last_step_at = None
        self.extrinsics = {}
        self.last_cmd = (0.0, 0.0, 0.0)

        # 前置静态验证优先于任何真实 GPIO 操作。
        if self.perception_enabled:
            self.extrinsics = load_all_extrinsics(cfg, ("0,0", "0,1"))
            self.dock_reference = load_dock_reference(cfg.docking.reference_path)
        if self.motion_enabled and not (self.skip_lift or self.skip_final_lift):
            lift_cfg = cfg.lift
            self.lift_table = load_lift_table(lift_cfg.calibration_csv, lift_cfg.min_pulse_us,
                                              lift_cfg.max_pulse_us, lift_cfg.startup_pulse_us)
        self.poller = None
        self.env = GpioEnv(dry_run=not self.motion_enabled,
                           logger=self.get_logger().info)
        self.lift = Lift(cfg.lift, self.env, logger=self.get_logger().info)
        self.gimbal = Gimbal(cfg.gimbal, self.env, logger=self.get_logger().info)
        try:
            if not self.skip_lift:
                self.lift.start()
            self.gimbal.start()
        except Exception:
            try:
                self.gimbal.close()
            except Exception as exc:
                self.get_logger().warn(f"初始化失败时清理云台：{exc}")
            finally:
                if not self.skip_lift:
                    self.lift.stop()
            raise

        fx = (float(self.extrinsics["0,0"].K[0, 0]) if self.extrinsics
              else float(cfg.perception.image_width))
        cx = (float(self.extrinsics["0,0"].K[0, 2]) if self.extrinsics
              else float(cfg.perception.image_width) / 2)
        self.controller = MecanumController(cfg.navigation, fx, cx)
        self.align_smoother = AlignmentSmoother(
            window=cfg.navigation.align_filter_window,
            alpha=cfg.navigation.align_filter_alpha)
        if self.perception_enabled:
            self.poller = AprilTagClient(
                cfg.perception.april_status_url,
                cfg.perception.image_width, cfg.perception.image_height,
                cfg.perception.poll_period_sec,
                cfg.perception.http_timeout_sec,
                logger=self.get_logger().info)
            self.poller.start()

        if start_from == "LIFT_TO_MAX":
            start_from = LIFT_TO_TARGET
        if start_from is not None:
            if not dry_run and not no_motion:
                raise ValueError("断点启动仅用于无动作模式")
            if start_from not in SIM_STATES:
                raise ValueError("无效状态: %s" % start_from)
            self.state = start_from
            self.get_logger().warn("仅测试用跳状态: %s" % start_from)

        self.timer = self.create_timer(0.05, self.step)
        self.get_logger().info(
            "front-only mission: dry_run=%s no_motion=%s arm=%s skip_lift=%s skip_final_lift=%s"
            % (dry_run, no_motion, arm, skip_lift, skip_final_lift))

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        if math.isfinite(yaw):
            self.odom_yaw = yaw * self.cfg.navigation.odom_yaw_sign
        position = msg.pose.pose.position
        vx = msg.twist.twist.linear.x
        if all(math.isfinite(v) for v in (position.x, position.y, yaw, vx)):
            self.wheel_odom = (position.x, position.y, yaw, vx, time.monotonic())

    def on_imu(self, msg):
        if math.isfinite(msg.angular_velocity.z):
            self.last_imu_at = time.monotonic()

    def publish(self, vx=0., vy=0., wz=0.):
        if not self.motion_enabled:
            return
        cfg = self.cfg.navigation
        vx = clamp(float(vx), -cfg.max_linear_x, cfg.max_linear_x)
        vy = clamp(float(vy), -cfg.max_linear_y, cfg.max_linear_y)
        wz = clamp(float(wz), -cfg.max_angular_z, cfg.max_angular_z)
        self.last_cmd = (vx, vy, wz)
        message = Twist()
        message.linear.x, message.linear.y, message.angular.z = vx, vy, wz
        self.pub.publish(message)

    def transition(self, state, reason):
        if state not in STATES:
            raise ValueError("未知状态: %s" % state)
        self.publish()
        self.state = state
        self.state_t = time.monotonic()
        self.state_acted = False
        self.aligned_since = None
        self.align_missing_since = None
        self.get_logger().info("%s: %s" % (state, reason))
        if state == ALIGN_TAG0:
            self.align_smoother.reset()
        if state == SEARCH_TAG0:
            self.search_tag0_count = 0
        if state == SEARCH_TAG1:
            self.search_tag1_count = 0
        if state == APPROACH_TAG0:
            self.tag0_lost_frames = 0
            self.tag0_lost_at = None
        if state == DOCK_TAG1:
            self.dock_last_sample_seq = None
            self.dock_bad_height_since = None
            self.dock_z_samples.clear()
        if state == PASS_TAG1:
            self.pass_tag1_start_x = None
            self.pass_tag1_latest_x = None
            self.pass_tag1_last_seq = None
            self.pass_tag1_direction_verified = False
            self.pass_tag1_missing_count = 0
            self.pass_tag1_last_seen_at = None
            self.pass_tag1_forward_distance_cmd = 0.0
            self.pass_tag1_last_step_at = None
        if state == ADVANCE_AFTER_TAG1:
            self.tag1_advance_origin = None
        if state in (DONE, FAIL):
            self.done_at = self.state_t

    def _fresh(self, snap, now):
        if snap is None or snap.problem:
            return False, "AprilTag /status 连接或结构错误: %s" % (
                snap.problem if snap else "未连接")
        if now - snap.received_at > self.cfg.perception.max_status_age_sec:
            return False, "AprilTag /status 数据超时"
        if snap.seq is None:
            return False, "AprilTag /status 未提供帧号"
        if snap.seq != self.last_seq:
            self.last_seq = snap.seq
            self.last_seq_at = now
        elif now - self.last_seq_at > self.cfg.perception.max_frame_stall_sec:
            return False, "摄像头 seq 停止更新"
        if self.motion_enabled and self.count_subscribers("/cmd_vel") < 1:
            return False, "底盘 /cmd_vel 订阅者断开"
        return True, ""

    def _observe(self, snap, tag_id, pose_name):
        obs = snap.tags.get(tag_id)
        if obs is None or obs.corners_px is None:
            return None, None
        ext = self.extrinsics[pose_name]
        tag_size = (self.cfg.perception.tag0_size_m if tag_id == 0
                    else self.cfg.perception.tag1_size_m)
        pose = estimate_tag_pose(obs.corners_px, ext, tag_size)
        if not pose.valid:
            return None, None
        if not all(_valid_number(v) for v in pose.position_body):
            return None, None
        if not _valid_number(pose.yaw_error_deg):
            return None, None
        return obs, pose

    def _log_periodic(self, now, message):
        if now - self.last_log >= 1.0:
            self.last_log = now
            self.get_logger().info(message)

    def step(self):
        now = time.monotonic()
        if self.state in (DONE, FAIL):
            self.publish()
            if self.done_at is not None and now - self.done_at >= 0.6:
                if rclpy.ok():
                    rclpy.shutdown()
            return

        if self.dry_run:
            self._simulate(now)
            return

        snap = self.poller.snapshot()
        good, why = self._fresh(snap, now)
        if not good:
            self.publish()
            if self.state == POWER_ON and now - self.created_at < 5.0:
                return  # 服务发现宽限；期间必须保持静止
            self.transition(FAIL, why)
            return
        handler = getattr(self, "_st_" + self.state.lower())
        handler(now, snap)

    def _simulate(self, now):
        """离线推进状态，仅检查有限状态链；不会读取相机或触碰底盘。"""
        if now - self.state_t < 0.25:
            return
        idx = SIM_STATES.index(self.state)
        if idx + 1 < len(SIM_STATES):
            self.transition(SIM_STATES[idx + 1], "[dry-run] 自动推进")

    def _st_power_on(self, now, snap):
        self.publish()
        if now - self.created_at < 1.5:
            return
        self.transition(HOME, "云台回 0,0，升降机 Pin32 启动归位")

    def _st_home(self, now, snap):
        self.publish()
        if now - self.state_t > 8.0:
            self.transition(FAIL, "云台或升降机回零超时")
            return
        if not self.state_acted:
            self.state_acted = True
            if self.motion_enabled:
                self.gimbal.to_forward()
                if self.skip_lift:
                    self.get_logger().warn(
                        "[skip-lift] 升降机保持当前机械位置，不发送任何升降脉冲")
                else:
                    self.lift.to_startup()  # 先发 500us，然后保持停车等待归位
                    self.get_logger().warn(
                        "升降机已发送 %.1f us 初始化脉宽；无高度反馈，需目视确认"
                        % self.cfg.lift.startup_pulse_us)
            else:
                self.get_logger().info("[no-motion] 不操作升降机或云台")
        if not self.gimbal.is_moving() and now - self.state_t >= (
                self.cfg.lift.settle_seconds + self.cfg.gimbal.tilt_move_seconds):
            self.transition(SEARCH_TAG0, "归位完成，前视静止搜索 Tag0")

    def _st_search_tag0(self, now, snap):
        self.publish()
        if now - self.state_t > self.cfg.mission.max_search_tag0_seconds:
            self.transition(FAIL, "前视搜索 Tag0 超时（不进行左右扫描）")
            return
        obs, pose = self._observe(snap, 0, "0,0")
        if snap.seq != getattr(self, "_tag0_confirm_seq", None):
            self._tag0_confirm_seq = snap.seq
            self.search_tag0_count = self.search_tag0_count + 1 if pose else 0
        if self.search_tag0_count >= self.cfg.mission.tag0_confirm_frames:
            self.transition(ALIGN_TAG0, "连续确认 Tag0，开始横移与旋转对齐")

    def _st_align_tag0(self, now, snap):
        if now - self.state_t > self.cfg.mission.max_align_seconds:
            self.transition(FAIL, "Tag0 对齐超时")
            return
        obs, pose = self._observe(snap, 0, "0,0")
        if pose is None:
            self.aligned_since = None
            if self.align_missing_since is None:
                self.align_missing_since = now
            elif now - self.align_missing_since > 0.6:
                self.transition(FAIL, "对齐期间 Tag0 丢失")
                return
            self.publish()
            return
        self.align_missing_since = None
        # 只用新帧更新滤波；原始 PnP 朝向抖动不立即改变底盘指令。
        y, yaw = self.align_smoother.update(
            snap.seq, pose.lateral_m, pose.yaw_error_deg)
        yaw_ok = abs(yaw) <= self.cfg.navigation.yaw_align_deg
        lateral_ok = abs(y) <= self.cfg.navigation.lateral_align_m
        if yaw_ok and lateral_ok:
            if self.aligned_since is None:
                self.aligned_since = now
            elif now - self.aligned_since >= 0.45:
                self.transition(APPROACH_TAG0, "Tag0 滤波对齐完成，进入前进")
                return
            self.publish()
            return
        self.aligned_since = None
        vx, vy, wz, phase = alignment_command(y, yaw, self.cfg.navigation)
        self.publish(vx, vy, wz)
        self._log_periodic(
            now, "ALIGN[%s]: raw_y=%+.3f filt_y=%+.3f m "
                 "raw_yaw=%+.1f filt_yaw=%+.1f deg cmd(vy=%+.3f,wz=%+.3f)"
                 % (phase, pose.lateral_m, y,
                    pose.yaw_error_deg, yaw, vy, wz))

    def _st_approach_tag0(self, now, snap):
        if now - self.state_t > self.cfg.mission.max_approach_seconds:
            self.transition(FAIL, "Tag0 接近超时，无法判定已到达")
            return
        obs, pose = self._observe(snap, 0, "0,0")
        if snap.seq != getattr(self, "_approach_seq", None):
            self._approach_seq = snap.seq
            if obs is None:
                self.tag0_lost_frames += 1
                if self.tag0_lost_at is None:
                    self.tag0_lost_at = now
            else:
                self.tag0_lost_frames = 0
                self.tag0_lost_at = None

        if self.tag0_lost_frames >= self.cfg.navigation.loss_frames:
            self.transition(SWITCH_TILT, "Tag0 连续新帧消失，停止前进并切 0,1")
            return

        if pose is None:
            # 连续新帧丢失用于判断已越过 Tag0；判定期间停车，绝不盲冲。
            self.publish()
            return

        vx, vy, wz = self.controller.compute(obs.dx_px, pose, MODE_APPROACH)
        self.publish(vx, vy, wz)
        self._log_periodic(now, "APPROACH: x=%.3fm y=%+.3fm"
                           % (pose.position_body[0], pose.position_body[1]))

    def _st_switch_tilt(self, now, snap):
        self.publish()
        if now - self.state_t > 5.0:
            self.transition(FAIL, "云台上抬档切换超时")
            return
        if not self.state_acted:
            self.state_acted = True
            if self.motion_enabled:
                self.gimbal.move("0,1")
            else:
                self.get_logger().info("[no-motion] 人工确认云台已切 0,1")
        if not self.gimbal.is_moving() and now - self.state_t >= (
                self.cfg.gimbal.tilt_move_seconds + 0.25):
            self.transition(SEARCH_TAG1, "上抬完成，寻找 Tag1")

    def _st_search_tag1(self, now, snap):
        if now - self.state_t > self.cfg.mission.max_search_tag1_seconds:
            self.transition(FAIL, "搜索 Tag1 超时")
            return
        obs, pose = self._observe(snap, 1, "0,1")
        if snap.seq != getattr(self, "_tag1_confirm_seq", None):
            self._tag1_confirm_seq = snap.seq
            self.search_tag1_count = self.search_tag1_count + 1 if pose else 0
        if self.search_tag1_count >= self.cfg.mission.tag1_confirm_frames:
            self.transition(DOCK_TAG1, "连续确认 Tag1，按停车参考位姿闭环接近")
            return
        if pose is not None:
            # 只要 Tag1 已进入视野就先停车；确认两帧之前不再继续冲近目标。
            self.publish()
            self._log_periodic(now, "SEARCH_TAG1: 首次发现 Tag1，停车等待连续确认")
            return
        # 摄像头已上抬到 0,1；只在 Tag1 完全不可见时以设定速度直行搜寻。
        # 仍受 max_search_tag1_seconds 和每帧有效性/底盘订阅者看门狗约束。
        self.publish(self.cfg.navigation.search_tag1_speed)
        self._log_periodic(now, "SEARCH_TAG1: 直行寻找 Tag1 vx=%.3f m/s"
                           % self.cfg.navigation.search_tag1_speed)

    def _st_dock_tag1(self, now, snap):
        if now - self.state_t > self.cfg.mission.max_dock_tag1_seconds:
            self.transition(FAIL, "Tag1 位姿对接超时")
            return
        obs, pose = self._observe(snap, 1, "0,1")
        if pose is None:
            self.publish()
            self.dock_z_samples.clear()
            if not hasattr(self, "_tag1_missing_at") or self._tag1_missing_at is None:
                self._tag1_missing_at = now
            elif now - self._tag1_missing_at >= self.cfg.docking.lost_timeout_sec:
                self.transition(FAIL, "Tag1 对位时丢失（不倒车盲找）")
            return
        self._tag1_missing_at = None
        try:
            vx, vy, xy_ok, z_ok, error = docking_command(
                pose, self.dock_reference, self.cfg.docking)
        except ValueError as exc:
            self.transition(FAIL, str(exc))
            return
        if not z_ok:
            self.publish()
            self.dock_z_samples.clear()
            if self.dock_bad_height_since is None:
                self.dock_bad_height_since = now
            elif now - self.dock_bad_height_since > self.cfg.docking.bad_height_timeout_sec:
                self.transition(FAIL, "Tag1 高度与参考差异过大，检查外参和实物位置")
            return
        self.dock_bad_height_since = None
        if snap.seq != self.dock_last_sample_seq:
            self.dock_last_sample_seq = snap.seq
            if xy_ok:
                self.dock_z_samples.append(pose.position_body[2])
            else:
                self.dock_z_samples.clear()
        if xy_ok:
            self.publish()
            if len(self.dock_z_samples) >= self.cfg.docking.stable_frames:
                if self.motion_enabled and not (self.skip_lift or self.skip_final_lift):
                    tag1_z_m = median(self.dock_z_samples)
                    datum_mm = self.cfg.lift.height_datum_above_ground_mm
                    self.final_lift_target = tag1_lift_target(self.lift_table, tag1_z_m, datum_mm)
                    target, height, pulse = self.final_lift_target
                    log = self.get_logger()
                    message = (f"Tag1 离地 {tag1_z_m * 1000:.1f} mm − 升降台基准 {datum_mm:.1f} mm "
                               f"− 预留 30 mm = 目标 {target:.1f} mm，"
                               f"最近实测档 {height:.1f} mm / {pulse:.0f} µs")
                    if self.lift_table[0][0] <= target <= self.lift_table[-1][0]:
                        log.info(message)
                    else:
                        log.warn("目标超出实测行程：" + message)
                self.transition(PASS_TAG1, "Tag1 定点对位完成，准备验证正向并继续到标签消失")
            return
        self.publish(vx, vy)
        self._log_periodic(now, "DOCK: dx=%+.3f dy=%+.3f dz=%+.3f [m]" % error)

    def _st_pass_tag1(self, now, snap):
        """Tag1 已精准对位后继续前行，直到标签消失；先通过视觉 x 趋势确认前进。

        失去 Tag1 的第一帧就停车，再确认后进入短距离补进。
        设定超时和有界的指令位移估计（不是里程计实测距离）。
        """
        cfg = self.cfg.navigation
        elapsed = now - self.state_t
        if elapsed > cfg.tag1_pass_max_seconds:
            self.transition(FAIL, "Tag1 继续前进超时，已停车")
            return
        # 只根据已下发的正向指令累计保守位移；无编码器保障，不作为真实里程。
        if self.pass_tag1_last_step_at is not None:
            dt = max(0.0, min(0.1, now - self.pass_tag1_last_step_at))
            self.pass_tag1_forward_distance_cmd += max(0.0, self.last_cmd[0]) * dt
        self.pass_tag1_last_step_at = now
        if self.pass_tag1_forward_distance_cmd >= cfg.tag1_pass_max_commanded_m:
            self.transition(FAIL, "Tag1 继续前进达到指令距离上限，标签仍未消失")
            return

        obs, pose = self._observe(snap, 1, "0,1")
        # 仅不同相机帧用于确认，避免重复计入同一张图。
        if snap.seq != self.pass_tag1_last_seq:
            self.pass_tag1_last_seq = snap.seq
            if pose is None:
                self.pass_tag1_missing_count += 1
            else:
                self.pass_tag1_missing_count = 0
                x = pose.position_body[0]
                if x <= 0:
                    self.transition(FAIL, "Tag1 已位于车体后方，停车")
                    return
                if self.pass_tag1_start_x is None:
                    self.pass_tag1_start_x = x
                self.pass_tag1_latest_x = x
                self.pass_tag1_last_seen_at = now
                if x <= self.pass_tag1_start_x - cfg.tag1_pass_min_forward_progress_m:
                    self.pass_tag1_direction_verified = True

        if pose is None:
            # 不在失明情况下继续开；Tag1 消失的第一帧就先停止。
            self.publish()
            if self.pass_tag1_direction_verified and (
                    self.pass_tag1_missing_count >= cfg.tag1_pass_loss_frames):
                self.transition(ADVANCE_AFTER_TAG1, "Tag1 连续新帧消失，停车后准备前进 3 cm")
            elif self.pass_tag1_missing_count >= cfg.tag1_pass_loss_frames:
                self.transition(FAIL, "Tag1 消失前尚未确认正向接近，停车")
            return

        if not self.pass_tag1_direction_verified and (
                elapsed >= cfg.tag1_pass_verify_seconds):
            self.transition(FAIL, "向前指令未使 Tag1 距离显著减小，方向验证失败")
            return

        speed = (cfg.tag1_pass_verify_speed if not self.pass_tag1_direction_verified
                 else cfg.tag1_pass_speed)
        self.publish(speed, 0.0, 0.0)
        self._log_periodic(now,
            "PASS_TAG1: x=%.3f m verified=%s cmd_vx=%.3f m/s issued_distance=%.3f m"
            % (self.pass_tag1_latest_x, self.pass_tag1_direction_verified,
               speed, self.pass_tag1_forward_distance_cmd))

    def _st_advance_after_tag1(self, now, snap):
        """从确认停车的位置起，用轮速里程计测量 3 cm 纵向补进。"""
        if not self.motion_enabled:
            self.transition(LIFT_TO_TARGET, "仅验证状态机，跳过 3 cm 实际运动")
            return
        if now - self.state_t >= 3.0:
            self.transition(FAIL, "Tag1 后补进 3 cm 超时，已停车")
            return
        if self.wheel_odom is None or now - self.wheel_odom[4] > 0.25:
            self.transition(FAIL, "Tag1 后补进需要实时轮速里程计，已停车")
            return

        x, y, yaw, vx, _ = self.wheel_odom
        if self.tag1_advance_origin is None:
            if abs(vx) > 0.01:
                self.publish()
                return
            self.tag1_advance_origin = (x, y, yaw)

        x0, y0, yaw0 = self.tag1_advance_origin
        progress = (x - x0) * math.cos(yaw0) + (y - y0) * math.sin(yaw0)
        if progress >= 0.03:
            self.transition(LIFT_TO_TARGET, f"Tag1 后已补进 {progress * 100:.1f} cm，停车")
        elif progress < -0.01:
            self.transition(FAIL, "Tag1 后补进方向异常，已停车")
        else:
            self.publish(min(0.04, self.cfg.navigation.tag1_pass_speed), 0.0, 0.0)

    def _st_lift_to_target(self, now, snap):
        self.publish()
        if self.skip_lift or self.skip_final_lift:
            reason = ("[skip-lift] 不操作升降机构" if self.skip_lift
                      else "[skip-final-lift] 跳过最终查表抬升")
            self.transition(DONE, reason)
            return
        if now - self.state_t > self.cfg.mission.max_lift_seconds:
            self.transition(FAIL, "升降台等待停车或抬升超时")
            return
        if self.lift_started_at is None:
            if self.motion_enabled:
                if self.final_lift_target is None:
                    self.transition(FAIL, "未记录 Tag1 稳定位姿，无法查表抬升")
                    return
                if self.wheel_odom is None or now - self.wheel_odom[4] > 0.25:
                    self.transition(FAIL, "缺少实时轮速里程计，无法确认底盘已停稳")
                    return
                _, _, _, vx, observed_at = self.wheel_odom
                if observed_at <= self.state_t or abs(vx) > 0.01:
                    return
                target, height, pulse = self.final_lift_target
                self.lift.move_to_pulse(pulse)
                self.get_logger().info(
                    f"升降台输出 {pulse:.0f} µs：实测档 {height:.1f} mm，目标 {target:.1f} mm")
            else:
                self.get_logger().info("[no-motion] 仅模拟最终抬升")
            self.lift_started_at = now
        elif now - self.lift_started_at >= self.cfg.lift.settle_seconds:
            self.transition(DONE, "停车并发出目标档 PWM，等待结束；未检测实际高度")

    def shutdown(self):
        try:
            if rclpy.ok():
                for _ in range(9):
                    self.publish()
                    time.sleep(0.04)
        finally:
            try:
                if self.poller is not None:
                    self.poller.stop()
            finally:
                try:
                    self.gimbal.close()
                finally:
                    if not self.skip_lift:
                        self.lift.stop()
