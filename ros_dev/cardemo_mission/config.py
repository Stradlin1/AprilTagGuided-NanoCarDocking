#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""配置加载与校验。

从 YAML（默认 config/mission.yaml）读入，转换为不可变 dataclass，
并对实机必需字段做安全校验。dry-run 只要求结构正确，不要求硬件参数。
"""

from __future__ import annotations

import math
import os
from dataclasses import dataclass, field
from typing import Any, Dict, Optional


@dataclass(frozen=True)
class LiftConfig:
    pin_board: int = 32
    pwm_hz: int = 50
    ref_pulse_us: float = 1500.0
    ref_height_mm: float = 60.0
    mm_per_100us: float = 3.0
    cnf_addr: str = "0x6000d504"
    cnf_bit: int = 0
    scan_pulse_us: float = 1500.0
    # 每次启动任务时发送到升降机 Pin32 的归位脉宽，未经实车验证不等于机械限位。
    startup_pulse_us: float = 500.0
    max_pulse_us: Optional[float] = None
    min_pulse_us: Optional[float] = None
    calibrated: bool = False  # 人工确认最高/最低均经过实车行程测量
    calibration_csv: str = ""
    height_datum_above_ground_mm: float = 250.0
    settle_seconds: float = 2.0

    def height_cm_to_pulse_us(self, height_cm: float) -> float:
        height_mm = height_cm * 10.0
        return self.ref_pulse_us + (height_mm - self.ref_height_mm) * 100.0 / self.mm_per_100us


@dataclass(frozen=True)
class GimbalPose:
    pan_us: float
    tilt_us: float


@dataclass(frozen=True)
class GimbalConfig:
    pan_pin: int = 33
    tilt_pin: int = 18
    pwm_hz: int = 50
    period_sec: float = 0.020
    tilt_move_seconds: float = 1.2
    pan_clear_addr: str = "0x6000d100"
    pan_clear_bit: int = 0x40
    poses: Dict[str, GimbalPose] = field(default_factory=dict)
    scan_order: tuple = ("0,0",)
    scan_hold_seconds: float = 1.0


@dataclass(frozen=True)
class PerceptionConfig:
    april_status_url: str = "http://127.0.0.1:8080/status"
    image_width: float = 1920.0
    image_height: float = 1080.0
    poll_period_sec: float = 0.10
    http_timeout_sec: float = 0.28
    max_status_age_sec: float = 0.6
    max_frame_stall_sec: float = 1.5
    tag0_size_m: float = 0.10
    tag1_size_m: float = 0.06
    extrinsics_root: str = "/cardemo/biaoding/camera_extrinsics/easy_extrinsics/result_vertical"
    pose_to_dir: Dict[str, str] = field(default_factory=dict)


@dataclass(frozen=True)
class NavigationConfig:
    max_linear_x: float = 0.08
    max_linear_y: float = 0.08
    max_angular_z: float = 0.25
    approach_speed: float = 0.06
    search_tag1_speed: float = 0.06
    collect_tag1_speed: float = 0.02
    recover_tag1_speed: float = 0.03
    yaw_align_deg: float = 3.0
    center_align_px: float = 15.0
    lateral_align_m: float = 0.03
    k_yaw: float = 0.8
    k_strafe: float = 0.4
    align_max_linear_y: float = 0.05
    align_max_angular_z: float = 0.07
    align_k_yaw: float = 0.5
    align_k_strafe: float = 0.4
    align_filter_alpha: float = 0.30
    align_filter_window: int = 5
    # Tag1 对位后向前通过：先验证实际 Tag1 距离变近，再继续直到 Tag1 消失。
    tag1_pass_verify_speed: float = 0.025
    tag1_pass_speed: float = 0.04
    tag1_pass_min_forward_progress_m: float = 0.012
    tag1_pass_verify_seconds: float = 2.0
    tag1_pass_max_seconds: float = 7.0
    tag1_pass_max_commanded_m: float = 0.22
    tag1_pass_loss_frames: int = 4
    loss_frames: int = 4
    blind_seconds: float = 0.55
    odom_yaw_sign: float = 1.0


@dataclass(frozen=True)
class DockingConfig:
    """Tag1 定点停车闭环参数（目标位姿存放于独立 JSON）。"""
    reference_path: str = "/cardemo/ros_dev/log/tag1_stop_reference.json"
    x_tolerance_m: float = 0.025
    y_tolerance_m: float = 0.030
    z_tolerance_m: float = 0.080
    stable_frames: int = 4
    kp_x: float = 0.6
    kp_y: float = 0.5
    max_forward_speed: float = 0.035
    max_reverse_speed: float = 0.025
    max_strafe_speed: float = 0.045
    min_command_speed: float = 0.010
    lost_timeout_sec: float = 0.6
    bad_height_timeout_sec: float = 1.0


@dataclass(frozen=True)
class MissionConfig:
    max_search_tag0_seconds: float = 30.0
    max_align_seconds: float = 25.0
    max_approach_seconds: float = 25.0
    max_search_tag1_seconds: float = 15.0
    max_dock_tag1_seconds: float = 35.0
    max_lift_seconds: float = 10.0
    tag0_confirm_frames: int = 2
    tag1_confirm_frames: int = 2


@dataclass(frozen=True)
class Config:
    lift: LiftConfig
    gimbal: GimbalConfig
    perception: PerceptionConfig
    navigation: NavigationConfig
    docking: DockingConfig
    mission: MissionConfig
    source_path: str = ""


def _num(value: Any, default: float) -> float:
    if value is None:
        return default
    x = float(value)
    if not math.isfinite(x):
        raise ValueError("配置数值必须是有限数: %r" % (value,))
    return x


def _pose_dict(raw: Any) -> Dict[str, GimbalPose]:
    result = {}
    for name, spec in (raw or {}).items():
        result[str(name)] = GimbalPose(pan_us=float(spec["pan_us"]), tilt_us=float(spec["tilt_us"]))
    return result


def load(path: str) -> Config:
    """从 YAML 加载配置。缺 PyYAML 时报错并给出安装提示。"""
    try:
        import yaml
    except ImportError as exc:
        raise RuntimeError(
            "缺少 PyYAML（ROS2 环境通常已安装）。安装：pip install pyyaml。原始错误: %s" % exc
        ) from exc

    with open(path, "r", encoding="utf-8") as handle:
        raw = yaml.safe_load(handle) or {}

    lift = raw.get("lift", {})
    gimbal = raw.get("gimbal", {})
    perception = raw.get("perception", {})
    navigation = raw.get("navigation", {})
    docking = raw.get("docking", {})
    mission = raw.get("mission", {})

    cfg = Config(
        lift=LiftConfig(
            pin_board=int(lift.get("pin_board", 32)),
            pwm_hz=int(lift.get("pwm_hz", 50)),
            ref_pulse_us=_num(lift.get("ref_pulse_us"), 1500.0),
            ref_height_mm=_num(lift.get("ref_height_mm"), 60.0),
            mm_per_100us=_num(lift.get("mm_per_100us"), 3.0),
            cnf_addr=str(lift.get("cnf_addr", "0x6000d504")),
            cnf_bit=int(lift.get("cnf_bit", 0)),
            scan_pulse_us=_num(lift.get("scan_pulse_us"), 1500.0),
            startup_pulse_us=_num(lift.get("startup_pulse_us"), 500.0),
            max_pulse_us=_num(lift.get("max_pulse_us"), None) if lift.get("max_pulse_us") is not None else None,
            min_pulse_us=_num(lift.get("min_pulse_us"), None) if lift.get("min_pulse_us") is not None else None,
            settle_seconds=_num(lift.get("settle_seconds"), 2.0),
            calibrated=bool(lift.get("calibrated", False)),
            calibration_csv=os.path.abspath(os.path.join(os.path.dirname(path), lift["calibration_csv"]))
            if lift.get("calibration_csv") else "",
            height_datum_above_ground_mm=_num(lift.get("height_datum_above_ground_mm"), 250.0),
        ),
        gimbal=GimbalConfig(
            pan_pin=int(gimbal.get("pan_pin", 33)),
            tilt_pin=int(gimbal.get("tilt_pin", 18)),
            pwm_hz=int(gimbal.get("pwm_hz", 50)),
            period_sec=_num(gimbal.get("period_sec"), 0.020),
            tilt_move_seconds=_num(gimbal.get("tilt_move_seconds"), 1.2),
            pan_clear_addr=str(gimbal.get("pan_clear_addr", "0x6000d100")),
            pan_clear_bit=int(gimbal.get("pan_clear_bit", 0x40)),
            poses=_pose_dict(gimbal.get("poses")),
            scan_order=tuple(gimbal.get("scan_order", ["0,0"])),
            scan_hold_seconds=_num(gimbal.get("scan_hold_seconds"), 1.0),
        ),
        perception=PerceptionConfig(
            april_status_url=str(perception.get("april_status_url", "http://127.0.0.1:8080/status")),
            image_width=_num(perception.get("image_width"), 1920.0),
            image_height=_num(perception.get("image_height"), 1080.0),
            poll_period_sec=_num(perception.get("poll_period_sec"), 0.10),
            http_timeout_sec=_num(perception.get("http_timeout_sec"), 0.28),
            max_status_age_sec=_num(perception.get("max_status_age_sec"), 0.6),
            max_frame_stall_sec=_num(perception.get("max_frame_stall_sec"), 1.5),
            tag0_size_m=_num(perception.get("tag0_size_m"), 0.10),
            tag1_size_m=_num(perception.get("tag1_size_m"), 0.06),
            extrinsics_root=str(perception.get("extrinsics_root", "")),
            pose_to_dir={str(k): str(v) for k, v in (perception.get("pose_to_dir") or {}).items()},
        ),
        navigation=NavigationConfig(
            max_linear_x=_num(navigation.get("max_linear_x"), 0.08),
            max_linear_y=_num(navigation.get("max_linear_y"), 0.08),
            max_angular_z=_num(navigation.get("max_angular_z"), 0.25),
            approach_speed=_num(navigation.get("approach_speed"), 0.06),
            search_tag1_speed=_num(navigation.get("search_tag1_speed"), 0.06),
            collect_tag1_speed=_num(navigation.get("collect_tag1_speed"), 0.02),
            recover_tag1_speed=_num(navigation.get("recover_tag1_speed"), 0.03),
            yaw_align_deg=_num(navigation.get("yaw_align_deg"), 3.0),
            center_align_px=_num(navigation.get("center_align_px"), 15.0),
            lateral_align_m=_num(navigation.get("lateral_align_m"), 0.03),
            k_yaw=_num(navigation.get("k_yaw"), 0.8),
            k_strafe=_num(navigation.get("k_strafe"), 0.4),
            align_max_linear_y=_num(navigation.get("align_max_linear_y"), 0.05),
            align_max_angular_z=_num(navigation.get("align_max_angular_z"), 0.07),
            align_k_yaw=_num(navigation.get("align_k_yaw"), 0.5),
            align_k_strafe=_num(navigation.get("align_k_strafe"), 0.4),
            align_filter_alpha=_num(navigation.get("align_filter_alpha"), 0.30),
            align_filter_window=int(navigation.get("align_filter_window", 5)),
            tag1_pass_verify_speed=_num(navigation.get("tag1_pass_verify_speed"), 0.025),
            tag1_pass_speed=_num(navigation.get("tag1_pass_speed"), 0.04),
            tag1_pass_min_forward_progress_m=_num(navigation.get("tag1_pass_min_forward_progress_m"), 0.012),
            tag1_pass_verify_seconds=_num(navigation.get("tag1_pass_verify_seconds"), 2.0),
            tag1_pass_max_seconds=_num(navigation.get("tag1_pass_max_seconds"), 7.0),
            tag1_pass_max_commanded_m=_num(navigation.get("tag1_pass_max_commanded_m"), 0.22),
            tag1_pass_loss_frames=int(navigation.get("tag1_pass_loss_frames", 4)),
            loss_frames=int(navigation.get("loss_frames", 4)),
            blind_seconds=_num(navigation.get("blind_seconds"), 0.55),
            odom_yaw_sign=_num(navigation.get("odom_yaw_sign"), 1.0),
        ),
        docking=DockingConfig(
            reference_path=str(docking.get("reference_path", "/cardemo/ros_dev/log/tag1_stop_reference.json")),
            x_tolerance_m=_num(docking.get("x_tolerance_m"), 0.025),
            y_tolerance_m=_num(docking.get("y_tolerance_m"), 0.030),
            z_tolerance_m=_num(docking.get("z_tolerance_m"), 0.080),
            stable_frames=int(docking.get("stable_frames", 4)),
            kp_x=_num(docking.get("kp_x"), 0.6),
            kp_y=_num(docking.get("kp_y"), 0.5),
            max_forward_speed=_num(docking.get("max_forward_speed"), 0.035),
            max_reverse_speed=_num(docking.get("max_reverse_speed"), 0.025),
            max_strafe_speed=_num(docking.get("max_strafe_speed"), 0.045),
            min_command_speed=_num(docking.get("min_command_speed"), 0.010),
            lost_timeout_sec=_num(docking.get("lost_timeout_sec"), 0.6),
            bad_height_timeout_sec=_num(docking.get("bad_height_timeout_sec"), 1.0),
        ),
        mission=MissionConfig(
            max_search_tag0_seconds=_num(mission.get("max_search_tag0_seconds"), 30.0),
            max_align_seconds=_num(mission.get("max_align_seconds"), 25.0),
            max_approach_seconds=_num(mission.get("max_approach_seconds"), 25.0),
            max_search_tag1_seconds=_num(mission.get("max_search_tag1_seconds"), 15.0),
            max_dock_tag1_seconds=_num(mission.get("max_dock_tag1_seconds"), 35.0),
            max_lift_seconds=_num(mission.get("max_lift_seconds"), 10.0),
            tag0_confirm_frames=int(mission.get("tag0_confirm_frames", 2)),
            tag1_confirm_frames=int(mission.get("tag1_confirm_frames", 2)),
        ),
        source_path=path,
    )
    validate(cfg)
    return cfg


def validate(cfg: Config) -> None:
    if "0,0" not in cfg.gimbal.poses or "0,1" not in cfg.gimbal.poses:
        raise ValueError("前视任务必须配置云台 0,0 和 0,1 档")
    for name in cfg.gimbal.scan_order:
        if name not in cfg.gimbal.poses:
            raise ValueError("gimbal.scan_order 包含未知档位: %s" % name)
    if cfg.perception.tag0_size_m <= 0 or cfg.perception.tag1_size_m <= 0:
        raise ValueError("Tag 物理边长必须 > 0")
    if cfg.perception.image_width <= 0 or cfg.perception.image_height <= 0:
        raise ValueError("相机宽高必须 > 0")
    if not (0 < cfg.perception.max_status_age_sec < cfg.perception.max_frame_stall_sec):
        raise ValueError("感知超时必须满足 0 < max_status_age_sec < max_frame_stall_sec")
    if min(cfg.navigation.max_linear_x, cfg.navigation.max_linear_y,
           cfg.navigation.max_angular_z, cfg.navigation.lateral_align_m) <= 0:
        raise ValueError("导航速度上限与横向对齐阈值必须 > 0")
    n = cfg.navigation
    if not (0 < n.tag1_pass_verify_speed <= n.tag1_pass_speed <= n.max_linear_x
            and 0 < n.tag1_pass_min_forward_progress_m <= 0.1
            and 0 < n.tag1_pass_verify_seconds < n.tag1_pass_max_seconds
            and 0 < n.tag1_pass_max_commanded_m <= 0.50
            and 2 <= n.tag1_pass_loss_frames <= 20):
        raise ValueError("Tag1 正向验证/通过速度、时间或距离上限非法")
    if not (0 < n.search_tag1_speed <= n.max_linear_x):
        raise ValueError("Tag1 搜索速度须在 (0, max_linear_x] 内")
    if not (0 < n.align_max_linear_y <= n.max_linear_y
            and 0 < n.align_max_angular_z <= n.max_angular_z
            and n.align_k_yaw > 0 and n.align_k_strafe > 0
            and 0 < n.align_filter_alpha <= 1
            and 1 <= n.align_filter_window <= 15):
        raise ValueError("Tag0 ALIGN 限速/增益/滤波参数非法")
    if not (0 < cfg.lift.startup_pulse_us < 20000):
        raise ValueError("升降机初始化脉宽须在 (0, 20000) µs；此范围不表示机械安全")
    if cfg.lift.height_datum_above_ground_mm < 0:
        raise ValueError("lift.height_datum_above_ground_mm 必须大于或等于 0")
    pulse_min, pulse_max = cfg.lift.min_pulse_us, cfg.lift.max_pulse_us
    if pulse_min is not None and pulse_max is not None:
        if not (0 < pulse_min < pulse_max < 20000):
            raise ValueError("升降机须满足 0 < min_pulse_us < max_pulse_us < 20000")
    d = cfg.docking
    if not d.reference_path:
        raise ValueError("docking.reference_path 不能为空")
    positive = [d.x_tolerance_m, d.y_tolerance_m, d.z_tolerance_m, d.kp_x,
                d.kp_y, d.max_forward_speed, d.max_reverse_speed,
                d.max_strafe_speed, d.min_command_speed,
                d.lost_timeout_sec, d.bad_height_timeout_sec]
    if any(value <= 0 for value in positive) or d.stable_frames < 2:
        raise ValueError("Tag1 对位阈值/速度/超时须大于零，stable_frames 至少为 2")
    if d.max_forward_speed > cfg.navigation.max_linear_x or \
       d.max_reverse_speed > cfg.navigation.max_linear_x or \
       d.max_strafe_speed > cfg.navigation.max_linear_y:
        raise ValueError("Tag1 对位速度不能超过底盘速度限制")
    if d.min_command_speed > min(d.max_forward_speed, d.max_reverse_speed,
                                 d.max_strafe_speed):
        raise ValueError("docking.min_command_speed 大于某个速度上限")
    if cfg.mission.tag0_confirm_frames < 2 or cfg.mission.tag1_confirm_frames < 2:
        raise ValueError("Tag 搜索确认帧数须至少为 2")
    timeouts = [cfg.mission.max_search_tag0_seconds, cfg.mission.max_align_seconds,
                cfg.mission.max_approach_seconds, cfg.mission.max_search_tag1_seconds,
                cfg.mission.max_dock_tag1_seconds, cfg.mission.max_lift_seconds]
    if any(value <= 0 for value in timeouts):
        raise ValueError("任务各状态超时时间必须 > 0")


def require_real(cfg: Config, *, skip_lift: bool = False,
                 skip_final_lift: bool = False) -> None:
    """实机前置检查：启动 500us 与最终查表抬升属于不同的操作许可。

    skip_lift: 完全禁用升降机硬件。
    skip_final_lift: 明确执行配置的 startup_pulse_us，但跳过最终查表抬升。
    """
    if skip_lift and skip_final_lift:
        raise RuntimeError("--skip-lift 和 --skip-final-lift 不可同时使用")
    if not skip_lift and not skip_final_lift:
        if not cfg.lift.calibrated:
            raise RuntimeError(
                "升降机最高/最低未实车标定，完整 --arm 禁止。"
                "只运行 500us 归位后导航，请用 --arm --skip-final-lift。")
        if cfg.lift.min_pulse_us is None or cfg.lift.max_pulse_us is None:
            raise RuntimeError("完整 --arm 必须填写实测升降机 min/max 脉宽")
        if not (cfg.lift.min_pulse_us <= cfg.lift.startup_pulse_us <= cfg.lift.max_pulse_us):
            raise RuntimeError(
                "完整 --arm 必须确认 startup_pulse_us 处于已实测的 min/max 行程内")
        if not os.path.isfile(cfg.lift.calibration_csv):
            raise RuntimeError(f"找不到升降台实测表：{cfg.lift.calibration_csv}")
    if not skip_lift:
        if not (0 < cfg.lift.startup_pulse_us < 20000):
            raise RuntimeError("升降机初始化脉宽不在 PWM 物理范围内")
    if not cfg.perception.extrinsics_root:
        raise RuntimeError("实机必须配置相机外参根目录")
    if not os.path.isfile(cfg.docking.reference_path):
        raise RuntimeError("Tag1 停车参考文件不存在: %s" % cfg.docking.reference_path)


def default_path() -> str:
    here = os.path.dirname(os.path.abspath(__file__))
    return os.path.join(here, "..", "config", "mission.yaml")
