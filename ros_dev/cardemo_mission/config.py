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
    max_pulse_us: Optional[float] = None
    min_pulse_us: Optional[float] = None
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
    scan_order: tuple = ("0,0", "1,0", "-1,0")
    scan_hold_seconds: float = 1.0


@dataclass(frozen=True)
class PerceptionConfig:
    april_status_url: str = "http://127.0.0.1:8080/status"
    image_width: float = 1920.0
    image_height: float = 1080.0
    poll_period_sec: float = 0.10
    http_timeout_sec: float = 0.28
    tag0_size_m: float = 0.15
    tag1_size_m: float = 0.15
    extrinsics_root: str = "/cardemo/biaoding/camera_extrinsics/easy_extrinsics/result_vertical"
    pose_to_dir: Dict[str, str] = field(default_factory=dict)


@dataclass(frozen=True)
class NavigationConfig:
    max_linear_x: float = 0.08
    max_linear_y: float = 0.08
    max_angular_z: float = 0.25
    approach_speed: float = 0.06
    search_tag1_speed: float = 0.035
    collect_tag1_speed: float = 0.02
    recover_tag1_speed: float = 0.03
    yaw_align_deg: float = 3.0
    center_align_px: float = 15.0
    k_yaw: float = 0.8
    k_strafe: float = 0.4
    loss_frames: int = 4
    blind_seconds: float = 0.55
    odom_yaw_sign: float = 1.0


@dataclass(frozen=True)
class MissionConfig:
    max_scan_seconds: float = 40.0
    max_align_seconds: float = 12.0
    max_approach_seconds: float = 25.0
    max_search_tag1_seconds: float = 15.0
    max_collect_tag1_seconds: float = 60.0
    max_lift_seconds: float = 10.0
    max_restarts: int = 3
    door_threshold_mm: float = 60.0
    require_forward_pose_for_align: bool = True


@dataclass(frozen=True)
class Config:
    lift: LiftConfig
    gimbal: GimbalConfig
    perception: PerceptionConfig
    navigation: NavigationConfig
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
            max_pulse_us=_num(lift.get("max_pulse_us"), None) if lift.get("max_pulse_us") is not None else None,
            min_pulse_us=_num(lift.get("min_pulse_us"), None) if lift.get("min_pulse_us") is not None else None,
            settle_seconds=_num(lift.get("settle_seconds"), 2.0),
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
            scan_order=tuple(gimbal.get("scan_order", ["0,0", "1,0", "-1,0"])),
            scan_hold_seconds=_num(gimbal.get("scan_hold_seconds"), 1.0),
        ),
        perception=PerceptionConfig(
            april_status_url=str(perception.get("april_status_url", "http://127.0.0.1:8080/status")),
            image_width=_num(perception.get("image_width"), 1920.0),
            image_height=_num(perception.get("image_height"), 1080.0),
            poll_period_sec=_num(perception.get("poll_period_sec"), 0.10),
            http_timeout_sec=_num(perception.get("http_timeout_sec"), 0.28),
            tag0_size_m=_num(perception.get("tag0_size_m"), 0.15),
            tag1_size_m=_num(perception.get("tag1_size_m"), 0.15),
            extrinsics_root=str(perception.get("extrinsics_root", "")),
            pose_to_dir={str(k): str(v) for k, v in (perception.get("pose_to_dir") or {}).items()},
        ),
        navigation=NavigationConfig(
            max_linear_x=_num(navigation.get("max_linear_x"), 0.08),
            max_linear_y=_num(navigation.get("max_linear_y"), 0.08),
            max_angular_z=_num(navigation.get("max_angular_z"), 0.25),
            approach_speed=_num(navigation.get("approach_speed"), 0.06),
            search_tag1_speed=_num(navigation.get("search_tag1_speed"), 0.035),
            collect_tag1_speed=_num(navigation.get("collect_tag1_speed"), 0.02),
            recover_tag1_speed=_num(navigation.get("recover_tag1_speed"), 0.03),
            yaw_align_deg=_num(navigation.get("yaw_align_deg"), 3.0),
            center_align_px=_num(navigation.get("center_align_px"), 15.0),
            k_yaw=_num(navigation.get("k_yaw"), 0.8),
            k_strafe=_num(navigation.get("k_strafe"), 0.4),
            loss_frames=int(navigation.get("loss_frames", 4)),
            blind_seconds=_num(navigation.get("blind_seconds"), 0.55),
            odom_yaw_sign=_num(navigation.get("odom_yaw_sign"), 1.0),
        ),
        mission=MissionConfig(
            max_scan_seconds=_num(mission.get("max_scan_seconds"), 40.0),
            max_align_seconds=_num(mission.get("max_align_seconds"), 12.0),
            max_approach_seconds=_num(mission.get("max_approach_seconds"), 25.0),
            max_search_tag1_seconds=_num(mission.get("max_search_tag1_seconds"), 15.0),
            max_collect_tag1_seconds=_num(mission.get("max_collect_tag1_seconds"), 60.0),
            max_lift_seconds=_num(mission.get("max_lift_seconds"), 10.0),
            max_restarts=int(mission.get("max_restarts", 3)),
            door_threshold_mm=_num(mission.get("door_threshold_mm"), 60.0),
            require_forward_pose_for_align=bool(mission.get("require_forward_pose_for_align", True)),
        ),
        source_path=path,
    )
    validate(cfg)
    return cfg


def validate(cfg: Config) -> None:
    """结构校验；对实机必需的字段给出明确报错。"""
    if not cfg.gimbal.poses:
        raise ValueError("gimbal.poses 不能为空")
    for name in cfg.gimbal.scan_order:
        if name not in cfg.gimbal.poses:
            raise ValueError("scan_order 里的档位 %r 不在 gimbal.poses 中" % name)
    if cfg.perception.tag0_size_m <= 0 or cfg.perception.tag1_size_m <= 0:
        raise ValueError("tag0_size_m / tag1_size_m 必须 > 0")
    if cfg.navigation.max_linear_x <= 0 or cfg.navigation.max_angular_z <= 0:
        raise ValueError("速度上限必须 > 0")
    if cfg.lift.max_pulse_us is not None and cfg.lift.min_pulse_us is not None:
        if not (0 < cfg.lift.min_pulse_us < cfg.lift.max_pulse_us < 20000.0):
            raise ValueError("升降机脉宽需满足 0 < min < max < 20000 µs")


def require_real(cfg: Config) -> None:
    """实机模式的前置校验：未实测的字段必须已填。"""
    missing = []
    if cfg.lift.max_pulse_us is None or cfg.lift.min_pulse_us is None:
        missing.append("lift.max_pulse_us / lift.min_pulse_us（升降机最高/最低脉宽，需实车标定）")
    if not cfg.perception.extrinsics_root:
        missing.append("perception.extrinsics_root（四档相机外参根目录）")
    if missing:
        raise RuntimeError(
            "实机模式缺少必填配置，请先补齐 config/mission.yaml：\n  - "
            + "\n  - ".join(missing)
        )


def default_path() -> str:
    here = os.path.dirname(os.path.abspath(__file__))
    return os.path.join(here, "..", "config", "mission.yaml")
