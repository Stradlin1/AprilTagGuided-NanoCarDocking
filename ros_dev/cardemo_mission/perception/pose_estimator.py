#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""PnP 位姿 / 高度解算。

由 tag 的 4 个图像角点 + 相机内参 + 车体-相机外参，解出 tag 中心在车体系位置、
车头与 tag 法线的水平夹角（朝向误差）、前向距离、左向偏移，以及由 tag1 解算抬升高度。

坐标约定（沿用 easy_extrinsics）：
  p_body = T_body_camera @ p_camera
  T_body_tag = T_body_camera @ T_camera_tag
"""

from __future__ import annotations

import math
import os
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np


@dataclass
class TagPose:
    position_body: Tuple[float, float, float]  # (x前, y左, z上)，米
    yaw_error_deg: float                       # 朝向误差（+ = 车需左转/CCW）
    distance_m: float                          # 前向水平距离
    lateral_m: float                           # 左向偏移
    valid: bool = True


@dataclass
class Extrinsics:
    T_body_camera: np.ndarray  # 4x4
    K: np.ndarray              # 3x3
    D: np.ndarray              # 1xN 畸变


def _wrap_pi(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def tag_object_points(tag_size_m: float) -> np.ndarray:
    """方形 tag 的 4 个三维角点，tag 系 x右/y上/z朝外（ArUco 约定）。

    角点顺序与 OpenCV ArUco `detectMarkers` 返回一致：
    [左上, 右上, 右下, 左下]，其中“上”为 tag 自身 +y。
    """
    h = tag_size_m / 2.0
    return np.array([
        [-h, h, 0.0],   # 左上
        [h, h, 0.0],    # 右上
        [h, -h, 0.0],   # 右下
        [-h, -h, 0.0],  # 左下
    ], dtype=np.float64)


def solve_tag_pose(corners_px, K, D, tag_size_m) -> Optional[np.ndarray]:
    """返回 T_camera_tag (4x4)，tag 在相机前方；失败返回 None。

    corners_px 为 4 个角点的原始分辨率像素，顺序与 tag_object_points 一致。
    """
    corners = np.asarray(corners_px, dtype=np.float64).reshape(4, 2)
    obj = tag_object_points(tag_size_m)

    # 方形 tag 用 IPPE_SQUARE 得到两个候选，再选 tag 在相机前方者。
    ok, rvecs, tvecs = cv2.solvePnP(
        obj, corners, K, D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        return None

    rvec_list = rvecs if isinstance(rvecs, (list, tuple)) else [rvecs]
    tvec_list = tvecs if isinstance(tvecs, (list, tuple)) else [tvecs]

    candidates = []
    for rv, tv in zip(rvec_list, tvec_list):
        # 精化并排除 tag 在相机后方（tag 中心 z<0 不可见）。
        refined_ok, rv2, tv2 = cv2.solvePnP(
            obj, corners, K, D, rv.copy(), tv.copy(), True,
            flags=cv2.SOLVEPNP_ITERATIVE)
        if not refined_ok or float(tv2[2][0]) <= 0:
            continue
        R, _ = cv2.Rodrigues(rv2)
        # tag 正面必须朝向相机：tag 法线（tag 系 +z）在相机系 z 分量为负。
        if float(R[2, 2]) >= 0.0:
            continue
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = tv2.ravel()
        # 用重投影误差做候选排序。
        proj, _ = cv2.projectPoints(obj, rv2, tv2, K, D)
        err = float(np.mean(np.linalg.norm(proj.reshape(-1, 2) - corners, axis=1)))
        candidates.append((err, T))

    if not candidates:
        return None
    candidates.sort(key=lambda item: item[0])
    return candidates[0][1]


def estimate_tag_pose(corners_px, ext: Extrinsics, tag_size_m: float) -> TagPose:
    """由角点像素解算 tag 在车体系位姿。"""
    T_camera_tag = solve_tag_pose(corners_px, ext.K, ext.D, tag_size_m)
    if T_camera_tag is None:
        return TagPose((0.0, 0.0, 0.0), 0.0, 0.0, 0.0, valid=False)

    T_body_tag = ext.T_body_camera @ T_camera_tag
    x, y, z = float(T_body_tag[0, 3]), float(T_body_tag[1, 3]), float(T_body_tag[2, 3])

    # tag 面法线（tag 系 +z）在车体系的方向。
    nx, ny = float(T_body_tag[0, 2]), float(T_body_tag[1, 2])
    # 正对时法线应为 (-1,0,0)；yaw_error>0 表示车需左转(CCW)。
    yaw_error = _wrap_pi(math.atan2(ny, -nx))

    distance = float(math.hypot(x, y))
    return TagPose(
        position_body=(x, y, z),
        yaw_error_deg=math.degrees(yaw_error),
        distance_m=distance,
        lateral_m=y,
        valid=True,
    )


# ---------------------------------------------------------------------------
# 外参加载
# ---------------------------------------------------------------------------
def load_extrinsics(root: str, pose_dir: str) -> Extrinsics:
    """加载某云台档位最新时间戳的 extrinsics.npz。"""
    pose_path = os.path.join(root, pose_dir)
    if not os.path.isdir(pose_path):
        raise FileNotFoundError("外参目录不存在: %s" % pose_path)
    subdirs = [d for d in os.listdir(pose_path)
               if os.path.isdir(os.path.join(pose_path, d))]
    if not subdirs:
        raise FileNotFoundError("外参目录为空: %s" % pose_path)
    latest = max(subdirs)  # 时间戳 YYYYmmdd_HHMMSS_micro 字符串可字典序比较
    npz_path = os.path.join(pose_path, latest, "extrinsics.npz")
    data = np.load(npz_path)
    return Extrinsics(
        T_body_camera=np.asarray(data["T_body_camera"], dtype=np.float64),
        K=np.asarray(data["K"], dtype=np.float64),
        D=np.asarray(data["D"], dtype=np.float64),
    )


def load_all_extrinsics(cfg, pose_names=None) -> Dict[str, Extrinsics]:
    """只加载任务实际使用的档位；默认按配置全部加载。"""
    selected = pose_names or tuple(cfg.perception.pose_to_dir)
    result = {}
    for pose_name in selected:
        if pose_name not in cfg.perception.pose_to_dir:
            raise KeyError("缺少云台档位外参映射: %s" % pose_name)
        pose_dir = cfg.perception.pose_to_dir[pose_name]
        result[pose_name] = load_extrinsics(cfg.perception.extrinsics_root, pose_dir)
    return result


# ---------------------------------------------------------------------------
# 高度解算（tag1）
# ---------------------------------------------------------------------------
def tag1_relative_height(ext: Extrinsics, tag1_pose: TagPose) -> float:
    """tag1 相对相机的高度（米）：相机到 tag1 的垂直距离。

    ext 为 pose_0,1（前视上抬）外参，其 T_body_camera 给出相机在车体系位置；
    tag1_pose.position_body[2] 给出 tag1 在车体系的高度（地面 tag ≈ 0）。
    返回 camera_z - tag1_z，即相机相对 tag1 的抬升量，仅作记录，供后续升降机标定。
    """
    camera_z = float(ext.T_body_camera[2, 3])
    tag1_z = float(tag1_pose.position_body[2])
    return camera_z - tag1_z


# 延迟导入 cv2，便于离线（无 cv2 环境）import 本模块其他部分。
try:
    import cv2  # noqa: E402
except ImportError:  # pragma: no cover - 仅提示
    cv2 = None
