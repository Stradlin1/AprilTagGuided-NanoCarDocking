#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""位姿解算单元测试（离线，合成数据，不碰硬件）。

验证：给定一个已知的车体-相机外参与 tag 相对相机的位姿，投影出 4 个角点，
再反解，检查位置与朝向误差在合理范围。
"""

from __future__ import annotations

import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from cardemo_mission.perception.pose_estimator import (  # noqa: E402
    Extrinsics,
    estimate_tag_pose,
    tag_object_points,
)


def make_extrinsics():
    # 相机装在车体前方 (0.1, 0, 0.2)，朝前。
    # 光学 +z(前) -> 车体 +x；光学 +x(右) -> 车体 -y；光学 +y(下) -> 车体 -z。
    R = np.array([
        [0.0, 0.0, 1.0],
        [-1.0, 0.0, 0.0],
        [0.0, -1.0, 0.0],
    ])
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = [0.1, 0.0, 0.2]
    K = np.array([[1000.0, 0.0, 960.0],
                  [0.0, 1000.0, 540.0],
                  [0.0, 0.0, 1.0]])
    D = np.zeros((1, 5))
    return Extrinsics(T_body_camera=T, K=K, D=D)


def project_tag(tag_size_m, T_camera_tag, K, D):
    import cv2
    obj = tag_object_points(tag_size_m)
    rvec, _ = cv2.Rodrigues(T_camera_tag[:3, :3])
    tvec = T_camera_tag[:3, 3].reshape(3, 1)
    proj, _ = cv2.projectPoints(obj, rvec, tvec, K, D)
    return proj.reshape(-1, 2)


def main():
    try:
        import cv2  # noqa: F401
    except ImportError:
        print("SKIP: 未安装 cv2，无法运行位姿解算测试")
        return 0

    ext = make_extrinsics()
    tag_size = 0.15

    # 合成 1：tag 在相机前方 1.5m，居中，正对相机（绕 x 轴 180°，法线朝相机）。
    T_camera_tag = np.eye(4)
    T_camera_tag[:3, :3] = np.array([[1.0, 0.0, 0.0],
                                     [0.0, -1.0, 0.0],
                                     [0.0, 0.0, -1.0]])
    T_camera_tag[:3, 3] = [0.0, 0.0, 1.5]
    corners = project_tag(tag_size, T_camera_tag, ext.K, ext.D)

    pose = estimate_tag_pose(corners, ext, tag_size)
    assert pose.valid, "合成数据应当解算成功"
    print("tag 位置(车体): x=%.3f y=%.3f z=%.3f" % pose.position_body)
    print("朝向误差: %.2f deg  距离: %.3f m" % (pose.yaw_error_deg, pose.distance_m))

    assert abs(pose.position_body[0] - 1.6) < 0.05, pose.position_body
    assert abs(pose.lateral_m) < 0.05, pose.lateral_m
    assert abs(pose.yaw_error_deg) < 2.0, pose.yaw_error_deg

    # 合成 2：tag 正对相机但偏到相机左侧 0.3m（车体系左向 ≈ +0.3m）。
    T_camera_tag[:3, :3] = np.array([[1.0, 0.0, 0.0],
                                     [0.0, -1.0, 0.0],
                                     [0.0, 0.0, -1.0]])
    T_camera_tag[:3, 3] = [-0.3, 0.0, 1.5]
    corners2 = project_tag(tag_size, T_camera_tag, ext.K, ext.D)
    pose2 = estimate_tag_pose(corners2, ext, tag_size)
    assert pose2.valid
    print("偏左样例: 左向=%.3f m 朝向=%.2f deg" % (pose2.lateral_m, pose2.yaw_error_deg))
    assert abs(pose2.lateral_m - 0.3) < 0.08, pose2.lateral_m
    assert abs(pose2.yaw_error_deg) < 2.0, pose2.yaw_error_deg

    print("PASS: test_pose_estimator")
    return 0


if __name__ == "__main__":
    sys.exit(main())
