#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""无需设备的 Tag1 闭环算法与状态表单元测试。运行于有 rclpy 的 ROS2 容器。"""

from __future__ import annotations

import os
import unittest
from types import SimpleNamespace

from cardemo_mission.mission.state_machine import (
    SIM_STATES, DONE, FAIL, HOME, SEARCH_TAG0, ALIGN_TAG0, APPROACH_TAG0,
    SWITCH_TILT, SEARCH_TAG1, DOCK_TAG1, PASS_TAG1, ADVANCE_AFTER_TAG1, LIFT_TO_TARGET, docking_command,
    load_dock_reference,
)
from cardemo_mission.config import LiftConfig, load, require_real
from cardemo_mission.hardware.lift import Lift, load_lift_table, tag1_lift_target
from cardemo_mission.navigation.mecanum import AlignmentSmoother, alignment_command


class DockingTests(unittest.TestCase):
    def setUp(self):
        self.cfg = SimpleNamespace(
            x_tolerance_m=0.025, y_tolerance_m=0.030,
            z_tolerance_m=0.080, kp_x=0.6, kp_y=0.5,
            max_forward_speed=0.035, max_reverse_speed=0.025,
            max_strafe_speed=0.045, min_command_speed=0.010)
        self.target = (0.220, -0.024, 0.440)

    def pose(self, xyz):
        return SimpleNamespace(position_body=xyz)

    def test_forward_positive_lateral_left(self):
        vx, vy, xy_ok, z_ok, _ = docking_command(
            self.pose((0.4, 0.15, 0.44)), self.target, self.cfg)
        self.assertGreater(vx, 0)
        self.assertGreater(vy, 0)
        self.assertLessEqual(vx, self.cfg.max_forward_speed)
        self.assertLessEqual(vy, self.cfg.max_strafe_speed)
        self.assertFalse(xy_ok)
        self.assertTrue(z_ok)

    def test_reverse_right(self):
        vx, vy, _, _, _ = docking_command(
            self.pose((0.10, -0.10, 0.44)), self.target, self.cfg)
        self.assertLess(vx, 0)
        self.assertLess(vy, 0)
        self.assertGreaterEqual(vx, -self.cfg.max_reverse_speed)

    def test_target_stops(self):
        vx, vy, xy_ok, z_ok, errors = docking_command(
            self.pose(self.target), self.target, self.cfg)
        self.assertEqual((vx, vy), (0.0, 0.0))
        self.assertTrue(xy_ok)
        self.assertTrue(z_ok)
        self.assertEqual(errors, (0.0, 0.0, 0.0))

    def test_height_guard(self):
        vx, vy, xy_ok, z_ok, _ = docking_command(
            self.pose((0.22, -0.024, 0.70)), self.target, self.cfg)
        self.assertTrue(xy_ok)
        self.assertFalse(z_ok)

    def test_reference(self):
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        reference = load_dock_reference(os.path.join(root, "log", "tag1_stop_reference.json"))
        for x, y in zip(reference, self.target):
            self.assertAlmostEqual(x, y, places=4)

    def test_skip_lift_real_precheck(self):
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        reference = os.path.join(root, "log", "tag1_stop_reference.json")
        cfg = SimpleNamespace(
            lift=SimpleNamespace(calibrated=False, min_pulse_us=None, max_pulse_us=None,
                                 startup_pulse_us=500.0),
            perception=SimpleNamespace(extrinsics_root="/mock/known_extrinsics"),
            docking=SimpleNamespace(reference_path=reference),
        )
        # 只跳过升降机构标定，原始实机模式仍应拒绝。
        with self.assertRaises(RuntimeError):
            require_real(cfg)
        require_real(cfg, skip_lift=True)
        require_real(cfg, skip_final_lift=True)
        # 启动归位后不做最终抬升，不应被未知最高脉宽阻断。
        with self.assertRaises(RuntimeError):
            require_real(cfg, skip_lift=True, skip_final_lift=True)
        # 其他实机前置条件并不因跳过升降机构而放松。
        cfg.docking.reference_path = "/tmp/no-such-apriltag-reference.json"
        with self.assertRaises(RuntimeError):
            require_real(cfg, skip_lift=True)
        with self.assertRaises(RuntimeError):
            require_real(cfg, skip_final_lift=True)

    def test_tag1_lift_uses_measured_nearest_height(self):
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        cfg = load(os.path.join(root, "config", "mission.yaml")).lift
        table = load_lift_table(cfg.calibration_csv, cfg.min_pulse_us,
                                cfg.max_pulse_us, cfg.startup_pulse_us)
        self.assertEqual(len(table), 21)
        datum = cfg.height_datum_above_ground_mm
        self.assertEqual(datum, 250.0)
        self.assertEqual(tag1_lift_target(table, 0.407, datum), (127.0, 127.0, 1500.0))
        self.assertEqual(tag1_lift_target(table, 0.408, datum), (128.0, 127.0, 1500.0))
        self.assertEqual(tag1_lift_target(table, 0.440, datum), (160.0, 160.0, 2500.0))

    def test_500us_initialization_has_no_1500us_transient(self):
        lift = Lift(LiftConfig(startup_pulse_us=500.0),
                    SimpleNamespace(dry_run=True), logger=lambda message: None)
        lift.start()
        self.assertIsNone(lift.current_pulse_us)  # 硬件启动不先打 1500us
        lift.to_startup()
        self.assertEqual(lift.current_pulse_us, 500.0)

    def test_alignment_filter_only_new_seq(self):
        filt = AlignmentSmoother(window=5, alpha=0.30)
        self.assertEqual(filt.update(1, 0.13, -6.9), (0.13, -6.9))
        self.assertEqual(filt.update(1, -0.15, 12.0), (0.13, -6.9))
        y, yaw = filt.update(2, 0.10, 7.0)
        self.assertLess(abs(y), 0.14)
        self.assertLess(abs(yaw + 6.9), 6.0)
        filt.reset()
        self.assertEqual(filt.update(3, -0.07, 0.3), (-0.07, 0.3))

    def test_alignment_two_phases_limit_speed(self):
        cfg = SimpleNamespace(
            yaw_align_deg=3.0, lateral_align_m=0.03,
            align_k_yaw=0.5, align_k_strafe=0.4,
            align_max_linear_y=0.05, align_max_angular_z=0.07)
        vx, vy, wz, phase = alignment_command(0.15, -10, cfg)
        self.assertEqual((vx, phase), (0.0, "yaw"))
        self.assertGreater(wz, 0)
        self.assertEqual(vy, 0.0)
        self.assertLessEqual(abs(wz), 0.07)
        vx, vy, wz, phase = alignment_command(-0.15, 10, cfg)
        self.assertEqual((vx, vy, phase), (0.0, 0.0, "yaw"))
        self.assertLess(wz, 0.0)
        vx, vy, wz, phase = alignment_command(0.15, 1, cfg)
        self.assertEqual((vx, wz, phase), (0.0, 0.0, "lateral"))
        self.assertGreater(vy, 0)
        self.assertLessEqual(vy, 0.05)
        self.assertEqual(alignment_command(0.02, 1, cfg),
                         (0.0, 0.0, 0.0, "settle"))

    def test_tag1_search_speed_and_limit(self):
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        cfg = load(os.path.join(root, "config", "mission.yaml"))
        self.assertAlmostEqual(cfg.navigation.search_tag1_speed, 0.06)
        self.assertLessEqual(cfg.navigation.search_tag1_speed,
                             cfg.navigation.max_linear_x)
        self.assertEqual(cfg.mission.tag1_confirm_frames, 2)
        self.assertEqual(cfg.mission.max_search_tag1_seconds, 15.0)

    def test_pass_tag1_bounds(self):
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        cfg = load(os.path.join(root, "config", "mission.yaml"))
        nav = cfg.navigation
        self.assertGreater(nav.tag1_pass_speed, nav.tag1_pass_verify_speed)
        self.assertLessEqual(nav.tag1_pass_speed, nav.max_linear_x)
        self.assertLess(nav.tag1_pass_verify_seconds, nav.tag1_pass_max_seconds)
        self.assertEqual(nav.tag1_pass_loss_frames, 4)
        self.assertLessEqual(nav.tag1_pass_max_commanded_m, 0.22)

    def test_simulation_states(self):
        self.assertEqual(SIM_STATES[1], HOME)
        self.assertEqual(SIM_STATES[2], SEARCH_TAG0)
        self.assertEqual(SIM_STATES[3], ALIGN_TAG0)
        self.assertEqual(SIM_STATES[4], APPROACH_TAG0)
        self.assertEqual(SIM_STATES[5], SWITCH_TILT)
        self.assertEqual(SIM_STATES[6], SEARCH_TAG1)
        self.assertEqual(SIM_STATES[7], DOCK_TAG1)
        self.assertEqual(SIM_STATES[8], PASS_TAG1)
        self.assertEqual(SIM_STATES[9], ADVANCE_AFTER_TAG1)
        self.assertEqual(SIM_STATES[10], LIFT_TO_TARGET)
        self.assertEqual(SIM_STATES[-1], DONE)
        self.assertNotIn(FAIL, SIM_STATES)


if __name__ == "__main__":
    unittest.main()
