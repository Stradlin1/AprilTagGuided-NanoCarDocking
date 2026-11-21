#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Cardemo 全自动任务入口。

用法（在 CarDemo 容器内）：
  # dry-run（不碰任何硬件）
  PYTHONPATH="/cardemo/ros_dev" python3 -m cardemo_mission.main --dry-run

  # 实机（需 --arm，且 config/mission.yaml 已补齐 TODO 参数）
  PATH="/cardemo/gimbal_vendor/bin:$PATH" \
  PYTHONPATH="/cardemo/gimbal_vendor:/cardemo/ros_dev" \
  python3 -m cardemo_mission.main --arm
"""

from __future__ import annotations

import argparse
import sys

from cardemo_mission.config import default_path, load, require_real


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Cardemo 全自动任务状态机")
    ap.add_argument("--config", default=default_path(), help="mission.yaml 路径")
    ap.add_argument("--dry-run", action="store_true",
                    help="纯模拟：不加载外参、不碰硬件、不发运动指令")
    ap.add_argument("--no-motion", action="store_true",
                    help="真感知（加载外参、轮询 AprilTag）但不驱动硬件、不发 /cmd_vel")
    ap.add_argument("--arm", action="store_true",
                    help="显式允许下发云台/升降机/底盘指令（全实机）")
    ap.add_argument("--skip-lift", action="store_true",
                    help="完全禁用升降机，仅测试底盘+云台（原模式）")
    ap.add_argument("--skip-final-lift", action="store_true",
                    help="按配置先发送 500us 归位脉宽再真实导航；Tag1 停车后跳过最终升降")
    ap.add_argument("--start-from", default=None, metavar="STATE",
                    help="仅供 dry-run/no-motion 调试的状态跳转；实机 --arm 禁止")
    ap.add_argument("--inspect", action="store_true",
                    help="只加载并校验配置后退出，不启动节点")
    args = ap.parse_args(argv)

    cfg = load(args.config)
    if args.inspect:
        print("配置加载成功：%s" % args.config)
        print("云台档位：%s" % list(cfg.gimbal.poses))
        print("生产相机档位：0,0 (前视) -> 0,1 (上抬)，无左右扫描")
        print("Tag1 停车参考：%s" % cfg.docking.reference_path)
        print("升降机是否已实车标定：%s" % cfg.lift.calibrated)
        print("升降机启动归位脉宽：%.1f µs" % cfg.lift.startup_pulse_us)
        print("升降机 max/min 脉宽：%s / %s µs" % (cfg.lift.max_pulse_us, cfg.lift.min_pulse_us))
        print("tag0/tag1 尺寸：%.3f / %.3f m" % (cfg.perception.tag0_size_m, cfg.perception.tag1_size_m))
        return 0

    if args.arm and args.no_motion:
        print("--arm 与 --no-motion 不能同时使用。", file=sys.stderr)
        return 2
    if (args.skip_lift or args.skip_final_lift) and not args.arm:
        print("--skip-lift / --skip-final-lift 必须与 --arm 同时使用。", file=sys.stderr)
        return 2
    if args.skip_lift and args.skip_final_lift:
        print("--skip-lift 与 --skip-final-lift 不能同时使用。", file=sys.stderr)
        return 2
    if args.arm and args.start_from:
        print("实机禁止 --start-from 跳过开机归位与前置安全检查。", file=sys.stderr)
        return 2
    if args.arm:
        require_real(cfg, skip_lift=args.skip_lift,
                     skip_final_lift=args.skip_final_lift)
        if args.skip_lift:
            print("WARNING: --skip-lift 已启用：升降机完全不动作。")
        elif args.skip_final_lift:
            print("升降机 Pin32 将以 %.0f us 归位，本趟跳过最终抬升。"
                  % cfg.lift.startup_pulse_us)

    # 默认（无任何模式参数）按最安全的 dry-run 处理。
    dry_run = args.dry_run or (not args.arm and not args.no_motion)

    import rclpy

    from cardemo_mission.mission.state_machine import FAIL, MissionNode

    rclpy.init(args=None)
    node = None
    try:
        node = MissionNode(cfg, dry_run=dry_run, arm=args.arm,
                           no_motion=args.no_motion, start_from=args.start_from,
                           skip_lift=args.skip_lift,
                           skip_final_lift=args.skip_final_lift)
        rclpy.spin(node)
    except KeyboardInterrupt:
        return 130
    except Exception as exc:
        print("ERROR: %s" % exc, file=sys.stderr)
        return 1
    finally:
        if node is not None:
            try:
                node.shutdown()
            except Exception as exc:
                print(f"硬件清理失败：{exc}", file=sys.stderr)
            try:
                node.destroy_node()
            except Exception:
                pass
        if rclpy.ok():
            rclpy.shutdown()
    return 1 if node is not None and node.state == FAIL else 0


if __name__ == "__main__":
    sys.exit(main())
