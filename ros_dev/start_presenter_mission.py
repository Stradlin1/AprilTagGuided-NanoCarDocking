#!/usr/bin/env python3
"""Start the camera service and wait for the TianCP presenter to launch a mission."""

import argparse
import errno
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from urllib.error import URLError
from urllib.request import ProxyHandler, build_opener

from cardemo_mission.config import default_path, load
from presenter_start import LOCK_PATH


ROS_DIR = Path(__file__).resolve().parent
REPO_DIR = ROS_DIR.parent
CAMERA_SCRIPT = REPO_DIR / "camera_preview" / "apriltag_web_optimized_corners.py"
PRESENTER = "/dev/input/by-id/usb-TianCP_LaserPen-event-kbd"
KEY_CODE = "103"
STARTUP_TIMEOUT = 15
RUN_PID = Path("/run/lock/cardemo-one-button.pid")


def status_seq(opener, cfg):
    with opener.open(cfg.april_status_url, timeout=1) as response:
        payload = json.load(response)
    if not isinstance(payload, dict):
        raise ValueError("AprilTag /status 未返回 JSON 对象。")
    size = (payload.get("width"), payload.get("height"))
    if size != (cfg.image_width, cfg.image_height):
        raise ValueError(f"AprilTag /status 分辨率不匹配：{size}")
    seq = payload.get("seq")
    if type(seq) is not int or seq < 0 or not isinstance(payload.get("tags"), list):
        raise ValueError("AprilTag /status 缺少有效的 seq 或 tags。")
    return seq


def wait_for_frames(opener, cfg, camera, last_seq):
    deadline = time.monotonic() + STARTUP_TIMEOUT
    last_error = "seq 没有递增"
    while time.monotonic() < deadline:
        if camera is not None and camera.poll() is not None:
            raise RuntimeError(f"AprilTag 相机服务已退出（退出码 {camera.returncode}），请查看上方日志。")
        try:
            seq = status_seq(opener, cfg)
        except (URLError, TimeoutError) as exc:
            last_error = str(exc)
            last_seq = None
        else:
            if last_seq is not None and seq > last_seq:
                return
            last_seq = seq
        time.sleep(0.25)
    raise RuntimeError(f"AprilTag 相机未就绪：{last_error}")


def prepare_base():
    """Reuse the base already on the ROS graph, or start it with its installed parameters."""
    import rclpy
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions

    base = None
    odom_at = None

    def receive_odom(_message):
        nonlocal odom_at
        odom_at = time.monotonic()

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    probe = None
    try:
        probe = rclpy.create_node("cardemo_one_button_check",
                                  enable_rosout=False, start_parameter_services=False)
        probe.create_subscription(
            Odometry, "/cardemo/odom/wheel/data_raw", receive_odom, qos_profile_sensor_data)

        # Give DDS time to discover a driver that is already running.
        discover_until = time.monotonic() + 2.0
        while time.monotonic() < discover_until:
            rclpy.spin_once(probe, timeout_sec=0.1)

        if probe.count_publishers("/cmd_vel"):
            raise RuntimeError("已有 /cmd_vel 发布者，请结束其他控制任务后再按 ^。")
        if "base" in probe.get_node_names():
            print("使用已运行的底盘驱动。", flush=True)
        else:
            print("正在启动底盘驱动。", flush=True)
            package = "package_cardemo_base"
            executable = Path(get_package_prefix(package)) / "lib" / package / "base"
            params = Path(get_package_share_directory(package)) / "config" / "master_manager.yaml"
            base = subprocess.Popen(
                [str(executable), "--ros-args", "-r", "__node:=base",
                 "--params-file", str(params), "-p", "tasks.base.cmd_timeout_sec:=0.5"],
                cwd=REPO_DIR / "current", start_new_session=True,
            )

        deadline = time.monotonic() + STARTUP_TIMEOUT
        while time.monotonic() < deadline:
            if base is not None and base.poll() is not None:
                raise RuntimeError(f"底盘驱动已退出（退出码 {base.returncode}），请查看上方日志。")
            if probe.count_publishers("/cmd_vel"):
                raise RuntimeError("检测到其他 /cmd_vel 发布者，本趟取消。")
            if (odom_at is not None and time.monotonic() - odom_at < 0.5
                    and any(info.node_name == "base"
                            for info in probe.get_subscriptions_info_by_topic("/cmd_vel"))):
                print("底盘驱动就绪，已收到轮速里程计。", flush=True)
                return base
            rclpy.spin_once(probe, timeout_sec=0.1)
        raise RuntimeError("底盘未就绪：未同时收到轮速里程计和 /base 的 /cmd_vel 订阅。")
    except BaseException:
        stop(base)
        raise
    finally:
        if probe is not None:
            probe.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def stop(process):
    if process is None or process.poll() is not None:
        return
    try:
        process.send_signal(signal.SIGINT)
        process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        process.terminate()
        try:
            process.wait(timeout=2)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def interrupt(_signum, _frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description="启动相机，等待翻页笔 ^ 键单次发车")
    parser.add_argument("--run-now", action="store_true", help="由宿主机按键触发后直接跑一趟（需已加载 ROS 环境）")
    parser.add_argument("--skip-final-lift", action="store_true", help="只归位和导航，跳过最终抬升")
    args = parser.parse_args()
    camera = None
    mission = None
    base = None
    lock = None
    owns_run = False
    signal.signal(signal.SIGTERM, interrupt)
    try:
        if args.run_now:
            lock = open(LOCK_PATH, "a")
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                raise RuntimeError("已有翻页笔监听或实车任务正在运行。") from None
            owns_run = True
            RUN_PID.write_text(f"{os.getpid()}\n", encoding="utf-8")
        elif not Path(PRESENTER).is_char_device():
            raise RuntimeError(f"找不到翻页笔接收器：{PRESENTER}")
        cfg = load(default_path()).perception
        opener = build_opener(ProxyHandler({}))
        try:
            seq = status_seq(opener, cfg)
        except URLError as exc:
            if not (isinstance(exc.reason, OSError) and exc.reason.errno == errno.ECONNREFUSED):
                raise
            print("正在启动 AprilTag 相机服务。", flush=True)
            camera = subprocess.Popen([sys.executable, str(CAMERA_SCRIPT)], cwd=REPO_DIR,
                                      start_new_session=True)
            seq = None
        else:
            print("使用现有的 AprilTag 相机服务。", flush=True)

        wait_for_frames(opener, cfg, camera, seq)
        print("AprilTag 相机帧正在更新。", flush=True)
        if args.run_now:
            base = prepare_base()
            print("底盘和相机均就绪，开始实车任务。", flush=True)
            # Reuse the existing mission entry point without waiting for a second key press.
            command = [sys.executable, "-c",
                       "from presenter_start import launch_mission; "
                       f"launch_mission({args.skip_final_lift!r})"]
        else:
            setup_and_exec = ('source /opt/ros/jazzy/setup.bash && '
                              'source "$1" && shift && exec "$@"')
            command = ["bash", "-c", setup_and_exec, "start-presenter-mission",
                       str(REPO_DIR / "current" / "install" / "setup.bash"),
                       sys.executable, str(ROS_DIR / "presenter_start.py"),
                       "--device", PRESENTER, "--key-code", KEY_CODE, "--arm"]
            if args.skip_final_lift:
                command.append("--skip-final-lift")
        mission = subprocess.Popen(command, cwd=ROS_DIR, start_new_session=True)
        result = mission.wait()
        return result if result >= 0 else 128 - result
    except KeyboardInterrupt:
        print("\n正在退出翻页笔发车程序。", flush=True)
        return 130
    except (OSError, ValueError, RuntimeError) as exc:
        print(f"一键发车启动失败：{exc}", file=sys.stderr)
        return 1
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        try:
            stop(mission)
        finally:
            try:
                stop(base)
            finally:
                try:
                    stop(camera)
                finally:
                    if owns_run:
                        RUN_PID.unlink(missing_ok=True)
                    if lock is not None:
                        lock.close()


if __name__ == "__main__":
    sys.exit(main())
