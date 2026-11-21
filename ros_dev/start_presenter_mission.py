#!/usr/bin/env python3
"""Start the camera service and wait for the TianCP presenter to launch a mission."""

import argparse
import errno
import json
from pathlib import Path
import signal
import subprocess
import sys
import time
from urllib.error import URLError
from urllib.request import ProxyHandler, build_opener

from cardemo_mission.config import default_path, load


ROS_DIR = Path(__file__).resolve().parent
REPO_DIR = ROS_DIR.parent
CAMERA_SCRIPT = REPO_DIR / "camera_preview" / "apriltag_web_optimized_corners.py"
PRESENTER = "/dev/input/by-id/usb-TianCP_LaserPen-event-kbd"
KEY_CODE = "103"
STARTUP_TIMEOUT = 15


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
    parser.add_argument("--skip-final-lift", action="store_true", help="只归位和导航，跳过最终抬升")
    args = parser.parse_args()
    camera = None
    mission = None
    signal.signal(signal.SIGTERM, interrupt)
    try:
        if not Path(PRESENTER).is_char_device():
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
        print("AprilTag 相机帧正在更新，准备监听翻页笔。", flush=True)
        setup_and_exec = ('source /opt/ros/jazzy/setup.bash && '
                          'source "$1" && shift && exec "$@"')
        mission = subprocess.Popen(
            ["bash", "-c", setup_and_exec, "start-presenter-mission",
             str(REPO_DIR / "current" / "install" / "setup.bash"),
             sys.executable, str(ROS_DIR / "presenter_start.py"),
             "--device", PRESENTER, "--key-code", KEY_CODE, "--arm"]
            + (["--skip-final-lift"] if args.skip_final_lift else []),
            cwd=ROS_DIR, start_new_session=True,
        )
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
        stop(mission)
        stop(camera)


if __name__ == "__main__":
    sys.exit(main())
