#!/usr/bin/env python3
"""Use a USB presenter key to start one Cardemo mission from Linux evdev."""

import argparse
import fcntl
import os
from pathlib import Path
import struct
import sys


# Linux input_event uses the native timeval layout on the Nano.
INPUT_EVENT = struct.Struct("@llHHi")
EV_SYN, EV_KEY = 0, 1
SYN_REPORT, SYN_DROPPED = 0, 3
KEY_PRESS = 1
LOCK_PATH = "/run/lock/cardemo-presenter-start.lock"


def key_presses(device):
    """Yield key-down codes from complete input reports."""
    pressed = []
    while True:
        raw = device.read(INPUT_EVENT.size)
        if len(raw) != INPUT_EVENT.size:
            raise OSError("翻页笔输入已断开或事件不完整，请重新运行监听程序。")
        _, _, event_type, code, value = INPUT_EVENT.unpack(raw)
        if event_type == EV_KEY and value == KEY_PRESS:
            pressed.append(code)
        elif event_type == EV_SYN:
            if code == SYN_DROPPED:
                raise OSError("翻页笔事件队列溢出，请重新运行监听程序。")
            if code == SYN_REPORT:
                yield from pressed
                pressed.clear()


def launch_mission(skip_final_lift):
    ros_dir = Path(__file__).resolve().parent
    vendor = ros_dir.parent / "gimbal_vendor"
    env = os.environ.copy()
    env["PATH"] = os.pathsep.join([str(vendor / "bin"), env.get("PATH", os.defpath)])
    pythonpath = [str(vendor), str(ros_dir)]
    if env.get("PYTHONPATH"):
        pythonpath.append(env["PYTHONPATH"])
    env["PYTHONPATH"] = os.pathsep.join(pythonpath)

    command = [sys.executable, "-m", "cardemo_mission.main", "--arm"]
    if skip_final_lift:
        command.append("--skip-final-lift")
    os.chdir(ros_dir)
    os.execve(sys.executable, command, env)


def main(argv=None):
    parser = argparse.ArgumentParser(description="监听 USB 翻页笔按键，单次发车")
    parser.add_argument("--device", required=True, help="翻页笔的 Linux event 设备路径")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--monitor", action="store_true", help="显示按下的键码")
    mode.add_argument("--test", action="store_true", help="验证匹配的键码，无硬件动作")
    mode.add_argument("--arm", action="store_true", help="匹配后启动实车任务")
    parser.add_argument("--key-code", type=int, help="翻页笔目标键的数字键码")
    parser.add_argument("--skip-final-lift", action="store_true", help="仅在归位时操作升降机")
    args = parser.parse_args(argv)
    if not args.monitor and (args.key_code is None or not 0 < args.key_code <= 0x2FF):
        parser.error("--test 和 --arm 需要通过 --key-code 指定有效键码")
    if args.skip_final_lift and not args.arm:
        parser.error("--skip-final-lift 需要与 --arm 一起使用")

    lock_fd = None
    try:
        path = Path(args.device).resolve(strict=True)
        if (path.parent != Path("/dev/input") or not path.name.startswith("event")
                or not path.name[5:].isdigit() or not path.is_char_device()):
            raise ValueError("请选择翻页笔对应的 /dev/input/event* 设备或其符号链接。")

        if args.arm:
            lock_fd = os.open(LOCK_PATH, os.O_RDWR | os.O_CREAT, 0o600)
            try:
                fcntl.flock(lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                raise RuntimeError("已有翻页笔监听或由它启动的任务正在运行。") from None
            # Keep the lock while the mission runs after exec.
            os.set_inheritable(lock_fd, True)

        with path.open("rb", buffering=0) as device:
            if args.monitor:
                print(f"监听 {path}，请按翻页笔的 ^ 键查看键码。", flush=True)
                for code in key_presses(device):
                    print(f"按键按下，键码 {code}", flush=True)
            else:
                label = "实车待发" if args.arm else "按键测试"
                print(f"{label}，等待 {path} 的键码 {args.key_code}。", flush=True)
                for code in key_presses(device):
                    if code == args.key_code:
                        break

        if args.test:
            print("匹配成功，按键测试完成。")
            return 0
        print("匹配成功，启动实车任务。", flush=True)
        launch_mission(args.skip_final_lift)
    except KeyboardInterrupt:
        print("\n已退出翻页笔监听。")
        return 130
    except (OSError, ValueError, RuntimeError) as exc:
        print(f"翻页笔发车程序退出：{exc}", file=sys.stderr)
        return 1
    finally:
        if lock_fd is not None:
            os.close(lock_fd)


if __name__ == "__main__":
    sys.exit(main())
