#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""MG996R 剪叉升降台脉宽斜坡：从起点逐步升到终点，到位后保持，方便量高。

用法: sudo python3 servo_ramp.py --start-us 1400 --end-us 1600 --duration 4

Jetson Nano / Jetson.GPIO 2.0.17 / BOARD Pin 32 / 50 Hz 硬件 PWM。
占空比(%) = 脉宽(µs) / 200。起点/终点限定在已实测的 1400–1600 µs。
"""

import argparse
import subprocess
import sys
import time

PIN_BOARD = 32
PWM_HZ = 50
CNF_ADDR = "0x6000d504"
US_PER_DUTY_PCT = 200.0
MIN_US = 1400.0
MAX_US = 1600.0
HOLD_START_S = 2.0
STEP_INTERVAL_S = 0.2


def parse_args(argv):
    parser = argparse.ArgumentParser(
        description="MG996R 剪叉升降台：脉宽斜坡上升，到位后保持。")
    parser.add_argument("--start-us", type=float, default=1400.0,
                        help="起点脉宽 µs（默认 1400）")
    parser.add_argument("--end-us", type=float, default=1600.0,
                        help="终点脉宽 µs（默认 1600）")
    parser.add_argument("--duration", type=float, default=4.0,
                        help="起点到终点的上升时间秒（默认 4）")
    args = parser.parse_args(argv)

    if not (MIN_US <= args.start_us <= MAX_US):
        print("起点脉宽 %.1f µs 超出已实测范围 %d–%d µs。"
              % (args.start_us, int(MIN_US), int(MAX_US)), file=sys.stderr)
        sys.exit(2)
    if not (MIN_US <= args.end_us <= MAX_US):
        print("终点脉宽 %.1f µs 超出已实测范围 %d–%d µs。"
              % (args.end_us, int(MIN_US), int(MAX_US)), file=sys.stderr)
        sys.exit(2)
    if args.end_us <= args.start_us:
        print("终点脉宽必须大于起点脉宽（%.1f ≤ %.1f）。"
              % (args.end_us, args.start_us), file=sys.stderr)
        sys.exit(2)
    if not (args.duration > 0):
        print("上升时间必须大于 0。", file=sys.stderr)
        sys.exit(2)
    return args


def clear_cnf_bit0():
    try:
        raw = subprocess.check_output(["busybox", "devmem", CNF_ADDR, "32"])
    except (OSError, subprocess.CalledProcessError) as exc:
        raise SystemExit("读取 CNF 失败（需 root 且 busybox devmem 可用）: %s" % exc)
    value = int(raw.decode("utf-8").strip(), 0)
    new_value = value & ~0x1
    try:
        subprocess.check_call(
            ["busybox", "devmem", CNF_ADDR, "32", "0x%08X" % new_value])
    except (OSError, subprocess.CalledProcessError) as exc:
        raise SystemExit("写入 CNF 失败: %s" % exc)
    return value, new_value


def main():
    # 参数校验先于任何 GPIO 操作；无效时在此退出。
    args = parse_args(sys.argv[1:])

    import Jetson.GPIO as GPIO

    num_steps = max(1, int(round(args.duration / STEP_INTERVAL_S)))
    step_us = (args.end_us - args.start_us) / float(num_steps)
    step_period = args.duration / float(num_steps)

    print("起点 %.1f µs -> 终点 %.1f µs，上升时间 %.1f s，%d 步（约 %.1f µs/步，每 %.2f s 一步）"
          % (args.start_us, args.end_us, args.duration, num_steps,
             step_us, step_period))

    pwm = None
    try:
        GPIO.setmode(GPIO.BOARD)
        GPIO.setup(PIN_BOARD, GPIO.OUT)
        pwm = GPIO.PWM(PIN_BOARD, PWM_HZ)
        pwm.start(args.start_us / US_PER_DUTY_PCT)
        print("已输出起点 %.1f µs（占空比 %.4f%%）。"
              % (args.start_us, args.start_us / US_PER_DUTY_PCT))

        original, new_value = clear_cnf_bit0()
        print("CNF %s: 0x%08X -> 0x%08X（仅清 bit 0）"
              % (CNF_ADDR, original, new_value))

        print("起点保持 %.1f s ..." % HOLD_START_S)
        time.sleep(HOLD_START_S)

        for i in range(1, num_steps + 1):
            if i == num_steps:
                pulse = args.end_us
            else:
                pulse = args.start_us + i * step_us
            pwm.ChangeDutyCycle(pulse / US_PER_DUTY_PCT)
            time.sleep(step_period)

        print("已到达终点 %.1f µs（占空比 %.4f%%），保持中。按 Ctrl+C 停止。"
              % (args.end_us, args.end_us / US_PER_DUTY_PCT))
        while True:
            time.sleep(3600)
    except KeyboardInterrupt:
        print("")
        print("收到 Ctrl+C，停止。")
    finally:
        if pwm is not None:
            try:
                pwm.stop()
            except Exception:
                pass
        try:
            GPIO.cleanup(PIN_BOARD)
        except Exception:
            pass
        print("PWM 已停止，GPIO 已清理。")


if __name__ == "__main__":
    main()
