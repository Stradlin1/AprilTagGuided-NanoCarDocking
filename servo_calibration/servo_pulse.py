#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""给 MG996R 发送指定 PWM 脉宽，让剪叉升降台停在对应位置，手动量高。

用法: sudo python3 servo_pulse.py <脉宽µs>

Jetson Nano / Jetson.GPIO 2.0.17 / BOARD Pin 32 / 50 Hz 硬件 PWM。
占空比(%) = 脉宽(µs) / 200。脉宽可随意输入，只要求落在 50 Hz
一个周期内（0 < 脉宽 < 20000 µs）。
"""

import subprocess
import sys
import time

PIN_BOARD = 32
PWM_HZ = 50
CNF_ADDR = "0x6000d504"
US_PER_DUTY_PCT = 200.0
PERIOD_US = 20000.0   # 50 Hz 一个周期


def parse_pulse(argv):
    if len(argv) != 2:
        print("用法: sudo python3 servo_pulse.py <脉宽µs>", file=sys.stderr)
        print("脉宽须满足 0 < 脉宽 < 20000 µs（50 Hz 一个周期）。",
              file=sys.stderr)
        sys.exit(2)
    raw = argv[1].strip()
    try:
        pulse = float(raw)
    except ValueError:
        print("脉宽无效，无法解析为数值: %r" % raw, file=sys.stderr)
        sys.exit(2)
    if not (0.0 < pulse < PERIOD_US):
        print("脉宽 %.1f µs 无效：必须大于 0 且小于 %.0f µs。"
              % (pulse, PERIOD_US), file=sys.stderr)
        sys.exit(2)
    return pulse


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
    pulse = parse_pulse(sys.argv)

    import Jetson.GPIO as GPIO

    duty = pulse / US_PER_DUTY_PCT
    pwm = None
    try:
        GPIO.setmode(GPIO.BOARD)
        GPIO.setup(PIN_BOARD, GPIO.OUT)
        pwm = GPIO.PWM(PIN_BOARD, PWM_HZ)
        pwm.start(duty)
        print("目标脉宽: %.1f µs, 占空比: %.4f%%" % (pulse, duty))

        original, new_value = clear_cnf_bit0()
        print("CNF %s: 0x%08X -> 0x%08X（仅清 bit 0）"
              % (CNF_ADDR, original, new_value))

        print("保持该位置。按 Ctrl+C 停止并清理。")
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
