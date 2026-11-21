#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""按目标抬升高度控制 MG996R 剪叉升降台（Jetson Nano / Pin 32 / 50 Hz）。

标定（已验证区间）：
  1500 µs -> 6.0 cm（60 mm）；脉宽每 +100 µs，抬升约 +3 mm
  pulse_us = 1500 + (H_mm - 60) * 100 / 3
  已实车验证的只有 1400–1600 µs（5.7–6.3 cm）；超出该区间属于外推，
  未经验证。输入范围不设标定限制，只受 50 Hz PWM 的物理周期限制：
  0 < pulse_us < 20000 µs，对应高度约 1.5–61.5 cm。

用法（宿主机或 CarDemo 容器均可，已实车验证）：
  宿主机：sudo python3 servo_height.py
  容器：  docker exec -it CarDemo bash 后执行
            PATH="/cardemo/gimbal_vendor/bin:$PATH" \
            PYTHONPATH=/cardemo/gimbal_vendor \
            /opt/gimbal-venv/bin/python servo_height.py
终端反复输入目标高度（cm）；输入 q 或按 Ctrl+C 退出。
程序没有高度传感器，只能按标定换算目标高度，不能确认实际到位。
退出时停止 PWM，不会自动回零。

CarDemo 容器是 privileged 且挂载了 /dev、/sys，用 gimbal_vendor/ 提供的
Jetson.GPIO 和 busybox 即可访问 GPIO/PWM//dev/mem，无需宿主机 sudo。
Python 3.6+，仅使用标准库。
"""

import io
import math
import signal
import subprocess
import sys
import time

PIN_BOARD = 32
PWM_HZ = 50
CNF_ADDR = "0x6000d504"
US_PER_DUTY_PCT = 200.0        # 50 Hz: 占空比(%) = 脉宽(µs) / 200

REF_PULSE_US = 1500.0
REF_HEIGHT_MM = 60.0
PERIOD_US = 20000.0            # 50 Hz 一个周期；脉宽必须落在 (0, 20000)

# 已实车验证的标定区间，仅用于提示；不限制输入。
CAL_MIN_PULSE_US = 1400.0
CAL_MAX_PULSE_US = 1600.0
CAL_MIN_HEIGHT_CM = 5.7
CAL_MAX_HEIGHT_CM = 6.3


def force_utf8():
    """sudo/最小环境下把输出固定为 UTF-8，避免中文提示编码失败。"""
    for name in ("stdout", "stderr"):
        stream = getattr(sys, name)
        if getattr(stream, "buffer", None) is None:
            continue
        try:
            stream.flush()
            setattr(sys, name, io.TextIOWrapper(
                stream.buffer, encoding="utf-8", errors="replace",
                line_buffering=True))
        except Exception:
            pass


def height_cm_to_pulse_us(height_cm):
    """厘米 -> 毫米 -> 脉宽（µs）。只做标定换算，不读取实际高度。"""
    height_mm = height_cm * 10.0
    return REF_PULSE_US + (height_mm - REF_HEIGHT_MM) * 100.0 / 3.0


def parse_height_cm(text):
    """返回 (脉宽µs, 错误信息)。输入无效时脉宽为 None。"""
    try:
        height_cm = float(text)
    except ValueError:
        return None, "无法解析为数值"
    if not math.isfinite(height_cm):
        return None, "必须是有限数值（不是 NaN 或无穷大）"
    pulse_us = height_cm_to_pulse_us(height_cm)
    # 不限制标定范围，但 50 Hz PWM 本身要求 0 < 脉宽 < 20000 µs。
    if pulse_us <= 0.0 or pulse_us >= PERIOD_US:
        return None, ("换算脉宽 %.1f µs 超出 50 Hz PWM 合法范围"
                      "（0–%.0f µs，约 1.5–61.5 cm）"
                      % (pulse_us, PERIOD_US))
    return pulse_us, None


def clear_cnf_bit0():
    """busybox devmem 读取 CNF，只清除 bit 0，保留其他位。"""
    try:
        raw = subprocess.check_output(["busybox", "devmem", CNF_ADDR, "32"])
    except (OSError, subprocess.CalledProcessError) as exc:
        raise RuntimeError("读取 CNF 失败（需 root 且可用 busybox devmem）: %s"
                           % exc)
    value = int(raw.decode("utf-8").strip(), 0)
    new_value = value & ~0x1
    try:
        subprocess.check_call(
            ["busybox", "devmem", CNF_ADDR, "32", "0x%08X" % new_value])
    except (OSError, subprocess.CalledProcessError) as exc:
        raise RuntimeError("写入 CNF 失败: %s" % exc)
    print("CNF %s: 0x%08X -> 0x%08X（仅清 bit 0，其他位保留）"
          % (CNF_ADDR, value, new_value))


def main():
    force_utf8()
    print("MG996R 剪叉升降台：按目标高度输出 PWM（BOARD Pin %d，%d Hz）"
          % (PIN_BOARD, PWM_HZ))
    print("标定：1500 µs = 6.0 cm；每 +100 µs 抬升约 +3 mm")
    print("已实车验证：1400–1600 µs（5.70–6.30 cm）；"
          "输入不设标定限制，超出为外推。")
    print("物理限制：0 < 脉宽 < 20000 µs（50 Hz），约 1.5–61.5 cm。")
    print("注意：无高度传感器，打印的是按标定换算的目标高度，"
          "不确认实际到位。")
    print("")

    try:
        import Jetson.GPIO as GPIO
    except Exception as exc:
        print("错误: 无法导入 Jetson.GPIO: %s" % exc, file=sys.stderr)
        print("宿主机需已安装 Jetson.GPIO；容器内请用 /opt/gimbal-venv/bin/python，"
              "并设置 PYTHONPATH=/cardemo/gimbal_vendor。", file=sys.stderr)
        return 2

    pwm = None
    current_pulse_us = REF_PULSE_US
    try:
        GPIO.setmode(GPIO.BOARD)
        GPIO.setup(PIN_BOARD, GPIO.OUT)
        pwm = GPIO.PWM(PIN_BOARD, PWM_HZ)
        pwm.start(REF_PULSE_US / US_PER_DUTY_PCT)
        print("PWM 已启动：目标高度 6.00 cm -> 脉宽 %.1f µs -> 占空比 %.4f%%"
              % (REF_PULSE_US, REF_PULSE_US / US_PER_DUTY_PCT))

        clear_cnf_bit0()
        time.sleep(0.2)

        print("")
        print("输入目标高度（cm；q 或 Ctrl+C 退出）：")
        while True:
            try:
                raw = input("目标高度 (cm): ")
            except EOFError:
                print("")
                print("输入结束。")
                break
            text = raw.strip()
            if text.lower() == "q":
                break

            pulse_us, message = parse_height_cm(text)
            if pulse_us is None:
                print("  输入无效：%s。保持当前输出 %.1f µs。"
                      % (message, current_pulse_us))
                continue

            duty = pulse_us / US_PER_DUTY_PCT
            pwm.ChangeDutyCycle(duty)
            current_pulse_us = pulse_us
            print("  目标高度 %.2f cm -> 脉宽 %.1f µs -> 占空比 %.4f%%"
                  % (float(text), pulse_us, duty))
            if not (CAL_MIN_PULSE_US <= pulse_us <= CAL_MAX_PULSE_US):
                print("  注意：超出已标定区间 %.1f–%.1f cm"
                      "（%.0f–%.0f µs），此值为外推，未经验证。"
                      % (CAL_MIN_HEIGHT_CM, CAL_MAX_HEIGHT_CM,
                         CAL_MIN_PULSE_US, CAL_MAX_PULSE_US))
    except KeyboardInterrupt:
        print("")
        print("收到 Ctrl+C。")
    except Exception as exc:
        print("")
        print("错误: %s" % exc, file=sys.stderr)
        return 2
    finally:
        # 清理期间忽略再次 Ctrl+C / SIGTERM，保证 PWM 一定被停止。
        for sig in (signal.SIGINT, signal.SIGTERM):
            try:
                signal.signal(sig, signal.SIG_IGN)
            except Exception:
                pass
        if pwm is not None:
            try:
                pwm.stop()
            except Exception as exc:
                print("警告: 停止 PWM 时出错: %s" % exc, file=sys.stderr)
        try:
            GPIO.cleanup(PIN_BOARD)
        except Exception:
            pass
        print("PWM 已停止，GPIO 已清理。程序退出，不会自动回零。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
