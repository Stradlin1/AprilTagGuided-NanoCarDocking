import subprocess
import threading
import time

import Jetson.GPIO as GPIO

PAN_PIN = 33
TILT_PIN = 18
PERIOD = 0.020
TILT_MOVE_SECONDS = 1.2

POSITIONS = {
    "0,0": (2000, 750),
    "0,1": (2000, 1500),
    "1,0": (500, 750),
    "-1,0": (2500, 750),
}

tilt_us = 750
tilt_until = 0.0
tilt_lock = threading.Lock()
stop_event = threading.Event()


def tilt_worker():
    while not stop_event.is_set():
        with tilt_lock:
            width_us = tilt_us
            deadline = tilt_until

        # 到位后停止脉冲，避免持续的软件 PWM 抖动。
        if time.monotonic() >= deadline:
            stop_event.wait(PERIOD)
            continue

        frame_start = time.perf_counter()
        GPIO.output(TILT_PIN, GPIO.HIGH)

        try:
            pulse_end = time.perf_counter() + width_us / 1_000_000
            while time.perf_counter() < pulse_end:
                pass
        finally:
            GPIO.output(TILT_PIN, GPIO.LOW)

        remaining = frame_start + PERIOD - time.perf_counter()
        if remaining > 0:
            stop_event.wait(remaining)


def clear_pan_gpio():
    devmem = ["busybox", "devmem", "0x6000d100", "32"]
    old = int(subprocess.check_output(devmem).strip(), 16)

    if old & 0x40:
        subprocess.check_call(devmem + [hex(old & ~0x40)])

    actual = int(subprocess.check_output(devmem).strip(), 16)
    if actual & 0x40:
        raise RuntimeError("水平轴 PE6 GPIO 清位失败")


GPIO.setmode(GPIO.BOARD)
GPIO.setup(PAN_PIN, GPIO.OUT)
GPIO.setup(TILT_PIN, GPIO.OUT, initial=GPIO.LOW)

pan_pwm = GPIO.PWM(PAN_PIN, 50)
tilt_thread = None

try:
    pan_pwm.start(2000 / 200.0)
    clear_pan_gpio()

    tilt_until = time.monotonic() + TILT_MOVE_SECONDS
    tilt_thread = threading.Thread(target=tilt_worker)
    tilt_thread.start()

    print("启动档位 (0,0)：水平 2000 µs，俯仰 750 µs")
    print("俯仰动作 1.2 秒后自动停发脉冲。")
    print("输入 0,0 / 0,1 / 1,0 / -1,0 切档。")
    print("输入 r 让当前俯仰档重新到位，q 退出。")

    while True:
        command = input("> ").strip().lower()
        command = command.replace("（", "(").replace("）", ")")
        command = command.replace("，", ",").replace(" ", "")
        command = command.replace("(", "").replace(")", "")

        if command == "q":
            break

        if command == "r":
            with tilt_lock:
                tilt_until = time.monotonic() + TILT_MOVE_SECONDS
            print("俯仰重新到位，目标 {} µs".format(tilt_us))
            continue

        if command not in POSITIONS:
            print("请输入有效档位、r 或 q。")
            continue

        pan_us, target_tilt_us = POSITIONS[command]
        pan_pwm.ChangeDutyCycle(pan_us / 200.0)

        with tilt_lock:
            tilt_changed = target_tilt_us != tilt_us
            if tilt_changed:
                tilt_us = target_tilt_us
                tilt_until = time.monotonic() + TILT_MOVE_SECONDS

        print(
            "目标档位 ({})：水平 {} µs，俯仰 {} µs".format(
                command, pan_us, target_tilt_us
            ),
            flush=True,
        )

except (KeyboardInterrupt, EOFError):
    pass
finally:
    stop_event.set()
    if tilt_thread is not None:
        tilt_thread.join()

    pan_pwm.stop()
    GPIO.output(TILT_PIN, GPIO.LOW)
    GPIO.cleanup([PAN_PIN, TILT_PIN])
    print("\n两轴 PWM 已停止。")
