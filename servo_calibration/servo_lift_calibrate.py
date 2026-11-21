#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""MG996R 单舵机剪叉升降台：PWM 脉宽 -> 台面抬升高度 标定。

硬件（保持不变）：
  Jetson Nano，Pin 32（GPIO.BOARD），50 Hz 硬件 PWM，Jetson.GPIO 2.0.17。
  初始化顺序：GPIO.setup(32, OUT) -> 启动 PWM -> 清除 0x6000d504 的 bit 0。

模式：
  measure --mode dry-run   不导入 Jetson.GPIO，不访问 /dev/mem，只模拟流程
  measure --mode real      实测 500–2500 µs，每 100 µs 一档
  measure --custom-range   自定义区间，输出旧版四列 CSV
  analyze                  离线查表，自定义测量的四列 CSV
  check                    只做预检，不启动 PWM

本程序不读取舵机角度，也不需要剪叉臂/齿条几何尺寸。
Python 3.6+，仅使用标准库。
"""

import argparse
import bisect
import csv
import datetime
import io
import math
import mmap
import os
import signal
import struct
import sys
import time

# ---------------------------------------------------------------------------
# 硬件常量
# ---------------------------------------------------------------------------
PIN_BOARD = 32
PWM_FREQ_HZ = 50
PULSE_US_PER_DUTY_PCT = 200.0   # 50 Hz: duty(%) = pulse_us / 200
CNF_ADDR = 0x6000d504
CNF_BIT = 0

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
DEFAULT_DATA_ROOT = os.path.join(SCRIPT_DIR, "data")

SOURCE_DRYRUN = "dryrun"
SOURCE_REAL = "real"

DIR_UP = "上升"
DIR_DOWN = "下降"
DIR_ORDER = [DIR_UP, DIR_DOWN]

DIRECTION_ALIASES = {
    "上升": DIR_UP,
    "up": DIR_UP,
    "ascend": DIR_UP,
    "ascending": DIR_UP,
    "rise": DIR_UP,
    "下降": DIR_DOWN,
    "down": DIR_DOWN,
    "descend": DIR_DOWN,
    "descending": DIR_DOWN,
    "fall": DIR_DOWN,
}

SWEEP_START_US = 500
SWEEP_END_US = 2500
SWEEP_STEP_US = 100
SWEEP_INITIAL_US = 1500

SWEEP_CSV_FIELDS = ["pulse_us", "height_mm"]
CSV_FIELDS = SWEEP_CSV_FIELDS + ["lift_mm", "direction"]


# ---------------------------------------------------------------------------
# 基础工具
# ---------------------------------------------------------------------------
class UserAbort(Exception):
    """用户主动中止 / 输入结束。"""


class SkipPoint(Exception):
    """跳过当前测点。"""


class EndRound(Exception):
    """结束当前轮。"""


class PreflightError(Exception):
    """实机预检失败。"""


def say(msg=""):
    print(msg, flush=True)


def warn(msg):
    print("警告: " + str(msg), flush=True)


def err(msg):
    print("错误: " + str(msg), file=sys.stderr, flush=True)


_UTF8_FORCED = [False]


def force_utf8():
    """sudo/最小环境下把 stdout/stderr 固定为 UTF-8，避免中文提示编码失败。"""
    if _UTF8_FORCED[0]:
        return
    _UTF8_FORCED[0] = True
    for name in ("stdout", "stderr"):
        stream = getattr(sys, name)
        if getattr(stream, "buffer", None) is None:
            continue
        try:
            stream.flush()
        except Exception:
            pass
        try:
            setattr(
                sys,
                name,
                io.TextIOWrapper(
                    stream.buffer,
                    encoding="utf-8",
                    errors="replace",
                    line_buffering=True,
                ),
            )
        except Exception:
            pass


def ask_raw(prompt):
    try:
        return input(prompt)
    except EOFError:
        raise UserAbort("输入结束 (EOF)")


def ask_float(prompt, positive=False):
    while True:
        s = ask_raw(prompt).strip()
        if s == "":
            say("  需要输入一个数值。")
            continue
        try:
            value = float(s)
        except ValueError:
            say("  无法解析为数值: %r" % s)
            continue
        if not math.isfinite(value):
            say("  必须是有限数值。")
            continue
        if positive and value <= 0:
            say("  必须大于 0。")
            continue
        return value


def ask_yes_no(prompt, default=True):
    hint = "[Y/n]" if default else "[y/N]"
    while True:
        s = ask_raw("%s %s " % (prompt, hint)).strip().lower()
        if s == "":
            return default
        if s in ("y", "yes", "是"):
            return True
        if s in ("n", "no", "否"):
            return False
        say("  请输入 y 或 n。")


def fmt_num(value, digits):
    if value is None:
        return ""
    return ("%." + str(digits) + "f") % value


# ---------------------------------------------------------------------------
# 安全脉宽区间
# ---------------------------------------------------------------------------
class SafePulseRange(object):
    """由人工确认的脉宽区间；所有输出都必须经过这里校验。"""

    def __init__(self, min_us, max_us, ref_us):
        for name, value in (
            ("最小脉宽", min_us),
            ("最大脉宽", max_us),
            ("参考脉宽", ref_us),
        ):
            if not math.isfinite(value):
                raise ValueError("%s 必须是有限数值。" % name)
        if min_us <= 0:
            raise ValueError("最小脉宽必须大于 0 µs。")
        if max_us >= 20000.0:
            raise ValueError("最大脉宽必须小于 20000 µs（50 Hz 周期）。")
        if min_us >= max_us:
            raise ValueError("最小脉宽必须小于最大脉宽。")
        if not (min_us <= ref_us <= max_us):
            raise ValueError(
                "参考脉宽必须在 [%.3f, %.3f] µs 内。" % (min_us, max_us)
            )
        self.min_us = float(min_us)
        self.max_us = float(max_us)
        self.ref_us = float(ref_us)

    def duty(self, pulse_us):
        return pulse_us / PULSE_US_PER_DUTY_PCT

    def validate(self, pulse_us):
        if not math.isfinite(pulse_us):
            raise ValueError("脉宽必须是有限数值。")
        if pulse_us < self.min_us or pulse_us > self.max_us:
            raise ValueError(
                "脉宽 %.3f µs 超出已确认的安全区间 [%.3f, %.3f] µs。"
                % (pulse_us, self.min_us, self.max_us)
            )
        return pulse_us


def _cli_or_prompt(args, attr, prompt):
    value = getattr(args, attr)
    if value is not None:
        if not math.isfinite(value) or value <= 0 or value >= 20000.0:
            raise ValueError(
                "命令行参数 %s=%r 无效：必须是 (0, 20000) 内的有限数值。"
                % (attr, value)
            )
        return value
    return ask_float(prompt, positive=True)


def gather_config(args):
    say("")
    say("== 安全脉宽设置 ==")
    say("50 Hz 下：占空比(%) = 脉宽(µs) / 200。")
    say("程序只在你确认的区间内输出；不假定 1000–2000 µs 都能用。")

    all_from_cli = (
        args.min_pulse is not None
        and args.max_pulse is not None
        and args.ref_pulse is not None
    )
    while True:
        min_us = _cli_or_prompt(args, "min_pulse", "最小安全脉宽 (µs): ")
        max_us = _cli_or_prompt(args, "max_pulse", "最大安全脉宽 (µs): ")
        ref_us = _cli_or_prompt(args, "ref_pulse", "参考脉宽 (µs): ")
        try:
            rng = SafePulseRange(min_us, max_us, ref_us)
            break
        except ValueError as exc:
            if all_from_cli:
                raise
            warn(str(exc))
            say("请重新输入缺失或冲突的数值。")

    if rng.min_us < 500.0 or rng.max_us > 2500.0:
        warn(
            "输入区间超出 MG996R 常见 500–2500 µs；"
            "程序不会自行修改，请确认机械和供电允许。"
        )

    say("")
    say("  最小: %.3f µs  ->  %.4f %%" % (rng.min_us, rng.duty(rng.min_us)))
    say("  参考: %.3f µs  ->  %.4f %%" % (rng.ref_us, rng.duty(rng.ref_us)))
    say("  最大: %.3f µs  ->  %.4f %%" % (rng.max_us, rng.duty(rng.max_us)))
    return rng


# ---------------------------------------------------------------------------
# PWM 输出：dry-run / real
# ---------------------------------------------------------------------------
class DryRunServo(object):
    def __init__(self, rng, ref_pulse):
        self.rng = rng
        self.current = ref_pulse
        say("")
        say("[dry-run] 模拟初始化：Pin %d，%d Hz，参考 %.3f µs（%.4f%%）。"
            % (PIN_BOARD, PWM_FREQ_HZ, ref_pulse, rng.duty(ref_pulse)))
        say("[dry-run] 未导入 Jetson.GPIO，未访问 /dev/mem，未驱动舵机。")

    def set_pulse(self, pulse_us):
        self.rng.validate(pulse_us)
        self.current = pulse_us
        say("[dry-run] 模拟输出：脉宽 %.3f µs  ->  占空比 %.4f%%"
            % (pulse_us, self.rng.duty(pulse_us)))

    def stop(self):
        say("[dry-run] 模拟停止 PWM（未访问硬件）。")


class CnfRegister(object):
    """只改 0x6000d504 的 bit 0，其他位原样保留。"""

    def __init__(self):
        self.page_size = mmap.PAGESIZE
        self.base = CNF_ADDR & ~(self.page_size - 1)
        self.offset = CNF_ADDR - self.base
        self.fd = os.open("/dev/mem", os.O_RDWR | os.O_SYNC)
        self.mm = None
        try:
            self.mm = mmap.mmap(
                self.fd,
                self.page_size,
                mmap.MAP_SHARED,
                mmap.PROT_READ | mmap.PROT_WRITE,
                offset=self.base,
            )
        except Exception:
            os.close(self.fd)
            self.fd = None
            raise
        try:
            self.original = self.read()
        except Exception:
            self.close()
            raise
        say("[real] CNF 原始值: 0x%08X" % self.original)

    def read(self):
        return struct.unpack_from("<I", self.mm, self.offset)[0]

    def write(self, value):
        struct.pack_into("<I", self.mm, self.offset, value)
        try:
            self.mm.flush()
        except Exception:
            # 某些内核/设备映射不支持 msync；读回校验会兜底。
            pass

    def clear_bit0(self):
        value = self.read()
        new_value = value & ~(1 << CNF_BIT)
        if new_value != value:
            self.write(new_value)
        readback = self.read()
        if readback != new_value:
            raise RuntimeError(
                "CNF 写入校验失败：期望 0x%08X，读回 0x%08X"
                % (new_value, readback)
            )
        say("[real] CNF 新值: 0x%08X（bit %d 已清零，其他位保留）"
            % (readback, CNF_BIT))

    def restore_bit0(self):
        current = self.read()
        wanted = (current & ~(1 << CNF_BIT)) | (self.original & (1 << CNF_BIT))
        if wanted != current:
            self.write(wanted)
            readback = self.read()
            say("[real] CNF bit %d 已恢复到原值，当前 0x%08X"
                % (CNF_BIT, readback))
        else:
            say("[real] CNF bit %d 无需恢复。" % CNF_BIT)

    def close(self):
        if self.mm is not None:
            try:
                self.mm.close()
            except Exception:
                pass
            self.mm = None
        if self.fd is not None:
            try:
                os.close(self.fd)
            except Exception:
                pass
            self.fd = None


class CleanupSignals(object):
    """清理期间忽略再次 Ctrl+C / SIGTERM，保证 PWM 一定被停掉。"""

    def __enter__(self):
        self.old = {}
        for sig in (signal.SIGINT, signal.SIGTERM):
            try:
                self.old[sig] = signal.signal(sig, signal.SIG_IGN)
            except Exception:
                pass
        return self

    def __exit__(self, exc_type, exc, tb):
        for sig, handler in self.old.items():
            try:
                signal.signal(sig, handler)
            except Exception:
                pass
        return False


class JetsonServo(object):
    def __init__(self, gpio, rng, ref_pulse, restore_cnf=True):
        self.GPIO = gpio
        self.rng = rng
        self.current = ref_pulse
        self.pwm = None
        self.cnf = None
        self.restore_cnf = restore_cnf
        self.stopped = False
        try:
            say("")
            say("[real] 初始化 GPIO：Pin %d，%d Hz..." % (PIN_BOARD, PWM_FREQ_HZ))
            gpio.setmode(gpio.BOARD)
            gpio.setup(PIN_BOARD, gpio.OUT)
            self.pwm = gpio.PWM(PIN_BOARD, PWM_FREQ_HZ)
            self.pwm.start(rng.duty(ref_pulse))
            say("[real] PWM 已启动：参考 %.3f µs（%.4f%%）。"
                % (ref_pulse, rng.duty(ref_pulse)))
            self.cnf = CnfRegister()
            self.cnf.clear_bit0()
            time.sleep(0.2)
        except BaseException:
            # 包括 Ctrl+C：初始化中途也必须停止 PWM、清理 GPIO。
            with CleanupSignals():
                self.stop()
            raise

    def set_pulse(self, pulse_us):
        self.rng.validate(pulse_us)
        if self.pwm is None:
            raise RuntimeError("PWM 尚未初始化。")
        self.pwm.ChangeDutyCycle(self.rng.duty(pulse_us))
        self.current = pulse_us
        say("[real] 输出：脉宽 %.3f µs  ->  占空比 %.4f%%"
            % (pulse_us, self.rng.duty(pulse_us)))

    def stop(self):
        if self.stopped:
            return
        self.stopped = True
        say("")
        say("[real] 停止 PWM 并清理 GPIO...")
        if self.pwm is not None:
            try:
                self.pwm.stop()
                say("[real] PWM 已停止。")
            except Exception as exc:
                warn("停止 PWM 时出错: %s" % exc)
        try:
            self.GPIO.cleanup(PIN_BOARD)
            say("[real] GPIO.cleanup(%d) 完成。" % PIN_BOARD)
        except Exception as exc:
            warn("GPIO.cleanup 时出错: %s" % exc)
        if self.cnf is not None:
            if self.restore_cnf:
                try:
                    self.cnf.restore_bit0()
                except Exception as exc:
                    warn("恢复 CNF 时出错: %s" % exc)
            self.cnf.close()
            self.cnf = None
        self.pwm = None


# ---------------------------------------------------------------------------
# 实机预检
# ---------------------------------------------------------------------------
def detect_container():
    markers = []
    if os.path.exists("/.dockerenv"):
        markers.append("/.dockerenv")
    for path in ("/proc/1/cgroup", "/proc/self/cgroup"):
        try:
            with io.open(path, "r", encoding="utf-8", errors="replace") as handle:
                text = handle.read()
        except OSError:
            continue
        for key in ("docker", "containerd", "kubepods", "lxc", "podman"):
            if key in text:
                markers.append("%s 含 %s" % (path, key))
                break
    env_container = os.environ.get("container")
    if env_container:
        markers.append("环境变量 container=%s" % env_container)
    unique = []
    for marker in markers:
        if marker not in unique:
            unique.append(marker)
    return unique


def host_run_hint():
    return (
        "\n请在 Jetson Nano 宿主机（不是 cardemo 容器）上运行：\n"
        "  sudo python3 %s measure --mode real\n"
        "如果代码只在容器里，请先复制到宿主机可见目录，例如：\n"
        "  docker cp cardemo:/car_demo/servo_calibration ~/servo_calibration\n"
        "不要为了访问 GPIO/PWM//dev/mem 把容器改成 privileged。\n"
        % os.path.abspath(__file__)
    )


def preflight_real(allow_container=False):
    say("== 实机模式预检 ==")
    if sys.version_info < (3, 6):
        raise PreflightError("需要 Python 3.6 或更高版本，当前为 %s。"
                             % sys.version.split()[0])

    markers = detect_container()
    if markers:
        if not allow_container:
            raise PreflightError(
                "检测到容器环境：%s\n"
                "实机模式必须在 Nano 宿主机运行，容器内不能假定能访问 GPIO/PWM//dev/mem。"
                % "; ".join(markers)
                + host_run_hint()
            )
        warn("检测到容器环境（%s），但使用了 --allow-container，继续。"
             % "; ".join(markers))

    try:
        with io.open("/proc/device-tree/model", "r",
                     encoding="utf-8", errors="replace") as handle:
            model = handle.read().strip("\x00 \n")
        say("设备: %s" % model)
    except Exception:
        warn("无法读取 /proc/device-tree/model，继续检查。")

    try:
        import Jetson.GPIO as gpio
    except Exception as exc:
        raise PreflightError(
            "无法导入 Jetson.GPIO: %s\n"
            "宿主机安装：sudo pip3 install Jetson.GPIO==2.0.17"
            % exc
            + host_run_hint()
        )

    version = getattr(gpio, "VERSION", "unknown")
    say("Jetson.GPIO: %s" % version)
    if not hasattr(gpio, "PWM"):
        raise PreflightError("当前 Jetson.GPIO 没有 PWM 接口，无法继续。")

    if not os.path.exists("/dev/mem"):
        raise PreflightError(
            "/dev/mem 不存在。实机模式需要它来清除 Pin %d 的 CNF bit %d。"
            % (PIN_BOARD, CNF_BIT)
            + host_run_hint()
        )
    try:
        fd = os.open("/dev/mem", os.O_RDWR | os.O_SYNC)
        os.close(fd)
    except OSError as exc:
        raise PreflightError(
            "/dev/mem 读写打开失败: %s\n"
            "这通常是权限不足（/dev/mem 一般需要 root）。"
            % exc
            + host_run_hint()
        )
    say("/dev/mem 读写权限: OK")

    if not os.path.isdir("/sys/class/pwm"):
        raise PreflightError(
            "未找到 /sys/class/pwm。Jetson.GPIO 的硬件 PWM 需要 PWM sysfs；"
            "请确认在 Nano 宿主机运行，且没有改动设备树/Jetson-IO 配置。"
            + host_run_hint()
        )
    say("/sys/class/pwm: OK")

    if os.geteuid() != 0:
        warn("当前不是 root，但 /dev/mem 可打开；若后续 mmap/寄存器访问失败，请用 sudo。")

    say("预检通过（尚未启动 PWM，未改动寄存器）。")
    return gpio


# ---------------------------------------------------------------------------
# 交互与记录
# ---------------------------------------------------------------------------
def prompt_pulse(default_us, rng):
    while True:
        s = ask_raw(
            "测点脉宽 µs（回车=%.1f，输入 s 跳过，q 结束本轮）: " % default_us
        ).strip().lower()
        if s == "s":
            raise SkipPoint()
        if s == "q":
            raise EndRound()
        if s == "":
            pulse = float(default_us)
        else:
            try:
                pulse = float(s)
            except ValueError:
                say("  无法解析为数值: %r" % s)
                continue
        try:
            rng.validate(pulse)
            return pulse
        except ValueError as exc:
            say("  %s" % exc)


def prompt_height():
    while True:
        s = ask_raw(
            "台面停稳后输入尺量高度 H (mm；输入 s 跳过本点，q 结束本轮): "
        ).strip().lower()
        if s == "s":
            raise SkipPoint()
        if s == "q":
            raise EndRound()
        if s == "":
            say("  需要输入高度数值。")
            continue
        try:
            value = float(s)
        except ValueError:
            say("  无法解析为数值: %r" % s)
            continue
        if not math.isfinite(value):
            say("  必须是有限数值。")
            continue
        return value


def capture_reference(servo, rng):
    say("")
    say("== 参考位置 ==")
    say("参考脉宽就是 H0 对应的位置；lift = H - H0。")
    say("当前脉宽 %.3f µs（占空比 %.4f%%）。"
        % (servo.current, rng.duty(servo.current)))
    say("台面停稳后再量高度；整个会话保持同一高度基准。")
    h0 = ask_float("参考高度 H0 (mm): ")
    say("参考高度 H0 = %.3f mm。以后每点记录 lift = H - %.3f。"
        % (h0, h0))
    return h0


def ask_direction():
    say("")
    say("== 本轮测量方向 ==")
    say("  1) %s" % DIR_UP)
    say("  2) %s" % DIR_DOWN)
    while True:
        s = ask_raw("输入 1 或 2（默认 1）: ").strip()
        if s == "" or s == "1":
            return DIR_UP
        if s == "2":
            return DIR_DOWN
        say("请输入 1 或 2。")


def ask_pulse_order(direction):
    default = "1" if direction == DIR_UP else "2"
    say("")
    say("本轮脉宽输出顺序：")
    say("  1) 从低到高")
    say("  2) 从高到低")
    say("方向标签以你观察到的实际升降为准；顺序可以任意，下面每个点也能改。")
    while True:
        s = ask_raw("输入 1 或 2（默认 %s）: " % default).strip()
        if s == "":
            s = default
        if s == "1":
            return "low_to_high"
        if s == "2":
            return "high_to_low"
        say("请输入 1 或 2。")


def ask_point_count():
    while True:
        s = ask_raw("本轮测点数（建议 5–8，默认 6，范围 1–20）: ").strip()
        if s == "":
            return 6
        try:
            value = int(s)
        except ValueError:
            say("请输入整数。")
            continue
        if value < 1 or value > 20:
            say("测点数必须在 1–20 之间。")
            continue
        return value


class CsvRecorder(object):
    def __init__(self, path, fields=CSV_FIELDS):
        self.path = path
        self.count = 0
        self.handle = open(path, "w", newline="", encoding="utf-8")
        self.writer = csv.DictWriter(self.handle, fieldnames=fields)
        self.writer.writeheader()
        self._sync()

    def _sync(self):
        self.handle.flush()
        try:
            os.fsync(self.handle.fileno())
        except OSError:
            pass

    def write(self, pulse_us, height_mm, lift_mm=None, direction=None):
        row = {
            "pulse_us": fmt_num(pulse_us, 3),
            "height_mm": fmt_num(height_mm, 3),
        }
        if lift_mm is not None:
            row["lift_mm"] = fmt_num(lift_mm, 3)
            row["direction"] = direction
        self.writer.writerow(row)
        self._sync()
        self.count += 1

    def close(self):
        if self.handle is not None:
            try:
                self.handle.close()
            except Exception:
                pass
            self.handle = None


def make_data_path(data_root, mode):
    directory = os.path.join(data_root, mode)
    os.makedirs(directory, exist_ok=True)
    stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    base = "pwm_height_%s_%s" % (mode, stamp)
    for suffix in range(1000):
        name = base + ("" if suffix == 0 else "_%d" % suffix) + ".csv"
        path = os.path.join(directory, name)
        try:
            fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644)
            os.close(fd)
            return path
        except FileExistsError:
            continue
    raise RuntimeError("无法创建唯一的数据文件名。")


def run_fixed_sweep(servo, recorder):
    say("先逐档移动到 %d µs。台面停稳后再确认下一步。" % SWEEP_START_US)
    for pulse in range(SWEEP_INITIAL_US - SWEEP_STEP_US,
                       SWEEP_START_US - 1, -SWEEP_STEP_US):
        if not ask_yes_no("移动到 %d µs？" % pulse):
            raise UserAbort("已结束标定。")
        servo.set_pulse(pulse)

    pulses = range(SWEEP_START_US, SWEEP_END_US + 1, SWEEP_STEP_US)
    say("开始逐点实测。每次从同一基准面量到台面上的同一位置。")
    for index, pulse in enumerate(pulses, 1):
        say("测点 %d/%d：%d µs" % (index, len(pulses), pulse))
        if pulse != servo.current:
            if not ask_yes_no("输出 %d µs？" % pulse):
                raise UserAbort("已结束标定。")
            servo.set_pulse(pulse)
        height = ask_float("台面停稳后输入实测高度 (mm): ")
        recorder.write(pulse, height)
        say("已记录：%d µs → %.3f mm。" % (pulse, height))


def suggested_pulses(rng, order, count):
    if order == "low_to_high":
        start, end = rng.min_us, rng.max_us
    else:
        start, end = rng.max_us, rng.min_us
    if count == 1:
        return [start]
    step = (end - start) / float(count - 1)
    # 不四舍五入，保证建议值严格落在已确认区间内。
    return [start + step * i for i in range(count)]


def run_round(servo, recorder, rng, direction, order, count, h0):
    pulses = suggested_pulses(rng, order, count)
    say("")
    say("== 本轮：%s，%d 个测点，脉宽顺序 %s =="
        % (direction, count, order))
    say("建议脉宽: %s" % ", ".join("%.1f" % p for p in pulses))
    recorded = 0
    seen_pulses = set()

    for index, default_pulse in enumerate(pulses, 1):
        say("")
        say("--- 测点 %d/%d ---" % (index, count))
        try:
            pulse = prompt_pulse(default_pulse, rng)
        except SkipPoint:
            say("已跳过该测点。")
            continue
        except EndRound:
            say("结束本轮。")
            break

        if pulse in seen_pulses:
            warn("该脉宽本轮已经测过，仍按你的输入记录。")
        seen_pulses.add(pulse)

        # 关键：先确认脉宽，再输出；输出后保持 PWM，不自动停止。
        servo.set_pulse(pulse)
        try:
            height = prompt_height()
        except SkipPoint:
            say("未记录该点。")
            continue
        except EndRound:
            say("结束本轮。")
            break

        lift = height - h0
        recorder.write(pulse, height, lift, direction)
        recorded += 1
        say("已记录: 脉宽 %.3f µs，H=%.3f mm，lift=%+.3f mm，方向=%s"
            % (pulse, height, lift, direction))
        say("累计数据行数: %d" % recorder.count)

    return recorded


# ---------------------------------------------------------------------------
# 测量命令
# ---------------------------------------------------------------------------
def _sigterm_handler(signum, frame):
    raise KeyboardInterrupt()


def cmd_measure(args):
    old_term = None
    try:
        old_term = signal.signal(signal.SIGTERM, _sigterm_handler)
    except Exception:
        old_term = None
    try:
        return _cmd_measure(args)
    finally:
        if old_term is not None:
            try:
                signal.signal(signal.SIGTERM, old_term)
            except Exception:
                pass


def _cmd_measure(args):
    is_real = args.mode == "real"
    gpio = None

    if is_real:
        try:
            gpio = preflight_real(args.allow_container)
        except PreflightError as exc:
            err(str(exc))
            return 2
    else:
        say("== dry-run 模式 ==")
        say("不会导入 Jetson.GPIO，不会访问 /dev/mem，不会驱动舵机。")
        say("dry-run 数据与实车数据分目录保存。")

    custom_range = args.custom_range or any(
        value is not None for value in (args.min_pulse, args.max_pulse, args.ref_pulse)
    )
    if custom_range:
        try:
            rng = gather_config(args)
        except (ValueError, UserAbort) as exc:
            err(str(exc))
            return 2
    else:
        rng = SafePulseRange(SWEEP_START_US, SWEEP_END_US, SWEEP_INITIAL_US)
        say("固定测点：%d–%d µs，每 %d µs 记录一次实测高度。"
            % (SWEEP_START_US, SWEEP_END_US, SWEEP_STEP_US))
        if is_real:
            say("500–2500 µs 是待测区间。若接近机构限位，请停止测量。")

    if is_real:
        say("")
        say("!! 实车测试必须空载。")
        say("!! 如果舵机顶住、持续嗡响或台面异常，立即 Ctrl+C。")
        say("!! 停止 PWM 后不要依赖舵机托住台面。")
        try:
            answer = ask_raw("确认台面无负载、人员远离、可随时断电，输入 START 启动 PWM: ")
        except (UserAbort, KeyboardInterrupt) as exc:
            say("")
            warn("未启动 PWM：%s" % exc)
            return 1
        if answer.strip() != "START":
            say("未输入 START，已取消，未输出 PWM。")
            return 1

    mode_name = SOURCE_REAL if is_real else SOURCE_DRYRUN
    try:
        path = make_data_path(args.data_dir or DEFAULT_DATA_ROOT, mode_name)
    except Exception as exc:
        err("创建数据文件失败: %s" % exc)
        return 2
    fields = CSV_FIELDS if custom_range else SWEEP_CSV_FIELDS
    try:
        recorder = CsvRecorder(path, fields)
    except Exception as exc:
        err("初始化数据文件失败: %s" % exc)
        return 2

    say("")
    say("数据文件: %s" % path)
    say("CSV 字段: %s" % ", ".join(fields))

    servo = None
    exit_code = 0
    try:
        if is_real:
            servo = JetsonServo(
                gpio, rng, rng.ref_us, restore_cnf=not args.no_restore_cnf
            )
        else:
            servo = DryRunServo(rng, rng.ref_us)

        if custom_range:
            h0 = capture_reference(servo, rng)
            while True:
                direction = ask_direction()
                order = ask_pulse_order(direction)
                count = ask_point_count()
                recorded = run_round(
                    servo, recorder, rng, direction, order, count, h0
                )
                say("")
                say("本轮记录 %d 点；累计 %d 行。" % (recorded, recorder.count))
                if not ask_yes_no("是否继续测量（另一个方向或再加一轮）？", default=True):
                    break
        else:
            run_fixed_sweep(servo, recorder)
    except KeyboardInterrupt:
        say("")
        warn("收到 Ctrl+C，停止测量。")
        exit_code = 130
    except UserAbort as exc:
        say("")
        warn("中止：%s" % exc)
        exit_code = 1
    except Exception as exc:
        say("")
        err("运行失败: %s" % exc)
        exit_code = 2
    finally:
        with CleanupSignals():
            if servo is not None:
                servo.stop()
            recorder.close()

    say("")
    say("数据文件: %s（%d 行）" % (path, recorder.count))
    if is_real:
        say("PWM 已停止。不要依赖舵机托住台面，台面可能下落。")
    if exit_code == 130:
        say("已有数据已保留。")
    return exit_code


# ---------------------------------------------------------------------------
# 离线查表
# ---------------------------------------------------------------------------
class PiecewiseLinear(object):
    """一维分段线性插值；超出实测范围返回 None（不外推）。"""

    def __init__(self, xs, ys):
        pairs = sorted(zip(xs, ys))
        grouped = []
        for x, y in pairs:
            if grouped and abs(x - grouped[-1][0]) < 1e-9:
                grouped[-1][1].append(y)
            else:
                grouped.append([x, [y]])
        self.xs = [item[0] for item in grouped]
        self.ys = [sum(item[1]) / float(len(item[1])) for item in grouped]
        self.has_duplicates = any(len(item[1]) > 1 for item in grouped)

    def __call__(self, x):
        if not self.xs:
            return None
        if x < self.xs[0] - 1e-9 or x > self.xs[-1] + 1e-9:
            return None
        i = bisect.bisect_left(self.xs, x)
        if i <= 0:
            return self.ys[0]
        if i >= len(self.xs):
            return self.ys[-1]
        x0, x1 = self.xs[i - 1], self.xs[i]
        y0, y1 = self.ys[i - 1], self.ys[i]
        if abs(x1 - x0) < 1e-12:
            return y0
        t = (x - x0) / (x1 - x0)
        return y0 + t * (y1 - y0)

    def segments(self):
        result = []
        for i in range(len(self.xs) - 1):
            x0, x1 = self.xs[i], self.xs[i + 1]
            y0, y1 = self.ys[i], self.ys[i + 1]
            if abs(x1 - x0) < 1e-12:
                continue
            result.append((x0, x1, y0, y1, (y1 - y0) / (x1 - x0)))
        return result

    def domain(self):
        if not self.xs:
            return None
        return (self.xs[0], self.xs[-1])


def _row_float(row, key):
    value = row.get(key)
    if value is None:
        return None
    value = str(value).strip()
    if value == "":
        return None
    try:
        return float(value)
    except ValueError:
        return None


def normalize_direction(value):
    if value is None:
        return None
    key = str(value).strip()
    if key == "":
        return None
    # Python 3.6 没有 str.isascii()；lower() 对中文无影响。
    return DIRECTION_ALIASES.get(key.lower())


def load_csvs(paths):
    rows = []
    files = []
    skipped = 0
    unknown_direction = 0
    implied_h0 = []
    dryrun_paths = []

    for path in paths:
        if "dryrun" in path.lower():
            dryrun_paths.append(path)
        with open(path, "r", newline="", encoding="utf-8-sig") as handle:
            reader = csv.DictReader(handle)
            if reader.fieldnames is None:
                raise ValueError("CSV 没有表头: %s" % path)
            missing = [name for name in CSV_FIELDS if name not in reader.fieldnames]
            if missing:
                raise ValueError(
                    "%s 缺少必要列: %s" % (path, ", ".join(missing))
                )
            count = 0
            for raw in reader:
                pulse = _row_float(raw, "pulse_us")
                height = _row_float(raw, "height_mm")
                lift = _row_float(raw, "lift_mm")
                direction = normalize_direction(raw.get("direction"))
                if pulse is None or height is None or lift is None:
                    skipped += 1
                    continue
                if direction is None:
                    unknown_direction += 1
                    continue
                rows.append({
                    "pulse_us": pulse,
                    "height_mm": height,
                    "lift_mm": lift,
                    "direction": direction,
                })
                implied_h0.append(height - lift)
                count += 1
        files.append((path, count))

    if implied_h0:
        spread = max(implied_h0) - min(implied_h0)
        if spread > 0.05:
            warn(
                "CSV 中 height - lift 隐含的参考高度相差 %.3f mm；"
                "可能混合了不同 H0 的测量，请确认。" % spread
            )
    return rows, files, skipped, unknown_direction, dryrun_paths


def merge_duplicate_pulses(points):
    """points: [(pulse, height, lift)] -> merged points + duplicate messages."""
    ordered = sorted(points, key=lambda item: item[0])
    merged = []
    messages = []
    for pulse, height, lift in ordered:
        if merged and abs(pulse - merged[-1]["pulse_us"]) < 1e-9:
            merged[-1]["heights"].append(height)
            merged[-1]["lifts"].append(lift)
            merged[-1]["duplicate"] = True
        else:
            merged.append({
                "pulse_us": pulse,
                "heights": [height],
                "lifts": [lift],
                "duplicate": False,
            })
    result = []
    for item in merged:
        hs = item["heights"]
        ls = item["lifts"]
        if item["duplicate"]:
            messages.append(
                "重复脉宽 %.3f µs（%d 条），已取高度平均；建议复测。"
                % (item["pulse_us"], len(hs))
            )
            if max(hs) - min(hs) > 0.05:
                messages.append(
                    "重复脉宽 %.3f µs 的高度差为 %.3f mm，数据可能不一致。"
                    % (item["pulse_us"], max(hs) - min(hs))
                )
        result.append({
            "pulse_us": item["pulse_us"],
            "height_mm": sum(hs) / float(len(hs)),
            "lift_mm": sum(ls) / float(len(ls)),
        })
    return result, messages


def check_monotonic(points):
    """返回 (ok, issues, expected_sign)。

    points 已按脉宽升序。严格单调：相邻点 lift 必须同向变化且不能为平台。
    issues 为 (index0, index1, kind, delta) 列表。
    """
    if len(points) < 2:
        return False, [], None
    deltas = []
    for i in range(len(points) - 1):
        deltas.append(points[i + 1]["lift_mm"] - points[i]["lift_mm"])
    nonzero = [d for d in deltas if abs(d) > 1e-9]
    if not nonzero:
        return False, [], None

    net = points[-1]["lift_mm"] - points[0]["lift_mm"]
    expected = 1 if net > 0 else (-1 if net < 0 else None)

    issues = []
    for i, delta in enumerate(deltas):
        if abs(delta) <= 1e-9:
            issues.append((i, i + 1, "平台段", delta))
        elif expected is not None and (delta > 0) != (expected > 0):
            issues.append((i, i + 1, "反向", delta))
    if expected is None:
        # 净变化为 0 但存在非零段：必定有升有降。
        for i, delta in enumerate(deltas):
            if abs(delta) > 1e-9:
                issues.append((i, i + 1, "净变化为 0", delta))
    if issues:
        return False, issues, expected
    return True, [], expected


def issue_text(points, issue):
    i, j, kind, delta = issue
    a = points[i]
    b = points[j]
    return (
        "测点 #%d (pulse=%.3f, lift=%+.3f) -> #%d (pulse=%.3f, lift=%+.3f)："
        "Δ=%+.3f mm，%s"
        % (
            i + 1, a["pulse_us"], a["lift_mm"],
            j + 1, b["pulse_us"], b["lift_mm"],
            delta, kind,
        )
    )


def print_point_table(points):
    say("  #    脉宽(µs)    高度(mm)    抬升(mm)")
    for i, point in enumerate(points, 1):
        say(" %2d  %10.3f  %10.3f  %+10.3f"
            % (i, point["pulse_us"], point["height_mm"], point["lift_mm"]))


def print_segments(title, model, x_unit, y_unit):
    say(title)
    segments = model.segments()
    if not segments:
        say("  （点太少，无法形成分段。）")
        return
    for x0, x1, y0, y1, slope in segments:
        say("  [%.3f, %.3f] %s: 斜率 %+0.6f %s/%s"
            % (x0, x1, x_unit, slope, y_unit, x_unit))
    lo, hi = model.domain()
    say("  仅在 [%.3f, %.3f] %s 内查表；超出范围不外推。"
        % (lo, hi, x_unit))


def build_direction_result(points):
    merged, duplicate_messages = merge_duplicate_pulses(points)
    forward = PiecewiseLinear(
        [point["pulse_us"] for point in merged],
        [point["lift_mm"] for point in merged],
    )
    monotonic, issues, expected_sign = check_monotonic(merged)
    reverse = None
    reverse_reason = ""
    if len(merged) < 2:
        reverse_reason = "点数少于 2，无法形成反查分段"
    elif not monotonic:
        reverse_reason = "数据不单调，需复测后重新生成"
    else:
        reverse = PiecewiseLinear(
            [point["lift_mm"] for point in merged],
            [point["pulse_us"] for point in merged],
        )
    return {
        "points": merged,
        "duplicates": duplicate_messages,
        "forward": forward,
        "reverse": reverse,
        "reverse_reason": reverse_reason,
        "monotonic": monotonic,
        "issues": issues,
        "expected_sign": expected_sign,
    }


def query_forward(results, pulse):
    say("")
    say("查询脉宽 %.3f µs:" % pulse)
    any_ok = False
    for direction in DIR_ORDER:
        if direction not in results:
            continue
        model = results[direction]["forward"]
        value = model(pulse)
        if value is None:
            lo, hi = model.domain()
            say("  %s: 超出实测范围 [%.3f, %.3f] µs，不外推。"
                % (direction, lo, hi))
        else:
            say("  %s: 抬升 %+.3f mm" % (direction, value))
            any_ok = True
    if not any_ok:
        say("  （没有可用结果；可能是超出范围或该方向数据不足。）")


def query_reverse(results, lift):
    say("")
    say("反查抬升 %+.3f mm:" % lift)
    any_ok = False
    for direction in DIR_ORDER:
        if direction not in results:
            continue
        result = results[direction]
        model = result["reverse"]
        if model is None:
            say("  %s: 反查表未生成（%s）。" % (direction, result["reverse_reason"]))
            continue
        value = model(lift)
        if value is None:
            lo, hi = model.domain()
            say("  %s: 超出实测范围 [%.3f, %.3f] mm，不外推。"
                % (direction, lo, hi))
        else:
            say("  %s: 脉宽 %.3f µs" % (direction, value))
            any_ok = True
    if not any_ok:
        say("  （没有可用结果；可能是超出范围或反查表未生成。）")


def cmd_analyze(args):
    force_utf8()
    try:
        rows, files, skipped, unknown_direction, dryrun_paths = load_csvs(args.csv)
    except Exception as exc:
        err("读取 CSV 失败: %s" % exc)
        return 2

    say("== 数据概览 ==")
    for path, count in files:
        say("  文件: %s（%d 行）" % (path, count))
    if skipped:
        warn("跳过了 %d 行缺少必要数值的数据。" % skipped)
    if unknown_direction:
        warn("跳过了 %d 行 direction 无法识别的数据（应为 上升/下降）。"
             % unknown_direction)
    if dryrun_paths:
        warn("输入路径包含 dryrun，可能是模拟数据，不是实车实测：%s"
             % "; ".join(dryrun_paths))

    if not rows:
        err("没有可分析的数据行。")
        return 2

    by_dir = {}
    for row in rows:
        by_dir.setdefault(row["direction"], []).append(
            (row["pulse_us"], row["height_mm"], row["lift_mm"])
        )

    results = {}
    for direction in DIR_ORDER:
        if direction not in by_dir:
            continue
        result = build_direction_result(by_dir[direction])
        results[direction] = result
        points = result["points"]

        say("")
        say("== 方向 %s：%d 点 ==" % (direction, len(points)))
        for message in result["duplicates"]:
            warn(message)
        print_point_table(points)

        say("")
        print_segments("[正向查表] 脉宽 -> 抬升:", result["forward"], "µs", "mm")

        say("")
        if result["reverse"] is not None:
            say("[反查表] 抬升 -> 脉宽: 可用。")
            print_segments("  分段线性:", result["reverse"], "mm", "µs")
        else:
            say("[反查表] 未生成：%s。" % result["reverse_reason"])
            if result["issues"]:
                say("  以下相邻测点导致不单调，请复测这些位置：")
                for issue in result["issues"]:
                    say("  " + issue_text(points, issue))
            elif len(points) < 2:
                say("  该方向至少需要 2 个不同脉宽的测点。")

    if not results:
        err("没有可识别的方向数据。")
        return 2

    if args.pulse:
        for value in args.pulse:
            query_forward(results, value)
    if args.lift:
        for value in args.lift:
            query_reverse(results, value)

    if not args.pulse and not args.lift:
        say("")
        say("如需查表，可追加：--pulse 1500 或 --lift 50（可重复）。")

    return 0


# ---------------------------------------------------------------------------
# 检查命令
# ---------------------------------------------------------------------------
def cmd_check(args):
    force_utf8()
    say("Python: %s" % sys.version.split()[0])
    say("脚本: %s" % os.path.abspath(__file__))
    say("默认数据根目录: %s" % DEFAULT_DATA_ROOT)
    if args.mode == "dry-run":
        markers = detect_container()
        if markers:
            say("容器标记: %s" % "; ".join(markers))
        say("dry-run 检查通过：不会导入 Jetson.GPIO，不会访问 /dev/mem。")
        return 0

    try:
        preflight_real(args.allow_container)
    except PreflightError as exc:
        err(str(exc))
        return 2
    say("")
    say("实机预检通过。下一步在宿主机执行：")
    say("  sudo python3 %s measure --mode real" % os.path.abspath(__file__))
    return 0


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------
def build_parser():
    parser = argparse.ArgumentParser(
        description="MG996R 剪叉升降台：PWM 脉宽 -> 台面抬升高度 标定（Jetson Nano Pin 32 / 50 Hz）",
    )
    sub = parser.add_subparsers(dest="command")

    measure = sub.add_parser("measure", help="逐点实测 500–2500 µs，每 100 µs 一档")
    measure.add_argument(
        "--mode",
        choices=("dry-run", "real"),
        default="dry-run",
        help="dry-run（默认，不碰硬件）或 real（Nano 宿主机实机）",
    )
    measure.add_argument(
        "--custom-range", action="store_true",
        help="启用旧版自定义区间和四列 CSV",
    )
    measure.add_argument("--min-pulse", type=float, help="已确认安全的最小脉宽 (µs)")
    measure.add_argument("--max-pulse", type=float, help="已确认安全的最大脉宽 (µs)")
    measure.add_argument("--ref-pulse", type=float, help="参考脉宽 (µs)，对应 H0")
    measure.add_argument("--data-dir", default=None, help="数据根目录（默认脚本旁 data/）")
    measure.add_argument(
        "--allow-container",
        action="store_true",
        help="仅当容器已正确映射 GPIO/PWM//dev/mem 时使用；不建议",
    )
    measure.add_argument(
        "--no-restore-cnf",
        action="store_true",
        help="退出时不把 CNF bit 0 恢复为原值（默认恢复）",
    )
    measure.set_defaults(func=cmd_measure)

    analyze = sub.add_parser("analyze", help="离线分析自定义区间模式的四列 CSV")
    analyze.add_argument("csv", nargs="+", help="一个或多个测量 CSV")
    analyze.add_argument(
        "--pulse", type=float, action="append", default=None,
        help="查询某脉宽对应的抬升高度 (µs)，可重复",
    )
    analyze.add_argument(
        "--lift", type=float, action="append", default=None,
        help="查询某目标抬升高度对应的脉宽 (mm)，可重复",
    )
    analyze.set_defaults(func=cmd_analyze)

    check = sub.add_parser("check", help="只做预检，不启动 PWM")
    check.add_argument(
        "--mode", choices=("dry-run", "real"), default="real",
        help="默认检查实机环境",
    )
    check.add_argument(
        "--allow-container", action="store_true",
        help="仅当容器已正确映射 GPIO/PWM//dev/mem 时使用；不建议",
    )
    check.set_defaults(func=cmd_check)

    return parser


def main(argv=None):
    force_utf8()
    parser = build_parser()
    args = parser.parse_args(argv)
    if not getattr(args, "command", None):
        parser.print_help()
        return 2
    try:
        return args.func(args)
    except KeyboardInterrupt:
        say("")
        warn("已中断。")
        return 130


if __name__ == "__main__":
    sys.exit(main())
