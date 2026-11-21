# 云台控制（gimbal_control.py）

实车自动任务的安装、翻页笔发车和日志查看见 [Cardemo 实车使用方法](ros_dev/README.md#实车使用方法)。

两轴舵机云台（水平 pan + 俯仰 tilt），命令行交互式切换**四个固定档位**。在 **Jetson Nano 宿主机或 `CarDemo` 容器**内都能运行——`CarDemo` 容器是 privileged、root、挂载了 `/dev` 与 `/sys`，可直接访问 GPIO/PWM/`/dev/mem`；容器内未装系统的 Jetson.GPIO 和 busybox，用仓库自带的 [`gimbal_vendor/`](gimbal_vendor/) 即可。

## 硬件与引脚

| 轴 | 方向 | BOARD 引脚 | 驱动方式 |
|---|---|---|---|
| 水平轴 pan | 左右转头 | Pin 33 | 硬件 PWM（`GPIO.PWM`，50 Hz） |
| 俯仰轴 tilt | 上下俯仰 | Pin 18 | 软件位脉冲（后台线程，50 Hz） |

- 50 Hz 下占空比换算：`占空比(%) = 脉宽(µs) / 200`。
- 启动前需清一次引脚复用：`busybox devmem 0x6000d100 32` 清除 bit 0x40（PE6），否则水平轴不动作。对应代码里的 `clear_pan_gpio()`。

## 档位表

`POSITIONS` 字典定义，输入 `0,0` / `0,1` / `1,0` / `-1,0` 切换：

| 档位 | 水平 pan (µs) | 俯仰 tilt (µs) |
|---|---|---|
| 0,0（默认） | 2000 | 750 |
| 0,1 | 2000 | 1500 |
| 1,0 | 500 | 750 |
| -1,0 | 2500 | 750 |

这四档与外参标定程序 `biaoding/camera_extrinsics/easy_extrinsics/web_calibrate.py` 使用同一张表（`pose_0_0/pose_0_1/pose_1_0/pose_minus1_0`），改档位后对应的相机外参失效，需重新标定。

## 运行

### 在 `CarDemo` 容器内（推荐，无需 sudo）

```bash
docker exec -it CarDemo bash
PATH="/cardemo/gimbal_vendor/bin:$PATH" \
PYTHONPATH=/cardemo/gimbal_vendor \
/opt/gimbal-venv/bin/python /cardemo/gimbal_control.py
```

- `/opt/gimbal-venv/bin/python`：容器内专用的 gimbal venv Python（指向 `/usr/bin/python`）。
- `gimbal_vendor/`：提供容器里缺失的 `Jetson.GPIO` 和 `busybox`；`PYTHONPATH` 指向它才能 `import Jetson.GPIO`，`PATH` 指向它才能调用 `busybox devmem`。
- 容器内仓库挂载在 `/cardemo`（宿主机 `/car_demo`）。

### 在 Nano 宿主机

```bash
sudo python3 gimbal_control.py
```

宿主机需已安装 `Jetson.GPIO`，且 `busybox`（或 `devmem`）在 PATH 中。

两种方式启动后都先停在档位 `(0,0)`，打印提示后进入交互循环。

## 交互命令

| 输入 | 作用 |
|---|---|
| `0,0` / `0,1` / `1,0` / `-1,0` | 切到对应档位（pan 立即到位，tilt 运动 1.2 s） |
| `r` | 让当前俯仰档重新到位（重新发 1.2 s 脉冲） |
| `q` | 退出 |

输入支持全角括号/逗号（`（0，1）`）和多余空格，程序会归一化。

## 行为与注意

- **俯仰轴到位后停发脉冲**：tilt 由软件线程按 20 ms 周期发脉冲，运动 1.2 s（`TILT_MOVE_SECONDS`）后停止发脉冲，避免持续软件 PWM 抖动；此时舵机靠保持力矩/机械结构维持，不主动驱动。
- **水平轴由硬件 PWM 持续保持**：`GPIO.PWM` 一直在输出，切档用 `ChangeDutyCycle`。
- 退出时先停 PWM、拉低 Pin 18、`GPIO.cleanup([33, 18])`；被 `SIGKILL` 强杀时清理代码不执行，PWM 可能残留，最稳妥是断电重启。
- 需要 `Jetson.GPIO` 和 `busybox devmem`，且运行身份要能访问 `/dev/mem`（root 或 privileged）。容器内靠 `gimbal_vendor/` 提供这两样依赖；宿主机则需自行安装。

## 相关文件

- 升降机控制：[`servo_height.py`](servo_height.py) 与 [`servo_calibration/README.md`](servo_calibration/README.md)
- 云台四档外参标定：[`biaoding/camera_extrinsics/easy_extrinsics/README.md`](biaoding/camera_extrinsics/easy_extrinsics/README.md)
- 相机内参：`biaoding/camera_extrinsics/cam_usb_correct_python/camera_params.yaml`
