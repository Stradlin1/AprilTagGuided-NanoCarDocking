## package_cardemo_base

| 项目 | 内容 |
|---|---|
| 功能包 | `package_cardemo_base` |
| 系统 | Ubuntu 24.04，ROS 2 Jazzy，C++17 |
| 平台 | cardemo |
| 版本 | 0.1.0 |
| 创建日期 | 2026-11-01 |
| 维护者 | liyongcheng（沿用所提供 Skill 的默认元信息） |

## 简介

cardemo 底盘 USB 串口驱动。将 STM32 的编码器速度、MPU6050 原始惯性测量及电池电压发布到 ROS 2；订阅 `/cmd_vel` 发送底盘运动指令。支持串口断线后自动恢复以及速度指令超时停车。

## 接口

| 方向 | 话题 | 消息类型 | 单位或说明 |
|---|---|---|---|
| 发布 | `/cardemo/imu/mpu6050/data_raw` | `sensor_msgs/msg/Imu` | m/s²、rad/s；不含有效 orientation |
| 发布 | `/cardemo/odom/wheel/data_raw` | `nav_msgs/msg/Odometry` | 平面位姿 m / rad；速度 m/s / rad/s |
| 发布 | `/cardemo/voltage` | `std_msgs/msg/Float32` | V，实际电池电压，非剩余电量百分比 |
| 订阅 | `/cmd_vel` | `geometry_msgs/msg/Twist` | `linear.x/y` (m/s)、`angular.z` (rad/s) |

IMU、Odometry 使用 `SensorDataQoS`（best effort）；Voltage 采用可靠 QoS、depth=10；`/cmd_vel` 使用可靠 QoS、depth=10。IMU `frame_id=imu_link`，里程计 `header.frame_id=odom`、`child_frame_id=base_link`，可在配置中修改。当前**不发布 TF**。话题时间戳采用 ROS 2 主机接收时钟，因为 MCU 帧中没有硬件时间戳。

## 错误码

暂无对外专用错误码；串口初始化失败时节点以非零退出码结束，详细原因通过 ROS 2 日志输出。

## 特性

- 接收固定 24 字节 `7B ... XOR 7D` 状态帧，兼容存在自动回充硬件时紧随的 8 字节 `7C ... XOR 7F` 数据。
- MPU6050 原始计数转换到国际单位制，默认采用 ±2g / ±250°/s 的常见灵敏度；**必须与实际固件寄存器配置核实**。
- 轮式里程计由底盘正运动学速度反馈积分，不是融合定位，长期运行会有累计漂移；长时间丢帧期间不跨段积分。
- `/cmd_vel` 接收有效指令后以 20 Hz 连续发送 11 字节控制帧；最后一条有效命令超过 **2.0 秒**未更新，持续发送零速度，直到新命令到达；在收到首条命令之前不抢占其他底盘控制通道。
- 只在统计窗口输出 RX、IMU、ODOM、VOLTAGE、TX 频率；不逐帧记录具体传感器数据。故障、超时与恢复仍输出事件日志。

## 使用

### 依赖与设备

确认系统已安装 `ros-jazzy-desktop`、`python3-colcon-common-extensions` 及 ROS 2 标准消息包。串口默认为 `/dev/ttyACM0`，串口参数为 115200/8N1。若访问权限不足，优先将登录用户加入 `dialout` 组并重新登录，避免长期以 root 运行。

### 编译

```bash
mkdir -p ~/cardemo_ws/src
# 将 package_cardemo_base 整个目录复制到 ~/cardemo_ws/src/
cd ~/cardemo_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select package_cardemo_base
source install/setup.bash
```

### 启动

```bash
ros2 launch package_cardemo_base base.launch.py
```

### 查看数据频率

```bash
ros2 topic hz /cardemo/imu/mpu6050/data_raw
ros2 topic hz /cardemo/odom/wheel/data_raw
ros2 topic hz /cardemo/voltage
```

注意：IMU 和轮式里程计采用 best-effort QoS，使用 `ros2 topic echo` 时如有 QoS 不兼容问题，可添加 `--qos-reliability best_effort`。

### 发送控制命令

启动前确保轮胎离地或机械急停可用，并核实底盘驱动方向、速度限制以及 MCU 固件的失控保护。示例为零速度指令：

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}'
```

控制参数在 `config/master_manager.yaml` 中维护，默认值包括：

```yaml
cmd_timeout_sec: 2.0  # < 接收指令超过 2 秒未更新时持续发送零速度；单位 s
tx_rate_hz: 20  # < 已接收首条速度指令后的控制发送频率；单位 Hz
accel_lsb_per_g: 16384.0  # < 加速度计量程 ±2g 时的原始计数灵敏度；LSB/g
gyro_lsb_per_dps: 131.0  # < 陀螺仪量程 ±250°/s 时的原始计数灵敏度；LSB/(°/s)
```

默认线速度限幅 1 m/s、角速度限幅 2 rad/s 是初始安全配置，并非设备额定能力，必须结合底盘机械与驱动参数修订。速度映射只使用 `linear.x/y` 和 `angular.z`，其余 Twist 分量被忽略；普通控制模式字节为 `0x00`。若当前 MCU 处于上电初始控制禁止窗口，则这期间的指令可能被固件忽略。

## 依赖

`rclcpp`、`geometry_msgs`、`nav_msgs`、`sensor_msgs`、`std_msgs`、`builtin_interfaces`、`ament_cmake`、`launch_ros`，以及 Ubuntu/Linux 提供的 POSIX serial、poll、eventfd。
