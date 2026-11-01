## package_cardemo_base

| Item | Value |
|---|---|
| Package | `package_cardemo_base` |
| Platform | Ubuntu 24.04, ROS 2 Jazzy, C++17 |
| Robot | cardemo |
| Version | 0.1.0 |
| Created | 2026-11-01 |
| Maintainer | liyongcheng (metadata from the supplied Skill) |

## Overview

USB serial base driver for cardemo. It publishes encoder-derived base velocity and integrated wheel odometry, raw MPU6050 inertial measurements, and battery voltage from an STM32 controller. It subscribes to `/cmd_vel` and sends serial velocity commands, with command timeout protection and automatic recovery after serial disconnection.

## Interfaces

| Direction | Topic | Message | Unit / note |
|---|---|---|---|
| Publish | `/cardemo/imu/mpu6050/data_raw` | `sensor_msgs/msg/Imu` | m/s² and rad/s; orientation unavailable |
| Publish | `/cardemo/odom/wheel/data_raw` | `nav_msgs/msg/Odometry` | planar pose in m/rad; velocity m/s and rad/s |
| Publish | `/cardemo/voltage` | `std_msgs/msg/Float32` | Volts, actual battery voltage, not state of charge |
| Subscribe | `/cmd_vel` | `geometry_msgs/msg/Twist` | `linear.x/y` in m/s; `angular.z` in rad/s |

IMU and odometry use best-effort `SensorDataQoS`. Voltage uses reliable QoS depth 10; `/cmd_vel` uses reliable QoS depth 10. Default frames are `imu_link`, `odom`, and `base_link`, respectively, configurable in YAML. This package does **not** publish TF. Timestamps come from the ROS 2 host reception clock because the MCU does not provide hardware timestamps.

## Error codes

No dedicated public error codes. The node returns a nonzero process exit status for serial initialization failures and reports diagnostic events through ROS 2 logs.

## Features

- Decodes 24-byte `7B ... XOR 7D` status frames, tolerating optional 8-byte `7C ... XOR 7F` auto-charging telemetry interleaved after them.
- Converts raw MPU6050 acceleration and angular velocity counts to SI units. Default sensitivities correspond to ±2g / ±250°/s; **verify these against the actual firmware register configuration**.
- Integrates MCU-reported kinematic velocity to estimate planar odometry. This is dead reckoning rather than fused localization and accumulates drift. Long packet gaps are not integrated across.
- Once a valid `/cmd_vel` has been received, sends 11-byte control frames at 20 Hz. After **2.0 seconds** without an updated command, repeatedly sends zero velocity until a new command is received. Before the first command it does not take over other control interfaces.
- Periodic logs only report actual RX/IMU/ODOM/VOLTAGE/TX frequencies; no per-frame sensor values. Connection errors and watchdog transitions still produce event logs.

## Usage

### Requirements and serial device

Install ROS 2 Jazzy (for example `ros-jazzy-desktop`), `python3-colcon-common-extensions`, and standard ROS 2 message packages. The default Linux device is `/dev/ttyACM0` at 115200 baud, 8N1. If permissions are insufficient, add your login to `dialout` and sign in again instead of running the driver as root.

### Build

```bash
mkdir -p ~/cardemo_ws/src
# Copy the entire package_cardemo_base directory into ~/cardemo_ws/src/
cd ~/cardemo_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select package_cardemo_base
source install/setup.bash
```

### Run

```bash
ros2 launch package_cardemo_base base.launch.py
```

### Check topic rates

```bash
ros2 topic hz /cardemo/imu/mpu6050/data_raw
ros2 topic hz /cardemo/odom/wheel/data_raw
ros2 topic hz /cardemo/voltage
```

For IMU and odometry, `ros2 topic echo` may require `--qos-reliability best_effort` depending on the selected subscriber QoS.

### Send a command

Before any nonzero command, make sure the wheels are lifted or an emergency stop is available, and verify motor direction, speed limits, and the MCU's independent loss-of-command failsafe. This example publishes a zero-velocity command:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}'
```

Edit `config/master_manager.yaml` for runtime options. Key defaults are:

```yaml
cmd_timeout_sec: 2.0  # < 最后速度命令未更新超过 2 秒时持续发送零速度；单位 s
tx_rate_hz: 20  # < 接收首条命令后的串口命令发送频率；单位 Hz
accel_lsb_per_g: 16384.0  # < 加速度计在 ±2g 量程下的计数灵敏度；LSB/g
gyro_lsb_per_dps: 131.0  # < 陀螺仪在 ±250°/s 量程下的计数灵敏度；LSB/(°/s)
```

Default limits (1 m/s linear, 2 rad/s angular) are preliminary safety settings, not confirmed hardware specifications. The command mapping uses only `linear.x/y` and `angular.z`, ignoring other Twist fields. Normal-control mode is `0x00`. The MCU may ignore incoming commands during its startup command-inhibition interval.

## Dependencies

`rclcpp`, `geometry_msgs`, `nav_msgs`, `sensor_msgs`, `std_msgs`, `builtin_interfaces`, `ament_cmake`, `launch_ros`, plus Ubuntu/Linux POSIX serial, poll and eventfd support.
