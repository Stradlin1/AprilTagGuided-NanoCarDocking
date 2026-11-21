"""Cardemo 全自动任务包。

全部运行在 `CarDemo` 特权容器内：ROS2（底盘 /cmd_vel、IMU、里程计）
与 GPIO/PWM（云台、升降机，经 gimbal_vendor 的 Jetson.GPIO + busybox devmem）
同时可用。
"""

__version__ = "0.1.0"
