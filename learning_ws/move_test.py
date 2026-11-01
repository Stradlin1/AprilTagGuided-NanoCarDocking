#!/usr/bin/env python3
"""麦克纳姆轮底盘运动测试：前进、横移、自转"""

import time
import rclpy
from geometry_msgs.msg import Twist

LINEAR_SPEED = 0.5     # m/s
ANGULAR_SPEED = 0.5    # rad/s
DURATION = 1.0         # 每个动作持续1秒


def move(pub, vx, vy, wz, duration):
    msg = Twist()
    msg.linear.x = float(vx)
    msg.linear.y = float(vy)
    msg.angular.z = float(wz)

    end = time.monotonic() + duration
    while time.monotonic() < end:
        pub.publish(msg)
        time.sleep(0.05)


def main():
    rclpy.init()
    node = rclpy.create_node("move_test")
    pub = node.create_publisher(Twist, "/cmd_vel", 10)

    try:
        deadline = time.monotonic() + 5
        while pub.get_subscription_count() == 0:
            if time.monotonic() > deadline:
                raise RuntimeError("未检测到 /cmd_vel 订阅者")
            time.sleep(0.1)

        print("1. 前进")
        move(pub, LINEAR_SPEED, 0, 0, DURATION)
        move(pub, 0, 0, 0, 0.5)

        print("2. 左横移")
        move(pub, 0, LINEAR_SPEED, 0, DURATION)
        move(pub, 0, 0, 0, 0.5)

        print("3. 原地逆时针旋转")
        move(pub, 0, 0, ANGULAR_SPEED, DURATION)

    finally:
        print("停车")
        move(pub, 0, 0, 0, 1.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
