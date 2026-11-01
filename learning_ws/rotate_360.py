#!/usr/bin/env python3
"""麦克纳姆轮底盘：按时间控制原地旋转360度"""

import time
import math
import rclpy
from geometry_msgs.msg import Twist

ANGULAR_SPEED = 0.5   # rad/s
TARGET_ANGLE = 2 * math.pi  # 360度


def main():
    rclpy.init()
    node = rclpy.create_node("rotate_360")
    pub = node.create_publisher(Twist, "/cmd_vel", 10)

    msg = Twist()
    msg.angular.z = ANGULAR_SPEED

    duration = TARGET_ANGLE / abs(ANGULAR_SPEED)

    try:
        deadline = time.monotonic() + 5
        while pub.get_subscription_count() == 0:
            if time.monotonic() > deadline:
                raise RuntimeError("未检测到 /cmd_vel 订阅者")
            time.sleep(0.1)

        print(f"开始旋转，预计 {duration:.2f} 秒")
        start = time.monotonic()

        while time.monotonic() - start < duration:
            pub.publish(msg)
            time.sleep(0.05)

    finally:
        print("停车")
        stop = Twist()
        for _ in range(20):
            pub.publish(stop)
            time.sleep(0.05)

        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
