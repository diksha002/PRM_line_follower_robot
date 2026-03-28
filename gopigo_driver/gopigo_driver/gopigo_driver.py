#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import gopigo3


class GoPiGoDriver(Node):
    def __init__(self):
        super().__init__('gopigo_driver')

        self.GPG = gopigo3.GoPiGo3()
        self.speed_scale = 1.5

        self.subscription = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10
        )
        self.get_logger().info('GoPiGo Driver started!')

    def cmd_vel_callback(self, msg):
        linear = msg.linear.x
        angular = msg.angular.z

        left_power  = int(-(linear - angular) * 100 * self.speed_scale)
        right_power = int(-(linear + angular) * 100 * self.speed_scale)
        left_power  = max(-100, min(100, left_power))
        right_power = max(-100, min(100, right_power))

        self.get_logger().info(f'L={left_power}  R={right_power}')
        self.GPG.set_motor_power(self.GPG.MOTOR_LEFT,  right_power)
        self.GPG.set_motor_power(self.GPG.MOTOR_RIGHT, left_power)

    def stop(self):
        self.GPG.set_motor_power(self.GPG.MOTOR_LEFT,  0)
        self.GPG.set_motor_power(self.GPG.MOTOR_RIGHT, 0)
        self.GPG.reset_all()


def main():
    rclpy.init()
    node = GoPiGoDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.stop()
        node.get_logger().info('Motors stopped. Goodbye!')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
