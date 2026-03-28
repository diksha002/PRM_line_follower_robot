
#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32
import time


class PIDController:
    def __init__(self, Kp=0.005, Ki=0.0001, Kd=0.001):
        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd
        self.integral = 0.0
        self.prev_error = 0.0


    def compute(self, error, dt):
        self.integral += error * dt
        derivative = (error - self.prev_error) / dt if dt > 0 else 0.0
        self.prev_error = error
        return (self.Kp * error) + (self.Ki * self.integral) + (self.Kd * derivative)

    def reset(self):
        self.integral = 0.0
        self.prev_error = 0.0


class LaneFollowerController(Node):
    def __init__(self):
        super().__init__('lane_follower_controller')

        self.pid = PIDController(Kp=0.1, Ki=0.0, Kd=0.0005)
        self.max_linear_speed = 0.35
        self.min_linear_speed = 0.1
        self.straight_threshold = 10.0
        self.prev_time = time.time()
        self.image_width = 320  # adjust if your camera resolution is different

        self.max_angular = 0.05
        self.max_angular_step = 0.05  # max change per callback
        self.prev_angular = 0.0

        self.error_sub = self.create_subscription(
            Float32, '/line_offset', self.error_callback, 10
        )
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.get_logger().info('Lane Follower Controller started!')

    def error_callback(self, msg):
        raw_error = msg.data
        error = -raw_error / self.image_width
        now = time.time()
        dt = now - self.prev_time
        self.prev_time = now

        pid_output = self.pid.compute(error, dt)

        # Clamp max angular velocity
        angular = max(-self.max_angular, min(self.max_angular, pid_output))

        # Ramp: limit how fast angular can change between callbacks
        diff = angular - self.prev_angular
        if abs(diff) > self.max_angular_step:
            angular = self.prev_angular + self.max_angular_step * (1 if diff > 0 else -1)
        self.prev_angular = angular

        twist = Twist()
        angular_ratio = abs(angular) / self.max_angular  # 0.0 to 1.0
        twist.linear.x = self.max_linear_speed - angular_ratio * (self.max_linear_speed - self.min_linear_speed)
        twist.angular.z = angular

        self.cmd_vel_pub.publish(twist)
        self.get_logger().info(f'raw={raw_error:.0f} error={error:.3f}   lin={twist.linear.x:.2f}  ang={angular:.4f}')


def main():
    rclpy.init()
    node = LaneFollowerController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Controller stopped.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
