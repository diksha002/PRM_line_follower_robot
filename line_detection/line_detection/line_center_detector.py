#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image
from std_msgs.msg import Float32
from cv_bridge import CvBridge

import cv2


class LineCenterDetector(Node):

    def __init__(self):
        super().__init__('line_center_detector')

        self.bridge = CvBridge()

        # Subscribe to contour image
        self.subscription = self.create_subscription(
            Image,
            '/image_contour',
            self.image_callback,
            10
        )

        # Publish X difference
        self.offset_publisher = self.create_publisher(
            Float32,
            '/line_offset',
            10
        )

        self.get_logger().info("Line Center Detector Node Started (Offset Mode)")

    def image_callback(self, msg):

        try:
            # ROS → OpenCV
            frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='mono8'
            )

            height, width = frame.shape
 
            # Camera center
            camera_center_x = width // 2

            # Find contours
            contours, _ = cv2.findContours(
                frame,
                cv2.RETR_EXTERNAL,
                cv2.CHAIN_APPROX_SIMPLE
            )

            if contours:

                largest_contour = max(
                    contours,
                    key=cv2.contourArea
                )

                M = cv2.moments(largest_contour)

                if M["m00"] != 0:
 
                    line_center_x = int(
                        M["m10"] / M["m00"]
                    )

                    # Difference in X
                    difference_x = line_center_x - camera_center_x

                    offset_msg = Float32()
                    offset_msg.data = float(difference_x)

                    self.offset_publisher.publish(offset_msg)

                    self.get_logger().info(
                        f"Offset X: {difference_x}"
                    )

            else:
                self.get_logger().warn("No contour detected")

        except Exception as e:
            self.get_logger().error(
                f"Processing error: {str(e)}"
            )


def main(args=None):

    rclpy.init(args=args)

    node = LineCenterDetector()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()
