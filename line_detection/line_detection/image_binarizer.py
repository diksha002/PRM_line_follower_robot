#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image
from cv_bridge import CvBridge

import cv2
import numpy as np


class ImageBinarizer(Node):

    def __init__(self):
        super().__init__('image_binarizer')

        self.bridge = CvBridge()

        # Subscribe to raw camera image
        self.subscription = self.create_subscription(
            Image,
            '/image_raw',
            self.image_callback,
            10
        )

        # Publish contour image
        self.publisher = self.create_publisher(
            Image,
            '/image_contour',
            10
        )

        self.get_logger().info("Image Binarizer Node Started (ROS2 Jazzy)")

    def image_callback(self, msg):

        try:
            # ROS Image → OpenCV
            frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='bgr8'
            )

            # Convert to grayscale
            gray = cv2.cvtColor(
                frame,
                cv2.COLOR_BGR2GRAY
            )

            # Threshold
            _, binary = cv2.threshold(
                gray,
                60,
                255,
                cv2.THRESH_BINARY_INV
            )

            # Find contours
            contours, _ = cv2.findContours(
                binary,
                cv2.RETR_EXTERNAL,
                cv2.CHAIN_APPROX_SIMPLE
            )

            # Create blank image
            contour_image = np.zeros_like(binary)

            if contours:

                largest_contour = max(
                    contours,
                    key=cv2.contourArea
                )

                # Draw only largest contour
                cv2.drawContours(
                    contour_image,
                    [largest_contour],
                    -1,
                    255,
                    2
                )

            # Convert OpenCV → ROS Image
            contour_msg = self.bridge.cv2_to_imgmsg(
                contour_image,
                encoding='mono8'
            )

            # Publish
            self.publisher.publish(contour_msg)

        except Exception as e:
            self.get_logger().error(
                f"Processing error: {str(e)}"
            )


def main(args=None):

    rclpy.init(args=args)

    node = ImageBinarizer()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()
