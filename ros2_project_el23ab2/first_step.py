# Exercise 1 - Display an image of the camera feed to the screen
# + 9.5: Filter out all colours apart from one (GREEN)

import threading
import sys, time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, Vector3
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError
from rclpy.exceptions import ROSInterruptException
import signal


class colourIdentifier(Node):
    def __init__(self):
        super().__init__('cI')

        # 1) Initialise CvBridge
        self.bridge = CvBridge()

        # Sensitivity for hue range (bigger = wider green detection)
        self.sensitivity = 10

        # 2) Subscribe to the camera image topic
        self.subscription = self.create_subscription(
            Image,
            'camera/image_raw',
            self.callback,
            10
        )

        # 3) Create a resizable window for the feed
        cv2.namedWindow('camera_Feed', cv2.WINDOW_NORMAL)
        cv2.resizeWindow('camera_Feed', 320, 240)

    def callback(self, data):
        # Convert the received ROS image into an OpenCV image (BGR format)
        try:
            cv_image = self.bridge.imgmsg_to_cv2(data, "bgr8")
        except CvBridgeError as e:
            self.get_logger().error(f"CvBridgeError: {e}")
            return

        # ---- 9.5: Manipulate the camera feed (HSV + mask) ----

        # Convert BGR -> HSV
        hsv_image = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)

        # Green in OpenCV HSV is around Hue=60 (range 0-180 in OpenCV)
        hsv_green_lower = np.array([60 - self.sensitivity, 100, 100])
        hsv_green_upper = np.array([60 + self.sensitivity, 255, 255])

        # Create binary mask for green pixels
        green_mask = cv2.inRange(hsv_image, hsv_green_lower, hsv_green_upper)

        # Apply mask to original image (keeps only green parts)
        filtered_img = cv2.bitwise_and(cv_image, cv_image, mask=green_mask)

        # Display the filtered image
        cv2.imshow('camera_Feed', filtered_img)
        cv2.waitKey(3)


def main():

    def signal_handler(sig, frame):
        rclpy.shutdown()

    rclpy.init(args=None)
    cI = colourIdentifier()

    signal.signal(signal.SIGINT, signal_handler)

    thread = threading.Thread(target=rclpy.spin, args=(cI,), daemon=True)
    thread.start()

    try:
        while rclpy.ok():
            continue
    except ROSInterruptException:
        pass

    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()