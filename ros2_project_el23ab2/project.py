import threading
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import Twist, PoseStamped
from sensor_msgs.msg import Image
from nav2_msgs.action import NavigateToPose
from cv_bridge import CvBridgeError, CvBridge
from rclpy.exceptions import ROSInterruptException
from math import sin, cos
import signal


class Project(Node):
    def __init__(self):
        super().__init__('project')

        self.bridge = CvBridge()

        self.subscription = self.create_subscription(Image, '/camera/image_raw', self.callback, 10)
        self.subscription

        self.sensitivity = 10

        self.red_found = False
        self.green_found = False
        self.blue_found = False

        self.red_seen_once = False
        self.green_seen_once = False

        self.blue_area = 0

        self.action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.waypoints = [
            [-7.97, -1.98],
            [6.73, -10.8],
            [-6.1, -10.4],
        ]

        self.current_waypoint = 0
        self.navigating = False
        self.task_complete = False
        self.goal_handle = None

    def send_goal(self, x, y):
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.pose.position.x = x
        goal_msg.pose.pose.position.y = y
        goal_msg.pose.pose.orientation.z = sin(0.0 / 2)
        goal_msg.pose.pose.orientation.w = cos(0.0 / 2)
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()

        self.action_client.wait_for_server()
        self.navigating = True
        send_goal_future = self.action_client.send_goal_async(goal_msg, feedback_callback=self.feedback_callback)
        send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Goal rejected')
            self.navigating = False
            return
        self.get_logger().info('Goal accepted')
        self.goal_handle = goal_handle
        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        self.get_logger().info('Waypoint reached')
        self.navigating = False

    def feedback_callback(self, feedback_msg):
        pass

    def callback(self, data):
        image = self.bridge.imgmsg_to_cv2(data, 'bgr8')

        hsv_image = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

        hsv_red_lower1 = np.array([0, 100, 100])
        hsv_red_upper1 = np.array([0 + self.sensitivity, 255, 255])
        hsv_red_lower2 = np.array([180 - self.sensitivity, 100, 100])
        hsv_red_upper2 = np.array([180, 255, 255])

        hsv_green_lower = np.array([60 - self.sensitivity, 100, 100])
        hsv_green_upper = np.array([60 + self.sensitivity, 255, 255])

        hsv_blue_lower = np.array([120 - self.sensitivity, 100, 100])
        hsv_blue_upper = np.array([120 + self.sensitivity, 255, 255])

        red_mask1 = cv2.inRange(hsv_image, hsv_red_lower1, hsv_red_upper1)
        red_mask2 = cv2.inRange(hsv_image, hsv_red_lower2, hsv_red_upper2)
        red_mask = cv2.bitwise_or(red_mask1, red_mask2)
        green_mask = cv2.inRange(hsv_image, hsv_green_lower, hsv_green_upper)
        blue_mask = cv2.inRange(hsv_image, hsv_blue_lower, hsv_blue_upper)

        red_contours, _ = cv2.findContours(red_mask, mode=cv2.RETR_TREE, method=cv2.CHAIN_APPROX_SIMPLE)
        self.red_found = False
        if len(red_contours) > 0:
            c = max(red_contours, key=cv2.contourArea)
            if cv2.contourArea(c) > 100:
                (x, y), radius = cv2.minEnclosingCircle(c)
                cv2.circle(image, (int(x), int(y)), int(radius), (0, 0, 255), 2)
                self.red_found = True
                self.red_seen_once = True

        green_contours, _ = cv2.findContours(green_mask, mode=cv2.RETR_TREE, method=cv2.CHAIN_APPROX_SIMPLE)
        self.green_found = False
        if len(green_contours) > 0:
            c = max(green_contours, key=cv2.contourArea)
            if cv2.contourArea(c) > 100:
                (x, y), radius = cv2.minEnclosingCircle(c)
                cv2.circle(image, (int(x), int(y)), int(radius), (0, 255, 0), 2)
                self.green_found = True
                self.green_seen_once = True

        blue_contours, _ = cv2.findContours(blue_mask, mode=cv2.RETR_TREE, method=cv2.CHAIN_APPROX_SIMPLE)
        self.blue_found = False
        if len(blue_contours) > 0:
            c = max(blue_contours, key=cv2.contourArea)
            if cv2.contourArea(c) > 100:
                (x, y), radius = cv2.minEnclosingCircle(c)
                cv2.circle(image, (int(x), int(y)), int(radius), (255, 0, 0), 2)
                self.blue_area = cv2.contourArea(c)
                self.blue_found = True

        cv2.namedWindow('camera_Feed', cv2.WINDOW_NORMAL)
        cv2.imshow('camera_Feed', image)
        cv2.resizeWindow('camera_Feed', 320, 240)
        cv2.waitKey(3)


def main():
    def signal_handler(sig, frame):
        rclpy.shutdown()

    rclpy.init(args=None)
    robot = Project()

    signal.signal(signal.SIGINT, signal_handler)
    thread = threading.Thread(target=rclpy.spin, args=(robot,), daemon=True)
    thread.start()

    try:
        while rclpy.ok():
            if robot.task_complete:
                pass

            elif robot.blue_found and robot.blue_area > 130000 and robot.red_seen_once and robot.green_seen_once:
                robot.get_logger().info('All colours seen. Blue box reached, stopping.')
                robot.task_complete = True
                if robot.goal_handle is not None:
                    robot.goal_handle.cancel_goal_async()

            elif not robot.navigating:
                x, y = robot.waypoints[robot.current_waypoint]
                robot.get_logger().info(f'Sending goal: waypoint {robot.current_waypoint} -> ({x}, {y})')
                robot.send_goal(x, y)
                robot.current_waypoint = (robot.current_waypoint + 1) % len(robot.waypoints)

    except ROSInterruptException:
        pass

    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()