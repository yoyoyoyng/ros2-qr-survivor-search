#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist, PointStamped
import numpy as np
from sensor_msgs.msg import Image
import cv2
from cv_bridge import CvBridge
from pyzbar.pyzbar import decode
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import Pose, PoseWithCovarianceStamped, PoseStamped


class ImageSubscriber(Node):
    def __init__(self):
        super().__init__('image_subscriber')
        self.lidar_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.lidar_cb,
            qos_profile_sensor_data,
        )
        self.cmd_pub = self.create_publisher(
            Twist,
            '/cmd_vel',
            qos_profile_sensor_data,
        )
        self.bridge = CvBridge()
        self.image_sub = self.create_subscription(
            Image,
            '/oakd/rgb/preview/image_raw',
            self.image_cb,
            qos_profile_sensor_data,
        )
        self.image = []
        self.seen = [False, False, False, False, False]
        # self.seen = [False, True, True, True, False]
        self.action_client = ActionClient(
            self,
            NavigateToPose,
            '/navigate_to_pose',
        )
        self.goal = NavigateToPose.Goal()
        self.pose_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            '/pose',
            self.pose_cb,
            qos_profile_sensor_data,
        )
        self.pose = Pose()
        self.initpose = None
        self.point_pub1 = self.create_publisher(PointStamped, '/qr_point1', 1)
        self.point_pub2 = self.create_publisher(PointStamped, '/qr_point2', 1)
        self.point_pub3 = self.create_publisher(PointStamped, '/qr_point3', 1)
        self.point_pub4 = self.create_publisher(PointStamped, '/qr_point4', 1)

    def pose_cb(self, msg):
        if self.initpose is None:
            self.initpose = msg.pose.pose
        self.pose = msg.pose.pose

    def lidar_cb(self, msg):
        arr = msg.ranges

        if not self.seen[0]:
            if arr[180] < 0.7:
                if arr[0] < arr[360]:
                    cmd_msg = Twist()
                    cmd_msg.linear.x = 0.0
                    cmd_msg.angular.z = 5.0
                    self.cmd_pub.publish(cmd_msg)
                else:
                    cmd_msg = Twist()
                    cmd_msg.linear.x = 0.0
                    cmd_msg.angular.z = -5.0
                    self.cmd_pub.publish(cmd_msg)

            elif arr[290] < 0.3:
                cmd_msg = Twist()
                cmd_msg.linear.x = 0.0
                cmd_msg.angular.z = -1.0
                self.cmd_pub.publish(cmd_msg)
            elif arr[280] < 0.3:
                cmd_msg = Twist()
                cmd_msg.linear.x = 0.0
                cmd_msg.angular.z = -1.0
                self.cmd_pub.publish(cmd_msg)
            elif arr[300] < 0.3:
                cmd_msg = Twist()
                cmd_msg.linear.x = 0.0
                cmd_msg.angular.z = -1.0
                self.cmd_pub.publish(cmd_msg)
            elif arr[110] < 0.3:
                cmd_msg = Twist()
                cmd_msg.linear.x = 0.0
                cmd_msg.angular.z = 1.0
                self.cmd_pub.publish(cmd_msg)
            elif arr[100] < 0.3:
                cmd_msg = Twist()
                cmd_msg.linear.x = 0.0
                cmd_msg.angular.z = 1.0
                self.cmd_pub.publish(cmd_msg)
            elif arr[120] < 0.3:
                cmd_msg = Twist()
                cmd_msg.linear.x = 0.0
                cmd_msg.angular.z = 1.0
                self.cmd_pub.publish(cmd_msg)
            else:
                cmd_msg = Twist()
                cmd_msg.linear.x = 1.0
                cmd_msg.angular.z = 0.0
                self.cmd_pub.publish(cmd_msg)

    def image_cb(self, msg):
        self.image = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        decoded_objects = decode(self.image)

        for obj in decoded_objects:
            number = obj.data.decode()
            try:
                if not self.seen[int(number)]:
                    self.seen[int(number)] = True
                    print(
                        'QR Code Data:',
                        number,
                        self.pose.position.x,
                        self.pose.position.y,
                    )
                    print(self.seen)

                    qr_point = PointStamped()
                    qr_point.header.frame_id = 'map'
                    qr_point.header.stamp = self.get_clock().now().to_msg()
                    qr_point.point.x = self.pose.position.x
                    qr_point.point.y = self.pose.position.y

                    if int(number) == 1:
                        self.point_pub1.publish(qr_point)
                    elif int(number) == 2:
                        self.point_pub2.publish(qr_point)
                    elif int(number) == 3:
                        self.point_pub3.publish(qr_point)
                    elif int(number) == 4:
                        self.point_pub4.publish(qr_point)

                    points = obj.polygon
                    if len(points) > 4:
                        hull = cv2.convexHull(
                            np.array(
                                [point for point in points],
                                dtype=np.float32,
                            )
                        )
                        points = hull
                    num_of_points = len(points)
                    for j in range(num_of_points):
                        cv2.line(
                            self.image,
                            tuple(points[j]),
                            tuple(points[(j + 1) % num_of_points]),
                            (0, 255, 0),
                            2,
                        )
            except Exception:
                print(number, 'is not a survivor')

        if (
            not self.seen[0]
            and self.seen[1]
            and self.seen[2]
            and self.seen[3]
            and self.seen[4]
        ):
            self.seen[0] = True
            goal = PoseStamped()
            goal.header.frame_id = 'map'
            goal.pose = self.initpose
            self.goal.pose = goal
            self.action_client.wait_for_server()
            self.action_client.send_goal_async(self.goal)
            print('finish')

        if not self.seen[0]:
            hsv = cv2.cvtColor(self.image, cv2.COLOR_BGR2HSV)
            lower_black = np.array([5, 50, 50])
            upper_black = np.array([25, 255, 255])
            mask = cv2.inRange(hsv, lower_black, upper_black)
            contours, _ = cv2.findContours(
                mask,
                cv2.RETR_TREE,
                cv2.CHAIN_APPROX_SIMPLE,
            )

            if contours:
                largest_contour = max(contours, key=cv2.contourArea)
                moment = cv2.moments(largest_contour)
                if moment['m00'] > 1000:
                    cx = int(moment['m10'] / moment['m00'])
                    cy = int(moment['m01'] / moment['m00'])
                    cv2.circle(self.image, (cx, cy), 10, (0, 255, 0), -1)
                    height, width = hsv.shape[:2]
                    error = cx - width / 2

                    if error == -1.0:
                        twist = Twist()
                        twist.linear.x = 0.0
                        twist.angular.z = -10.0
                        self.cmd_pub.publish(twist)
                    else:
                        twist = Twist()
                        twist.linear.x = 1.8
                        twist.angular.z = -error / 100
                        self.cmd_pub.publish(twist)

        cv2.imshow('img', self.image)
        cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)

    node = ImageSubscriber()
    s = input('s')
    if s == 's':
        rclpy.spin(node)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
