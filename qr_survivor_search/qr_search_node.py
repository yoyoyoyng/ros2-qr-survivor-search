#!/usr/bin/env python3
"""QR survivor-search node.

This module is a post-project refactor of the 2023 competition code. It keeps
its core mission while separating perception from control so that only one
control loop publishes manual velocity commands.
"""

from __future__ import annotations

import copy
import math
from enum import Enum, auto
from typing import Dict, List, Optional, Sequence, Set

import cv2
import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import PointStamped, Pose, PoseStamped, Twist
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from pyzbar.pyzbar import decode
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan


class RunState(Enum):
    """High-level state of the mission."""

    SEARCHING = auto()
    RETURNING = auto()
    DONE = auto()


class QrSurvivorSearchNode(Node):
    """Find numbered QR markers, record detection poses, and return home."""

    def __init__(self) -> None:
        super().__init__("qr_survivor_search")
        self._declare_parameters()
        self._load_parameters()

        self._bridge = CvBridge()
        self._state = RunState.SEARCHING
        self._seen_ids: Set[int] = set()
        self._qr_candidate_counts: Dict[int, int] = {
            qr_id: 0 for qr_id in self._expected_qr_ids
        }

        self._latest_scan: Optional[LaserScan] = None
        self._current_pose: Optional[Pose] = None
        self._initial_pose: Optional[Pose] = None

        self._target_visible = False
        self._target_error_normalized = 0.0
        self._target_area_ratio = 0.0

        self._return_goal_sent = False
        self._return_goal_handle = None
        self._last_server_warning_ns = 0

        self._cmd_pub = self.create_publisher(Twist, self._cmd_vel_topic, 10)
        self._point_publishers: Dict[int, object] = {
            qr_id: self.create_publisher(
                PointStamped,
                f"{self._qr_point_topic_prefix}{qr_id}",
                10,
            )
            for qr_id in sorted(self._expected_qr_ids)
        }
        self._debug_image_pub = None
        if self._publish_debug_image:
            self._debug_image_pub = self.create_publisher(
                Image,
                self._debug_image_topic,
                qos_profile_sensor_data,
            )

        self.create_subscription(
            LaserScan,
            self._scan_topic,
            self._scan_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Image,
            self._image_topic,
            self._image_callback,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            PoseWithCovarianceStamped,
            self._pose_topic,
            self._pose_callback,
            qos_profile_sensor_data,
        )

        self._navigate_client = ActionClient(
            self,
            NavigateToPose,
            self._navigate_action_name,
        )
        self._control_timer = self.create_timer(
            1.0 / self._control_rate_hz,
            self._control_loop,
        )

        self.get_logger().info(
            "QR search node started. Expected QR IDs: "
            f"{sorted(self._expected_qr_ids)}"
        )
        if self._publish_debug_image:
            self.get_logger().info(
                f"Annotated camera image: {self._debug_image_topic}"
            )

    def _declare_parameters(self) -> None:
        # ROS interfaces
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter(
            "image_topic", "/oakd/rgb/preview/image_raw"
        )
        self.declare_parameter("pose_topic", "/pose")
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("navigate_action_name", "/navigate_to_pose")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("qr_point_topic_prefix", "/qr_point")

        # Mission and camera QR confirmation
        self.declare_parameter("expected_qr_ids", [1, 2, 3, 4])
        self.declare_parameter("qr_confirmation_frames", 2)
        self.declare_parameter("return_to_start", True)
        self.declare_parameter("control_rate_hz", 10.0)

        # LiDAR behavior
        self.declare_parameter("front_stop_distance", 0.55)
        self.declare_parameter("side_stop_distance", 0.32)
        self.declare_parameter("front_sector_degrees", 18.0)
        self.declare_parameter("side_sector_min_degrees", 35.0)
        self.declare_parameter("side_sector_max_degrees", 105.0)

        # Velocity controller
        self.declare_parameter("search_linear_speed", 0.12)
        self.declare_parameter("approach_linear_speed", 0.16)
        self.declare_parameter("obstacle_creep_speed", 0.04)
        self.declare_parameter("obstacle_turn_speed", 0.85)
        self.declare_parameter("side_avoid_turn_speed", 0.45)
        self.declare_parameter("target_steering_gain", 0.95)
        self.declare_parameter("target_close_turn_speed", 0.35)
        self.declare_parameter("max_angular_speed", 1.20)

        # Brown-cardboard target detector
        self.declare_parameter("brown_hsv_lower", [5, 50, 50])
        self.declare_parameter("brown_hsv_upper", [25, 255, 255])
        self.declare_parameter("minimum_target_area", 1000.0)
        self.declare_parameter("target_close_area_ratio", 0.16)
        self.declare_parameter("morphology_kernel_size", 5)

        # Camera verification output
        self.declare_parameter("publish_debug_image", True)
        self.declare_parameter(
            "debug_image_topic", "/qr_search/debug_image"
        )
        self.declare_parameter("show_debug_window", False)
        self.declare_parameter("debug_window_name", "qr_survivor_search")

    def _load_parameters(self) -> None:
        self._scan_topic = str(self.get_parameter("scan_topic").value)
        self._image_topic = str(self.get_parameter("image_topic").value)
        self._pose_topic = str(self.get_parameter("pose_topic").value)
        self._cmd_vel_topic = str(self.get_parameter("cmd_vel_topic").value)
        self._navigate_action_name = str(
            self.get_parameter("navigate_action_name").value
        )
        self._map_frame = str(self.get_parameter("map_frame").value)
        self._qr_point_topic_prefix = str(
            self.get_parameter("qr_point_topic_prefix").value
        )

        expected = self.get_parameter("expected_qr_ids").value
        self._expected_qr_ids = {int(value) for value in expected}
        if not self._expected_qr_ids:
            raise ValueError("expected_qr_ids must contain at least one integer")
        self._qr_confirmation_frames = max(
            1,
            int(self.get_parameter("qr_confirmation_frames").value),
        )
        self._return_to_start = bool(
            self.get_parameter("return_to_start").value
        )
        self._control_rate_hz = max(
            1.0,
            float(self.get_parameter("control_rate_hz").value),
        )

        self._front_stop_distance = float(
            self.get_parameter("front_stop_distance").value
        )
        self._side_stop_distance = float(
            self.get_parameter("side_stop_distance").value
        )
        self._front_sector = math.radians(
            float(self.get_parameter("front_sector_degrees").value)
        )
        self._side_sector_min = math.radians(
            float(self.get_parameter("side_sector_min_degrees").value)
        )
        self._side_sector_max = math.radians(
            float(self.get_parameter("side_sector_max_degrees").value)
        )

        self._search_linear_speed = float(
            self.get_parameter("search_linear_speed").value
        )
        self._approach_linear_speed = float(
            self.get_parameter("approach_linear_speed").value
        )
        self._obstacle_creep_speed = float(
            self.get_parameter("obstacle_creep_speed").value
        )
        self._obstacle_turn_speed = float(
            self.get_parameter("obstacle_turn_speed").value
        )
        self._side_avoid_turn_speed = float(
            self.get_parameter("side_avoid_turn_speed").value
        )
        self._target_steering_gain = float(
            self.get_parameter("target_steering_gain").value
        )
        self._target_close_turn_speed = float(
            self.get_parameter("target_close_turn_speed").value
        )
        self._max_angular_speed = abs(
            float(self.get_parameter("max_angular_speed").value)
        )

        self._brown_hsv_lower = self._read_hsv_parameter("brown_hsv_lower")
        self._brown_hsv_upper = self._read_hsv_parameter("brown_hsv_upper")
        self._minimum_target_area = float(
            self.get_parameter("minimum_target_area").value
        )
        self._target_close_area_ratio = float(
            self.get_parameter("target_close_area_ratio").value
        )
        kernel_size = int(self.get_parameter("morphology_kernel_size").value)
        self._morphology_kernel_size = max(1, kernel_size)
        if self._morphology_kernel_size % 2 == 0:
            self._morphology_kernel_size += 1

        self._publish_debug_image = bool(
            self.get_parameter("publish_debug_image").value
        )
        self._debug_image_topic = str(
            self.get_parameter("debug_image_topic").value
        )
        self._show_debug_window = bool(
            self.get_parameter("show_debug_window").value
        )
        self._debug_window_name = str(
            self.get_parameter("debug_window_name").value
        )

    def _read_hsv_parameter(self, name: str) -> np.ndarray:
        values = list(self.get_parameter(name).value)
        if len(values) != 3:
            raise ValueError(f"{name} must contain exactly three values")
        clipped = [max(0, min(255, int(value))) for value in values]
        clipped[0] = min(179, clipped[0])
        return np.array(clipped, dtype=np.uint8)

    def _pose_callback(self, msg: PoseWithCovarianceStamped) -> None:
        pose = copy.deepcopy(msg.pose.pose)
        self._current_pose = pose
        if self._initial_pose is None:
            self._initial_pose = copy.deepcopy(pose)
            self.get_logger().info("Initial pose saved for return navigation.")

    def _scan_callback(self, msg: LaserScan) -> None:
        self._latest_scan = msg

    def _image_callback(self, msg: Image) -> None:
        try:
            image = self._bridge.imgmsg_to_cv2(
                msg,
                desired_encoding="bgr8",
            )
        except CvBridgeError as exc:
            self.get_logger().error(f"Failed to convert camera image: {exc}")
            return

        annotated = image.copy()
        self._detect_qr_codes(image, annotated)
        if self._state is RunState.SEARCHING:
            self._detect_brown_target(image, annotated)
        else:
            self._clear_target()
        self._draw_status_overlay(annotated)
        self._publish_annotated_image(msg, annotated)

        if self._show_debug_window:
            cv2.imshow(self._debug_window_name, annotated)
            cv2.waitKey(1)

    def _detect_qr_codes(
        self,
        image: np.ndarray,
        annotated: np.ndarray,
    ) -> None:
        detections = []
        visible_expected_ids: Set[int] = set()

        for obj in decode(image):
            try:
                payload = obj.data.decode("utf-8").strip()
            except UnicodeDecodeError:
                payload = "<decode-error>"

            qr_id: Optional[int]
            try:
                qr_id = int(payload)
            except ValueError:
                qr_id = None

            points = self._qr_polygon_points(obj.polygon)
            detections.append((qr_id, payload, points))
            if qr_id in self._expected_qr_ids:
                visible_expected_ids.add(qr_id)

        for qr_id in self._expected_qr_ids:
            if qr_id in self._seen_ids:
                continue
            if qr_id in visible_expected_ids:
                self._qr_candidate_counts[qr_id] = min(
                    self._qr_candidate_counts[qr_id] + 1,
                    self._qr_confirmation_frames,
                )
            else:
                self._qr_candidate_counts[qr_id] = 0

        for qr_id in sorted(visible_expected_ids):
            if qr_id in self._seen_ids:
                continue
            if self._qr_candidate_counts[qr_id] >= self._qr_confirmation_frames:
                self._register_qr(qr_id)

        for qr_id, payload, points in detections:
            if qr_id in self._expected_qr_ids:
                if qr_id in self._seen_ids:
                    label = f"QR {qr_id} CONFIRMED"
                    color = (0, 255, 0)
                elif self._current_pose is None:
                    label = f"QR {qr_id} WAITING FOR POSE"
                    color = (0, 220, 255)
                else:
                    count = self._qr_candidate_counts[qr_id]
                    label = (
                        f"QR {qr_id} CAMERA CHECK "
                        f"{count}/{self._qr_confirmation_frames}"
                    )
                    color = (0, 220, 255)
            else:
                short_payload = payload[:24]
                label = f"IGNORED: {short_payload}"
                color = (160, 160, 160)
            self._draw_qr_annotation(annotated, points, label, color)

    @staticmethod
    def _qr_polygon_points(polygon) -> List[tuple[int, int]]:
        points = [(int(point.x), int(point.y)) for point in polygon]
        if len(points) > 4:
            hull = cv2.convexHull(np.asarray(points, dtype=np.int32))
            points = [
                (int(point[0][0]), int(point[0][1])) for point in hull
            ]
        return points

    @staticmethod
    def _draw_qr_annotation(
        image: np.ndarray,
        points: List[tuple[int, int]],
        label: str,
        color: tuple[int, int, int],
    ) -> None:
        if points:
            polygon = np.asarray(points, dtype=np.int32).reshape((-1, 1, 2))
            cv2.polylines(image, [polygon], True, color, 2)
            x = min(point[0] for point in points)
            y = max(24, min(point[1] for point in points) - 8)
        else:
            x, y = 15, 60

        cv2.putText(
            image,
            label,
            (x, y),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.62,
            (0, 0, 0),
            4,
            cv2.LINE_AA,
        )
        cv2.putText(
            image,
            label,
            (x, y),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.62,
            color,
            2,
            cv2.LINE_AA,
        )

    def _register_qr(self, qr_id: int) -> bool:
        if self._current_pose is None:
            self.get_logger().warning(
                f"QR {qr_id} detected before a pose was received; "
                "camera confirmation retained and registration deferred."
            )
            return False

        self._seen_ids.add(qr_id)
        point = PointStamped()
        point.header.frame_id = self._map_frame
        point.header.stamp = self.get_clock().now().to_msg()
        point.point.x = self._current_pose.position.x
        point.point.y = self._current_pose.position.y
        point.point.z = self._current_pose.position.z
        self._point_publishers[qr_id].publish(point)

        self.get_logger().info(
            f"QR {qr_id} confirmed by camera at robot pose "
            f"({point.point.x:.2f}, {point.point.y:.2f}). "
            f"Progress: {len(self._seen_ids)}/{len(self._expected_qr_ids)}"
        )

        if self._seen_ids == self._expected_qr_ids:
            self._begin_return_sequence()
        return True

    def _detect_brown_target(
        self,
        image: np.ndarray,
        annotated: np.ndarray,
    ) -> None:
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self._brown_hsv_lower, self._brown_hsv_upper)

        kernel = np.ones(
            (self._morphology_kernel_size, self._morphology_kernel_size),
            dtype=np.uint8,
        )
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(
            mask,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE,
        )
        if not contours:
            self._clear_target()
            return

        largest = max(contours, key=cv2.contourArea)
        area = float(cv2.contourArea(largest))
        if area < self._minimum_target_area:
            self._clear_target()
            return

        moment = cv2.moments(largest)
        if moment["m00"] <= 0.0:
            self._clear_target()
            return

        height, width = image.shape[:2]
        center_x = int(moment["m10"] / moment["m00"])
        center_y = int(moment["m01"] / moment["m00"])
        half_width = max(width / 2.0, 1.0)

        self._target_visible = True
        self._target_error_normalized = (center_x - half_width) / half_width
        self._target_area_ratio = area / max(float(width * height), 1.0)

        cv2.drawContours(annotated, [largest], -1, (255, 0, 0), 2)
        cv2.circle(annotated, (center_x, center_y), 8, (0, 255, 0), -1)
        self._draw_text_with_outline(
            annotated,
            (
                f"brown target error={self._target_error_normalized:+.2f} "
                f"area={self._target_area_ratio:.2f}"
            ),
            (15, 58),
            0.62,
        )

    def _clear_target(self) -> None:
        self._target_visible = False
        self._target_error_normalized = 0.0
        self._target_area_ratio = 0.0

    def _draw_status_overlay(self, image: np.ndarray) -> None:
        seen = ",".join(str(value) for value in sorted(self._seen_ids)) or "-"
        status = (
            f"QR camera {len(self._seen_ids)}/{len(self._expected_qr_ids)} "
            f"| confirmed: {seen} | state: {self._state.name}"
        )
        self._draw_text_with_outline(image, status, (15, 30), 0.68)

    @staticmethod
    def _draw_text_with_outline(
        image: np.ndarray,
        text: str,
        origin: tuple[int, int],
        scale: float,
    ) -> None:
        cv2.putText(
            image,
            text,
            origin,
            cv2.FONT_HERSHEY_SIMPLEX,
            scale,
            (0, 0, 0),
            4,
            cv2.LINE_AA,
        )
        cv2.putText(
            image,
            text,
            origin,
            cv2.FONT_HERSHEY_SIMPLEX,
            scale,
            (255, 255, 255),
            2,
            cv2.LINE_AA,
        )

    def _publish_annotated_image(
        self,
        source_msg: Image,
        image: np.ndarray,
    ) -> None:
        if self._debug_image_pub is None:
            return
        try:
            annotated = self._bridge.cv2_to_imgmsg(image, encoding="bgr8")
        except CvBridgeError as exc:
            self.get_logger().error(
                f"Failed to publish annotated camera image: {exc}"
            )
            return
        annotated.header = source_msg.header
        self._debug_image_pub.publish(annotated)

    def _control_loop(self) -> None:
        if self._state is RunState.SEARCHING:
            command = self._compute_search_command()
            if command is not None:
                self._cmd_pub.publish(command)
            return

        if self._state is RunState.RETURNING:
            self._try_send_return_goal()

    def _compute_search_command(self) -> Optional[Twist]:
        # Do not drive blindly before the first valid scan arrives.
        if self._latest_scan is None:
            return self._make_twist(0.0, 0.0)

        scan = self._latest_scan
        front = self._sector_minimum(
            scan,
            -self._front_sector,
            self._front_sector,
        )
        left = self._sector_minimum(
            scan,
            self._side_sector_min,
            self._side_sector_max,
        )
        right = self._sector_minimum(
            scan,
            -self._side_sector_max,
            -self._side_sector_min,
        )
        front_left = self._sector_minimum(
            scan,
            self._front_sector,
            self._side_sector_min,
        )
        front_right = self._sector_minimum(
            scan,
            -self._side_sector_min,
            -self._front_sector,
        )

        # Obstacle avoidance has the highest priority.
        if front < self._front_stop_distance:
            turn_direction = 1.0 if left >= right else -1.0
            return self._make_twist(
                0.0,
                turn_direction * self._obstacle_turn_speed,
            )

        if front_left < self._side_stop_distance:
            return self._make_twist(
                self._obstacle_creep_speed,
                -self._side_avoid_turn_speed,
            )

        if front_right < self._side_stop_distance:
            return self._make_twist(
                self._obstacle_creep_speed,
                self._side_avoid_turn_speed,
            )

        # Approach the largest brown cardboard region so its QR label enters
        # the camera's readable range. LiDAR still prevents collision.
        if self._target_visible:
            steering = (
                -self._target_steering_gain
                * self._target_error_normalized
            )
            if self._target_area_ratio >= self._target_close_area_ratio:
                if abs(steering) < 0.08:
                    # The target is close and centered. A slow scan turn helps
                    # reveal a QR face without the impossible pixel test used
                    # in the competition prototype (error == -1.0).
                    steering = self._target_close_turn_speed
                return self._make_twist(0.0, steering)
            return self._make_twist(self._approach_linear_speed, steering)

        return self._make_twist(self._search_linear_speed, 0.0)

    def _sector_minimum(
        self,
        scan: LaserScan,
        start_angle: float,
        end_angle: float,
    ) -> float:
        valid_ranges = []
        for index, distance in enumerate(scan.ranges):
            if not math.isfinite(distance):
                continue
            if distance < scan.range_min or distance > scan.range_max:
                continue
            angle = self._normalize_angle(
                scan.angle_min + index * scan.angle_increment
            )
            if start_angle <= angle <= end_angle:
                valid_ranges.append(float(distance))
        return min(valid_ranges, default=math.inf)

    @staticmethod
    def _normalize_angle(angle: float) -> float:
        return math.atan2(math.sin(angle), math.cos(angle))

    def _make_twist(self, linear_x: float, angular_z: float) -> Twist:
        command = Twist()
        command.linear.x = float(linear_x)
        command.angular.z = float(
            max(
                -self._max_angular_speed,
                min(self._max_angular_speed, angular_z),
            )
        )
        return command

    def _begin_return_sequence(self) -> None:
        self._state = RunState.RETURNING
        self._cmd_pub.publish(self._make_twist(0.0, 0.0))
        self.get_logger().info("All QR markers found. Search control stopped.")

        if not self._return_to_start:
            self._state = RunState.DONE
            self.get_logger().info(
                "return_to_start is disabled; mission complete."
            )

    def _try_send_return_goal(self) -> None:
        if self._return_goal_sent or not self._return_to_start:
            return
        if self._initial_pose is None:
            self.get_logger().error(
                "Cannot return to start because no initial pose was recorded."
            )
            self._state = RunState.DONE
            return

        if not self._navigate_client.server_is_ready():
            now_ns = self.get_clock().now().nanoseconds
            if now_ns - self._last_server_warning_ns > 5_000_000_000:
                self.get_logger().warning(
                    "Waiting for Nav2 action server: "
                    f"{self._navigate_action_name}"
                )
                self._last_server_warning_ns = now_ns
            return

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self._map_frame
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose = copy.deepcopy(self._initial_pose)

        self._return_goal_sent = True
        future = self._navigate_client.send_goal_async(goal)
        future.add_done_callback(self._return_goal_response_callback)
        self.get_logger().info("Return-to-start goal sent to Nav2.")

    def _return_goal_response_callback(self, future) -> None:
        try:
            goal_handle = future.result()
        except Exception as exc:  # ROS future exceptions are transport-level.
            self.get_logger().error(f"Failed to send return goal: {exc}")
            self._return_goal_sent = False
            return

        if not goal_handle.accepted:
            self.get_logger().error("Nav2 rejected the return-to-start goal.")
            self._return_goal_sent = False
            return

        self._return_goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._return_result_callback)

    def _return_result_callback(self, future) -> None:
        try:
            wrapped_result = future.result()
            status = wrapped_result.status
        except Exception as exc:
            self.get_logger().error(f"Return navigation failed: {exc}")
            self._state = RunState.DONE
            return

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info("Returned to the saved initial pose.")
        else:
            self.get_logger().warning(
                f"Return navigation ended with action status {status}."
            )
        self._state = RunState.DONE

    def destroy_node(self) -> bool:
        # A final stop is useful when the process is terminated during search.
        try:
            if self._state is RunState.SEARCHING:
                self._cmd_pub.publish(self._make_twist(0.0, 0.0))
            if self._show_debug_window:
                cv2.destroyAllWindows()
        finally:
            return super().destroy_node()


def main(args: Optional[Sequence[str]] = None) -> None:
    rclpy.init(args=args)
    node = QrSurvivorSearchNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
