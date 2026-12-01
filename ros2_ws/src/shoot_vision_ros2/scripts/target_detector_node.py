#!/usr/bin/env python3
"""ArUco and ring-target detector publishing camera-frame target poses."""

from pathlib import Path

import cv2
cv2.setNumThreads(1)
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from visualization_msgs.msg import Marker, MarkerArray


class TargetDetector(Node):
    def __init__(self):
        super().__init__("shoot_target_detector")
        share = Path(get_package_share_directory("shoot_vision_ros2"))
        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/camera_info")
        self.declare_parameter("camera_frame", "camera_optical_frame")
        self.declare_parameter("tag_size", 0.07)
        self.declare_parameter("ring_diameter", 0.45)
        self.declare_parameter("ring_min_score", 0.45)
        self.declare_parameter("ring_max_distance", 2.5)
        self.declare_parameter("processing_rate", 5.0)
        self.bridge = CvBridge()
        self.fx, self.fy, self.cx, self.cy = 671.38664, 668.23485, 332.71825, 274.53603
        self.distortion = np.asarray([-0.496545, 0.234349, -0.012381, -0.004793, 0.0], dtype=np.float64)
        self.camera_matrix = self._make_camera_matrix()
        self.tag_size = float(self.get_parameter("tag_size").value)
        self.ring_diameter = float(self.get_parameter("ring_diameter").value)
        self.ring_min_score = float(self.get_parameter("ring_min_score").value)
        self.ring_max_distance = float(self.get_parameter("ring_max_distance").value)
        self.processing_period_ns = int(
            1_000_000_000 / float(self.get_parameter("processing_rate").value)
        )
        if self.processing_period_ns <= 0:
            raise ValueError("processing_rate must be positive")
        self.last_image_stamp_ns = 0
        self.camera_frame = str(self.get_parameter("camera_frame").value)
        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.detector_parameters = cv2.aruco.DetectorParameters_create()
        self.detector_parameters.adaptiveThreshWinSizeMin = 3
        self.detector_parameters.adaptiveThreshWinSizeMax = 45
        self.detector_parameters.adaptiveThreshWinSizeStep = 4
        self.detector_parameters.minMarkerPerimeterRate = 0.01
        self.detector_parameters.maxErroneousBitsInBorderRate = 0.5
        self.detector_parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.ring_template = cv2.imread(str(share / "templates" / "52.png"), cv2.IMREAD_GRAYSCALE)
        if self.ring_template is None:
            raise FileNotFoundError("Installed grayscale ring target template 52.png is missing")
        texture_path = Path(get_package_share_directory("shoot_bringup")) / "models/shoot_ring_target/materials/textures/ring_target.png"
        simulated = cv2.imread(str(texture_path), cv2.IMREAD_GRAYSCALE)
        if simulated is None:
            raise FileNotFoundError("Simulated ring texture is missing: {}".format(texture_path))
        self.ring_templates = [self.ring_template, simulated]
        self.detections_pub = self.create_publisher(MarkerArray, "/target/detections", 10)
        self.image_pub = self.create_publisher(Image, "/target/detection_image", 10)
        self.create_subscription(CameraInfo, str(self.get_parameter("camera_info_topic").value), self.camera_info, 10)
        self.create_subscription(Image, str(self.get_parameter("image_topic").value), self.image_callback, 10)
        self.get_logger().info("Target detector ready: ArUco 4x4 IDs 1..8 and 52.png ring template")

    def _make_camera_matrix(self):
        return np.asarray([[self.fx, 0.0, self.cx], [0.0, self.fy, self.cy], [0.0, 0.0, 1.0]], dtype=np.float64)

    def camera_info(self, message):
        if len(message.k) == 9 and message.k[0] > 0.0:
            self.fx, self.fy = float(message.k[0]), float(message.k[4])
            self.cx, self.cy = float(message.k[2]), float(message.k[5])
            if len(message.d) >= 4:
                self.distortion = np.asarray(message.d, dtype=np.float64)
            self.camera_matrix = self._make_camera_matrix()

    def _marker(self, marker_id, stamp, x, y, z, size, color):
        marker = Marker()
        marker.header.stamp = stamp
        marker.header.frame_id = self.camera_frame
        marker.ns = "shoot_targets"
        marker.id = int(marker_id)
        marker.type = Marker.CUBE
        marker.action = Marker.ADD
        marker.pose.position.x = float(x)
        marker.pose.position.y = float(y)
        marker.pose.position.z = float(z)
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.012
        marker.scale.y = float(size)
        marker.scale.z = float(size)
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = color[0], color[1], color[2], 0.9
        marker.lifetime.sec = 0
        marker.lifetime.nanosec = 250_000_000
        return marker

    def _ring_detection(self, gray, image):
        match_scale = 0.5
        search_image = cv2.resize(
            gray,
            (max(1, int(gray.shape[1] * match_scale)), max(1, int(gray.shape[0] * match_scale))),
            interpolation=cv2.INTER_AREA,
        )
        best_score = -1.0
        best = None
        for source in self.ring_templates:
            for size in (24, 32, 42, 54, 70, 90, 115, 145, 180, 220, 270, 320):
                width = int(size * match_scale)
                height = max(8, int(width * source.shape[0] / source.shape[1]))
                if width >= search_image.shape[1] or height >= search_image.shape[0]:
                    continue
                template = cv2.resize(source, (width, height), interpolation=cv2.INTER_AREA)
                scores = cv2.matchTemplate(search_image, template, cv2.TM_CCOEFF_NORMED)
                _, score, _, location = cv2.minMaxLoc(scores)
                if score > best_score:
                    best_score = score
                    best = ((location[0] + width / 2.0) / match_scale,
                            (location[1] + height / 2.0) / match_scale,
                            width / match_scale, height / match_scale)
        if (best is None or best_score < self.ring_min_score or
                self.fx * self.ring_diameter / max(best[2], best[3]) > self.ring_max_distance):
            # The outer rim can be cut off by the camera edge.  Require both
            # an actual circular edge and the yellow centre of the scoring face.
            hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
            small = cv2.resize(gray, None, fx=.5, fy=.5, interpolation=cv2.INTER_AREA)
            circles = cv2.HoughCircles(cv2.GaussianBlur(small, (5, 5), .7), cv2.HOUGH_GRADIENT,
                                       1, 10, param1=80, param2=30, minRadius=6, maxRadius=63)
            if circles is None:
                return None
            for px, py, radius in circles[0] * 2:
                x, y, r = int(px), int(py), max(3, int(radius * .35))
                region = hsv[max(0, y-r):y+r+1, max(0, x-r):x+r+1]
                yellow = cv2.inRange(region, (15, 100, 35), (38, 255, 255))
                if cv2.countNonZero(yellow) < 8:
                    continue
                distance = self.fx * .28 / (2 * radius)
                if distance <= self.ring_max_distance:
                    return (px, py, (px-self.cx)*distance/self.fx,
                            (py-self.cy)*distance/self.fy, distance, 0.0)
            return None
        px, py, width, height = best
        diameter_pixels = max(width, height)
        distance = self.fx * self.ring_diameter / diameter_pixels
        if distance > self.ring_max_distance:
            return None
        lateral = (px - self.cx) * distance / self.fx
        vertical = (py - self.cy) * distance / self.fy
        return (px, py, lateral, vertical, distance, best_score)

    def image_callback(self, message):
        stamp_ns = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        if stamp_ns and self.last_image_stamp_ns:
            if stamp_ns - self.last_image_stamp_ns < self.processing_period_ns:
                return
        if stamp_ns:
            self.last_image_stamp_ns = stamp_ns
        try:
            image = self.bridge.imgmsg_to_cv2(message, desired_encoding="bgr8")
        except Exception as error:
            self.get_logger().error("cv_bridge image conversion failed: {}".format(error))
            return
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        annotated = image.copy()
        output = MarkerArray()
        corners, ids, _rejected = cv2.aruco.detectMarkers(gray, self.dictionary, parameters=self.detector_parameters)
        if ids is not None and len(ids):
            rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(
                corners, self.tag_size, self.camera_matrix, self.distortion
            )
            for index, raw_id in enumerate(ids.flatten()):
                target_id = int(raw_id)
                if target_id not in range(1, 9):
                    continue
                tx, ty, tz = tvecs[index][0]
                output.markers.append(self._marker(target_id, message.header.stamp, tx, ty, tz, self.tag_size, (0.15, 0.85, 0.25)))
                cv2.aruco.drawDetectedMarkers(annotated, [corners[index]], np.asarray([[target_id]], dtype=np.int32))
                cv2.drawFrameAxes(annotated, self.camera_matrix, self.distortion, rvecs[index], tvecs[index], self.tag_size * 0.45)

        ring = self._ring_detection(gray, image)
        if ring is not None:
            px, py, lateral, vertical, distance, score = ring
            output.markers.append(self._marker(0, message.header.stamp, lateral, vertical, distance, 0.45, (0.95, 0.35, 0.15)))
            cv2.circle(annotated, (int(px), int(py)), 8, (0, 80, 255), 2)
            cv2.putText(annotated, "RING {:.2f}".format(score), (int(px) + 8, int(py)), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 80, 255), 2)
        self.detections_pub.publish(output)
        try:
            annotated_msg = self.bridge.cv2_to_imgmsg(annotated, encoding="bgr8")
            annotated_msg.header = message.header
            self.image_pub.publish(annotated_msg)
        except Exception as error:
            self.get_logger().warning("Could not publish detection preview: {}".format(error))


def main(args=None):
    rclpy.init(args=args)
    node = TargetDetector()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
