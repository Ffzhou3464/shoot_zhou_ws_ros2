#!/usr/bin/env python3
"""ROS 2 competition flow for clue detection and placeholder shooting."""

import math
import shutil
import subprocess
import sys
import time
from pathlib import Path

import cv2
import rclpy
from cv_bridge import CvBridge
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String, UInt8
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import MarkerArray


GOALS = (
    ("clue", -1.03, 1.15, 180.0),
    ("ring", -1.10, 0.50, -90.0),
    ("rotating", 0.0, 0.50, -90.0),
    ("moving", 1.10, 0.50, -90.0),
)
END_GOAL = (1.55, 1.55, -90.0)
CORRIDOR_Y = 1.50


class ShootControlNode(Node):
    def __init__(self):
        super().__init__(
            "shoot_control_ros2",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        self.declare_parameter("auto_start", False)
        self.declare_parameter("mock_clue", True)
        self.declare_parameter("clue_settle", 0.35)
        self.declare_parameter("mp3_dir", "")
        self.declare_parameter("navigation_timeout_sec", 180.0)
        self.declare_parameter("vision_alignment", True)
        self.declare_parameter("vision_timeout_sec", 20.0)
        self.declare_parameter("vision_lateral_tolerance", 0.08)

        self.auto_start = bool(self.get_parameter("auto_start").value)
        self.mock_clue = bool(self.get_parameter("mock_clue").value)
        self.clue_settle = float(self.get_parameter("clue_settle").value)
        self.navigation_timeout_sec = float(
            self.get_parameter("navigation_timeout_sec").value
        )
        self.vision_alignment = bool(self.get_parameter("vision_alignment").value)
        self.vision_timeout_sec = float(self.get_parameter("vision_timeout_sec").value)
        self.vision_lateral_tolerance = float(self.get_parameter("vision_lateral_tolerance").value)
        self.mp3_dir = Path(str(self.get_parameter("mp3_dir").value))

        self.executor = None
        self.current_goal_handle = None
        # Feed direct alignment commands through Nav2's smoother and collision monitor.
        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel_nav", 10)
        self.shoot_pub = self.create_publisher(String, "/shoot", 10)
        # Simulation-only shot metadata; the real /shoot interface stays "fire".
        self.sim_target_pub = self.create_publisher(UInt8, "/shoot_sim/target_id", 10)
        self.sim_complete_pub = self.create_publisher(Bool, "/shoot_sim/mission_complete", 10)
        self.latest_detections = {}
        self.create_subscription(MarkerArray, "/target/detections", self._target_callback, 10)
        self.bridge = CvBridge()
        self.latest_camera = None
        self.create_subscription(Image, "/camera/image_raw", self._camera_callback, qos_profile_sensor_data)
        self.nav_client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.nav_through_client = ActionClient(
            self, NavigateThroughPoses, "/navigate_through_poses"
        )
        self.nav_state_client = self.create_client(GetState, "/bt_navigator/get_state")
        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)
        self.clue_client = self.create_client(Trigger, "/clue_detection")
        self.clue_service = None
        if self.mock_clue:
            self.clue_service = self.create_service(
                Trigger, "/clue_detection", self._mock_clue_callback
            )

        self.get_logger().info(
            "Controller ready: use_sim_time=true, auto_start={}, mock_clue={}".format(
                self.auto_start, self.mock_clue
            )
        )

    def _mock_clue_callback(self, _request, response):
        response.success = True
        response.message = "3,7"
        self.get_logger().info("Mock /clue_detection returned 3,7")
        return response

    def _target_callback(self, message):
        self.latest_detections = {marker.id: marker for marker in message.markers}

    def _camera_callback(self, message):
        self.latest_camera = message

    def _spin_once(self, timeout_sec=0.1):
        self.executor.spin_once(timeout_sec=timeout_sec)

    def _wait_for_sim_time(self, timeout_sec=30.0):
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and time.monotonic() < deadline:
            if self.get_clock().now().nanoseconds > 0:
                return True
            self._spin_once(0.1)
        self.get_logger().error("No advancing /clock received; refusing wall-time run")
        return False

    def _wait_future(self, future, timeout_sec, label):
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and not future.done():
            if time.monotonic() >= deadline:
                self.get_logger().error("Timed out waiting for {}".format(label))
                return None
            self._spin_once(0.1)
        if not rclpy.ok():
            return None
        try:
            return future.result()
        except Exception as exc:
            self.get_logger().error("{} failed: {}".format(label, exc))
            return None

    def _sleep_sim_time(self, seconds, label):
        if seconds <= 0.0:
            return True
        start = self.get_clock().now()
        target_ns = start.nanoseconds + int(seconds * 1_000_000_000)
        wall_deadline = time.monotonic() + max(10.0, seconds * 10.0)
        while rclpy.ok() and self.get_clock().now().nanoseconds < target_ns:
            if time.monotonic() >= wall_deadline:
                self.get_logger().error(
                    "Simulation clock stopped during {}".format(label)
                )
                return False
            self._spin_once(0.1)
        return rclpy.ok()

    def _elapsed_sim(self, start):
        return max(0.0, (self.get_clock().now() - start).nanoseconds / 1e9)

    def _publish_stop(self):
        self.cmd_vel_pub.publish(Twist())

    def _align_clue_board(self):
        started = self.get_clock().now()
        deadline = time.monotonic() + self.vision_timeout_sec
        last_stamp = None
        stable = 0
        while rclpy.ok() and time.monotonic() < deadline:
            msg = self.latest_camera
            stamp = None if msg is None else (msg.header.stamp.sec, msg.header.stamp.nanosec)
            if msg is not None and stamp != last_stamp:
                last_stamp = stamp
                frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
                height, width = frame.shape[:2]
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                mask = cv2.morphologyEx(cv2.threshold(gray, 180, 255, cv2.THRESH_BINARY)[1],
                                        cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_RECT, (7, 7)))
                contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                boxes = [cv2.boundingRect(c) for c in contours if cv2.contourArea(c) > 500]
                boxes = [b for b in boxes if b[2] >= 25 and b[3] >= 40 and b[2] < width * .8
                         and b[3] / b[2] > .4]
                command = Twist()
                if boxes:
                    x, y, w, h = max(boxes, key=lambda b: b[2] * b[3])
                    error = (x + w / 2) - width / 2
                    complete = x > 5 and x + w < width - 5 and y > 5 and y + h < height - 5
                    if complete and w >= 80 and h >= 100 and abs(error) < 35:
                        stable += 1
                        if stable >= 2:
                            self._publish_stop()
                            self.get_logger().info("RESULT stage=clue_alignment status=SUCCEEDED sim_sec={:.3f} box={}".format(self._elapsed_sim(started), (x, y, w, h)))
                            return True
                    else:
                        stable = 0
                        command.angular.z = max(-.25, min(.25, -error * .0015))
                        if (y <= 5 or y + h >= height - 5) and abs(error) < width * .25:
                            command.linear.x = -.05
                else:
                    stable = 0
                self.cmd_vel_pub.publish(command)
            self._spin_once(.05)
        self._publish_stop()
        self.get_logger().error("RESULT stage=clue_alignment status=TIMEOUT: complete clue board not visible")
        return False

    def _align_to_target(self, target_id):
        started = self.get_clock().now()
        deadline = time.monotonic() + self.vision_timeout_sec
        stable_frames = 0
        last_stamp_ns = None
        while rclpy.ok() and time.monotonic() < deadline:
            marker = self.latest_detections.get(target_id)
            command = Twist()
            stamp_ns = None if marker is None else (marker.header.stamp.sec * 1_000_000_000 + marker.header.stamp.nanosec)
            lateral = None if marker is None else marker.pose.position.x
            distance = None if marker is None else marker.pose.position.z
            target_ids = range(1, 6) if target_id in range(1, 6) else range(6, 9)
            target_markers = [
                item for marker_id, item in self.latest_detections.items()
                if marker_id in target_ids
            ]
            if marker is None and target_markers:
                lateral = sum(item.pose.position.x for item in target_markers) / len(target_markers)
                distance = sum(item.pose.position.z for item in target_markers) / len(target_markers)
                stamp_ns = max(
                    item.header.stamp.sec * 1_000_000_000 + item.header.stamp.nanosec
                    for item in target_markers
                )
            if stamp_ns is not None and 0 <= self.get_clock().now().nanoseconds - stamp_ns <= 500_000_000:
                if abs(lateral) <= self.vision_lateral_tolerance:
                    if stamp_ns != last_stamp_ns:
                        stable_frames += 1
                        last_stamp_ns = stamp_ns
                    if stable_frames >= 2:
                        self._publish_stop()
                        self.get_logger().info(
                            "RESULT stage=target_alignment target_id={} status=SUCCEEDED "
                            "lateral_m={:.3f} sim_sec={:.3f}".format(
                                target_id, lateral, self._elapsed_sim(started)
                            )
                        )
                        return True
                else:
                    stable_frames = 0
                    command.linear.y = max(-0.55, min(0.55, -3.5 * lateral))
            else:
                stable_frames = 0
                last_stamp_ns = None
            self.cmd_vel_pub.publish(command)
            self._spin_once(0.05)
        self._publish_stop()
        self.get_logger().error(
            "RESULT stage=target_alignment target_id={} status=TIMEOUT sim_sec={:.3f}".format(
                target_id, self._elapsed_sim(started)
            )
        )
        return False

    def _play_mp3(self, path):
        path = Path(path)
        if not path.is_file():
            self.get_logger().warning("Audio file missing; continuing: {}".format(path))
            return False

        player = shutil.which("mplayer")
        if player:
            command = [player, "-nolirc", "-really-quiet", str(path)]
        else:
            player = shutil.which("ffplay")
            if not player:
                self.get_logger().warning(
                    "Neither mplayer nor ffplay is installed; skipping {}".format(path.name)
                )
                return False
            command = [
                player,
                "-hide_banner",
                "-loglevel",
                "error",
                "-nodisp",
                "-autoexit",
                str(path),
            ]

        try:
            result = subprocess.run(
                command,
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.PIPE,
                text=True,
                timeout=8.0,
                check=False,
            )
        except subprocess.TimeoutExpired:
            self.get_logger().warning("Audio playback timed out; continuing: {}".format(path.name))
            return False
        except OSError as exc:
            self.get_logger().warning("Audio playback unavailable; continuing: {}".format(exc))
            return False

        if result.returncode != 0:
            detail = (result.stderr or "").strip().replace("\n", " ")[:200]
            self.get_logger().warning(
                "Audio playback failed for {} (rc={}): {}".format(
                    path.name, result.returncode, detail or "no player details"
                )
            )
            return False
        return True

    def _announce_target(self, kind, target_id):
        self.get_logger().info("Target identified: {} {}".format(kind, target_id))
        candidates = (
            self.mp3_dir / ("spin" if kind == "rotating" else "move") / "{}.mp3".format(target_id),
            self.mp3_dir / "ar{}.mp3".format(target_id),
            self.mp3_dir / "{:02d}.mp3".format(target_id),
        )
        audio = next((candidate for candidate in candidates if candidate.is_file()), None)
        if audio is None:
            self.get_logger().warning("No target audio found for {}".format(target_id))
            return
        self._play_mp3(audio)

    def _wait_for_nav_server(self, timeout_sec=120.0):
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and time.monotonic() < deadline:
            if (
                self.nav_client.wait_for_server(timeout_sec=0.2)
                and self.nav_through_client.wait_for_server(timeout_sec=0.2)
                and self.nav_state_client.service_is_ready()
            ):
                future = self.nav_state_client.call_async(GetState.Request())
                while rclpy.ok() and not future.done() and time.monotonic() < deadline:
                    self._spin_once(0.1)
                if future.done() and future.result() is not None and future.result().current_state.label == "active":
                    return True
            self._spin_once(1.0)
        self.get_logger().error("Nav2 /navigate_to_pose action server is unavailable")
        return False

    @staticmethod
    def _make_pose(x, y, yaw_deg, stamp):
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = stamp
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        half_yaw = math.radians(float(yaw_deg)) * 0.5
        pose.pose.orientation.z = math.sin(half_yaw)
        pose.pose.orientation.w = math.cos(half_yaw)
        return pose

    @staticmethod
    def _make_goal(x, y, yaw_deg, stamp):
        goal = NavigateToPose.Goal()
        goal.pose = ShootControlNode._make_pose(x, y, yaw_deg, stamp)
        return goal

    def _navigate_through_poses(self, name, poses):
        goal = NavigateThroughPoses.Goal()
        stamp = self.get_clock().now().to_msg()
        goal.poses = [
            self._make_pose(x, y, yaw_deg, stamp)
            for x, y, yaw_deg in poses
        ]
        started = self.get_clock().now()
        self.get_logger().info(
            "Navigate through stage={} poses={}".format(name, poses)
        )

        response = self._wait_future(
            self.nav_through_client.send_goal_async(goal),
            15.0,
            "Nav2 through-poses acceptance ({})".format(name),
        )
        if response is None or not response.accepted:
            self._publish_stop()
            self.get_logger().error("Nav2 rejected through-poses stage {}".format(name))
            return False

        self.current_goal_handle = response
        result = self._wait_future(
            response.get_result_async(),
            self.navigation_timeout_sec,
            "Nav2 through-poses result ({})".format(name),
        )
        self.current_goal_handle = None
        self._publish_stop()
        if result is None:
            cancel = response.cancel_goal_async()
            self._wait_future(cancel, 5.0, "cancel Nav2 through-poses ({})".format(name))
            return False

        elapsed = self._elapsed_sim(started)
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().error(
                "RESULT stage={} status={} sim_sec={:.3f}".format(
                    name, result.status, elapsed
                )
            )
            return False
        self.get_logger().info(
            "RESULT stage={} status=SUCCEEDED sim_sec={:.3f} poses={}".format(
                name, elapsed, len(poses)
            )
        )
        return True

    def _navigate(self, name, x, y, yaw_deg):
        self._publish_stop()
        if not self._sleep_sim_time(0.2, "pre-navigation stop"):
            return False
        goal = self._make_goal(x, y, yaw_deg, self.get_clock().now().to_msg())
        started = self.get_clock().now()
        self.get_logger().info(
            "Navigate stage={} goal=({:.3f}, {:.3f}, {:.1f}deg)".format(
                name, x, y, yaw_deg
            )
        )

        response = self._wait_future(
            self.nav_client.send_goal_async(goal),
            15.0,
            "Nav2 goal acceptance ({})".format(name),
        )
        if response is None or not response.accepted:
            self._publish_stop()
            self.get_logger().error("Nav2 rejected stage {}".format(name))
            return False

        self.current_goal_handle = response
        result = self._wait_future(
            response.get_result_async(),
            self.navigation_timeout_sec,
            "Nav2 result ({})".format(name),
        )
        self.current_goal_handle = None
        self._publish_stop()
        if result is None:
            cancel = response.cancel_goal_async()
            self._wait_future(cancel, 5.0, "cancel Nav2 goal ({})".format(name))
            return False

        elapsed = self._elapsed_sim(started)
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().error(
                "RESULT stage={} status={} sim_sec={:.3f}".format(
                    name, result.status, elapsed
                )
            )
            return False
        self.get_logger().info(
            "RESULT stage={} status=SUCCEEDED sim_sec={:.3f}".format(name, elapsed)
        )
        return True

    def _call_clue_service(self):
        deadline = time.monotonic() + 15.0
        while rclpy.ok() and time.monotonic() < deadline:
            if self.clue_client.wait_for_service(timeout_sec=0.2):
                break
            self._spin_once(0.05)
        else:
            self.get_logger().error("/clue_detection service is unavailable")
            return None

        started = self.get_clock().now()
        response = self._wait_future(
            self.clue_client.call_async(Trigger.Request()),
            10.0,
            "/clue_detection response",
        )
        if response is None or not response.success:
            self.get_logger().error("/clue_detection returned failure")
            return None

        try:
            rotating_text, moving_text = response.message.split(",")
            rotating_id = int(rotating_text.strip())
            moving_id = int(moving_text.strip())
        except (ValueError, TypeError):
            self.get_logger().error(
                "Invalid clue response; expected rotating,moving IDs: {!r}".format(
                    response.message
                )
            )
            return None
        if rotating_id not in range(1, 6) or moving_id not in range(6, 9):
            self.get_logger().error("Clue IDs are outside the competition ranges")
            return None
        self.get_logger().info(
            "RESULT stage=clue_detection status=SUCCEEDED sim_sec={:.3f} ids={},{}".format(
                self._elapsed_sim(started), rotating_id, moving_id
            )
        )
        return rotating_id, moving_id

    def _lookup_pose(self, timeout_sec=2.0):
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and time.monotonic() < deadline:
            try:
                transform = self.tf_buffer.lookup_transform(
                    "map", "base_footprint", Time(), timeout=Duration(seconds=0.0)
                )
                t = transform.transform.translation
                q = transform.transform.rotation
                yaw = math.atan2(
                    2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z),
                )
                return t.x, t.y, yaw
            except TransformException:
                self._spin_once(0.1)
        self.get_logger().error("Could not get TF map -> base_footprint")
        return None

    def _wait_for_start(self):
        if self.auto_start:
            self.get_logger().info("auto_start=true; beginning competition")
            return True
        while rclpy.ok():
            try:
                line = input("输入 1 起跑（q 退出）：").strip().lower()
            except EOFError:
                self.get_logger().error("No terminal input available; set auto_start:=true")
                return False
            if line == "1":
                return True
            if line in ("q", "quit", "exit"):
                return False
            self.get_logger().warning("请输入 1 起跑或 q 退出")
        return False

    def run_competition(self):
        if not self._wait_for_sim_time():
            return False
        if not self._wait_for_nav_server():
            return False
        if not self._wait_for_start():
            self.get_logger().warning("Competition not started")
            return False

        total_started = self.get_clock().now()
        self.get_logger().info("RESULT competition status=STARTED")
        self._play_mp3(self.mp3_dir / "start.mp3")

        if not self._navigate_through_poses(
            "start_to_clue",
            [(-1.25, 1.35, -90.0), GOALS[0][1:]],
        ):
            self.get_logger().error("Competition aborted before reaching the clue point")
            return False
        clue_pose = self._lookup_pose()
        if clue_pose is None:
            self.get_logger().error("Competition aborted: map -> base_footprint TF is unavailable")
            return False
        clue_error = math.hypot(GOALS[0][1] - clue_pose[0], GOALS[0][2] - clue_pose[1])
        if clue_error > 0.15:
            self.get_logger().error(
                "Competition aborted: clue pose error {:.3f} m exceeds 0.15 m".format(clue_error)
            )
            return False
        self.get_logger().info(
            "RESULT stage=clue_tf_check status=SUCCEEDED final_error_m={:.3f}".format(
                clue_error
            )
        )

        if not self.mock_clue and not self._align_clue_board():
            return False

        self._publish_stop()
        settle_started = self.get_clock().now()
        if not self._sleep_sim_time(self.clue_settle, "clue_settle"):
            return False
        self.get_logger().info(
            "RESULT stage=clue_settle status=SUCCEEDED sim_sec={:.3f}".format(
                self._elapsed_sim(settle_started)
            )
        )

        target_ids = self._call_clue_service()
        if target_ids is None:
            self._publish_stop()
            return False
        rotating_id, moving_id = target_ids
        self._announce_target("rotating", rotating_id)
        self._announce_target("moving", moving_id)

        routes = (
            ("ring", -1.10, 0.50, -90.0, 0, None),
            ("rotating", 0.0, 0.50, -90.0, rotating_id, -1.10),
            ("moving", 1.10, 0.50, -90.0, moving_id, 0.0),
        )
        for index, (name, x, y, yaw_deg, target_id, entry_x) in enumerate(routes):
            target_meta = UInt8()
            target_meta.data = int(target_id)
            self.sim_target_pub.publish(target_meta)
            if index == 0:
                route_name = "clue_to_ring"
                poses = [(-1.10, 1.35, -90.0), (x, y, yaw_deg)]
            else:
                route_name = "ring_to_rotating" if name == "rotating" else "rotating_to_moving"
                if name == "rotating":
                    poses = [
                        (-0.90, CORRIDOR_Y, -90.0),
                        (0.25, CORRIDOR_Y, -90.0),
                        (x, y, yaw_deg),
                    ]
                else:
                    poses = [
                        (0.15, CORRIDOR_Y, -90.0),
                        (0.90, CORRIDOR_Y, -90.0),
                        (x, y, yaw_deg),
                    ]
            if not self._navigate_through_poses(route_name, poses):
                self.get_logger().error("Competition aborted while navigating {}".format(name))
                return False
            if self.vision_alignment and not self._align_to_target(target_id):
                self.get_logger().error("Competition aborted before aligning target {}".format(target_id))
                return False
            message = String()
            message.data = "fire"
            self.shoot_pub.publish(message)
            self.get_logger().info(
                "SHOT stage={} payload=fire target_ids={},{}".format(
                    name, rotating_id, moving_id
                )
            )

        if not self._navigate("end_translation", *END_GOAL):
            self.get_logger().error("Competition aborted at end translation")
            self._publish_stop()
            return False

        self._play_mp3(self.mp3_dir / "end.mp3")
        complete = Bool()
        complete.data = True
        self.sim_complete_pub.publish(complete)
        self._spin_once(0.2)
        self.get_logger().info(
            "RESULT competition status=SUCCEEDED total_sim_sec={:.3f} shots_sent=3".format(
                self._elapsed_sim(total_started)
            )
        )
        return True


def main(args=None):
    rclpy.init(args=args)
    node = ShootControlNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    node.executor = executor
    success = False
    try:
        success = node.run_competition()
    except KeyboardInterrupt:
        node.get_logger().warning("Competition interrupted")
        if node.current_goal_handle is not None:
            node.current_goal_handle.cancel_goal_async()
    finally:
        if rclpy.ok():
            node._publish_stop()
            executor.spin_once(timeout_sec=0.1)
        executor.remove_node(node)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if success else 1


if __name__ == "__main__":
    sys.exit(main())
