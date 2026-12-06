#!/usr/bin/env python3
"""A4 SearchForTag coordinator.

Owns an ordered route of observation waypoints.
Uses Nav2 to reach each waypoint, then turns slowly in place.
A valid AprilTag observation ends the search (found=true) whether
the robot is driving or scanning.
"""

from enum import Enum, auto
from typing import Optional, List
import time

import rclpy
from rclpy.action import ActionServer, ActionClient, CancelResponse, GoalResponse
from rclpy.action.server import ServerGoalHandle
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time

from geometry_msgs.msg import PoseStamped, PointStamped, Twist
from nav2_msgs.action import NavigateToPose
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA
import tf2_geometry_msgs  # noqa: F401  registers types with TF2
from tf2_ros import Buffer, TransformListener, TransformException

from a4_interfaces.action import SearchForTag


class Phase(Enum):
    IDLE = "idle"
    NAVIGATING = "navigating"
    SCANNING = "scanning"
    STOPPING = "stopping"
    COMPLETE = "complete"
    FAILED = "failed"
    CANCELED = "canceled"


class SearchCoordinator(Node):
    def __init__(self):
        super().__init__('search_coordinator')

        # --- Parameters ---
        self.declare_parameter('dwell_duration', 4.0)          # seconds of turn
        self.declare_parameter('scan_angular_z', 0.35)         # rad/s
        self.declare_parameter('cmd_vel_rate', 10.0)           # Hz while scanning
        self.declare_parameter('detection_topic', '/fiducial_pose/camera')
        self.declare_parameter('tag_frame_prefix', 'tag_')     # or 'tag36h11:'
        self.declare_parameter('max_detection_age', 0.8)       # seconds
        self.declare_parameter('nav_timeout', 120.0)           # seconds per waypoint
        self.declare_parameter('cancel_timeout', 8.0)          # wait for Nav2 cancel
        self.declare_parameter('marker_size', 0.20)

        self.dwell_duration = self.get_parameter('dwell_duration').value
        self.scan_angular_z = self.get_parameter('scan_angular_z').value
        self.cmd_vel_rate = self.get_parameter('cmd_vel_rate').value
        self.detection_topic = self.get_parameter('detection_topic').value
        self.max_detection_age = self.get_parameter('max_detection_age').value
        self.nav_timeout = self.get_parameter('nav_timeout').value
        self.cancel_timeout = self.get_parameter('cancel_timeout').value
        self.marker_size = self.get_parameter('marker_size').value

        # --- State ---
        self._cb_group = ReentrantCallbackGroup()
        self.phase = Phase.IDLE
        self.waypoints: List[PoseStamped] = []
        self.index = 0
        self.search_id = 0                    # increments every new goal; guards late callbacks
        self.active_goal_handle: Optional[ServerGoalHandle] = None
        self.nav_goal_handle = None
        self.dwell_deadline: Optional[Time] = None
        self.found_tag_id: Optional[int] = None
        self.found_location: Optional[PointStamped] = None
        self._pending_result = None           # set when we decide the outcome

        # --- TF ---
        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # --- Publishers ---
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.tag_pose_pub = self.create_publisher(PoseStamped, '/a4/tag_pose', 10)
        self.tag_marker_pub = self.create_publisher(Marker, '/a4/tag_marker', 10)
        self.waypoint_markers_pub = self.create_publisher(
            MarkerArray, '/a4/waypoint_markers', 10)

        # --- Subscriptions ---
        self.detection_sub = self.create_subscription(
            PoseStamped,
            self.detection_topic,
            self._on_detection,
            qos_profile_sensor_data,
            callback_group=self._cb_group)

        # --- Action client (Nav2) ---
        self.nav_client = ActionClient(
            self, NavigateToPose, 'navigate_to_pose',
            callback_group=self._cb_group)

        # --- Action server (SearchForTag) ---
        self._action_server = ActionServer(
            self,
            SearchForTag,
            'search_for_tag',
            execute_callback=self._execute_callback,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self._cb_group)

        # Timers
        self._scan_timer = self.create_timer(
            1.0 / self.cmd_vel_rate, self._scan_tick,
            callback_group=self._cb_group)
        self._scan_timer.cancel()          # only runs while SCANNING

        self.get_logger().info('SearchCoordinator ready on /search_for_tag')

    # ------------------------------------------------------------------
    # Goal / Cancel handling
    # ------------------------------------------------------------------
    def _goal_callback(self, goal_request):
        if self.phase not in (Phase.IDLE, Phase.COMPLETE, Phase.FAILED, Phase.CANCELED):
            self.get_logger().warn('Rejecting goal: search already active')
            return GoalResponse.REJECT

        if not goal_request.waypoints:
            self.get_logger().warn('Rejecting goal: empty waypoint list')
            return GoalResponse.REJECT

        for i, wp in enumerate(goal_request.waypoints):
            if wp.header.frame_id != 'map':
                self.get_logger().warn(
                    f'Rejecting goal: waypoint {i} frame_id="{wp.header.frame_id}" (must be map)')
                return GoalResponse.REJECT

        return GoalResponse.ACCEPT

    def _cancel_callback(self, goal_handle):
        self.get_logger().info('Cancel requested by client')
        return CancelResponse.ACCEPT

    async def _execute_callback(self, goal_handle: ServerGoalHandle):
        self.search_id += 1
        my_id = self.search_id
        self.active_goal_handle = goal_handle
        self.waypoints = list(goal_handle.request.waypoints)
        self.index = 0
        self.found_tag_id = None
        self.found_location = None
        self._pending_result = None
        self.phase = Phase.IDLE

        self.get_logger().info(
            f'Search {my_id} started with {len(self.waypoints)} waypoints')
        self._publish_waypoint_markers()

        # Kick off first waypoint
        self._send_next_nav_goal(my_id)

        # Wait until we decide the outcome (or client cancels)
        while rclpy.ok() and self.search_id == my_id:
            if goal_handle.is_cancel_requested:
                await self._cleanup_motion(my_id)
                self.phase = Phase.CANCELED
                goal_handle.canceled()
                result = SearchForTag.Result()
                result.found = False
                result.message = 'Canceled by client'
                self._clear_waypoint_markers()
                return result

            if self._pending_result is not None:
                result = self._pending_result
                self._pending_result = None
                self._clear_waypoint_markers()
                if result.found:
                    goal_handle.succeed()
                else:
                    # exhausted or failed
                    if self.phase == Phase.FAILED:
                        goal_handle.abort()
                    else:
                        goal_handle.succeed()
                return result

            # publish feedback periodically
            fb = SearchForTag.Feedback()
            fb.current_waypoint_index = self.index
            fb.phase = self.phase.value
            goal_handle.publish_feedback(fb)

            await self._sleep(0.2)

        # Should not reach here under normal operation
        result = SearchForTag.Result()
        result.found = False
        result.message = 'Internal error'
        goal_handle.abort()
        return result

    # ------------------------------------------------------------------
    # Navigation
    # ------------------------------------------------------------------
    def _send_next_nav_goal(self, search_id: int):
        if search_id != self.search_id:
            return
        if self.index >= len(self.waypoints):
            # Route exhausted
            self.phase = Phase.COMPLETE
            result = SearchForTag.Result()
            result.found = False
            result.message = 'Route exhausted without finding a tag'
            self._pending_result = result
            return

        if not self.nav_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error('Nav2 action server not available')
            self.phase = Phase.FAILED
            result = SearchForTag.Result()
            result.found = False
            result.message = 'Nav2 action server not available'
            self._pending_result = result
            return

        wp = self.waypoints[self.index]
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = wp

        self.phase = Phase.NAVIGATING
        self._publish_waypoint_markers()
        self.get_logger().info(
            f'Sending Nav2 goal for waypoint {self.index}: '
            f'({wp.pose.position.x:.2f}, {wp.pose.position.y:.2f})')

        send_future = self.nav_client.send_goal_async(
            goal_msg,
            feedback_callback=lambda fb: self._on_nav_feedback(fb, search_id))
        send_future.add_done_callback(
            lambda f: self._on_nav_goal_response(f, search_id))

    def _on_nav_goal_response(self, future, search_id: int):
        if search_id != self.search_id:
            return
        try:
            goal_handle = future.result()
        except Exception as e:
            self.get_logger().error(f'Nav2 send_goal failed: {e}')
            self.phase = Phase.FAILED
            result = SearchForTag.Result()
            result.found = False
            result.message = f'Nav2 send_goal failed: {e}'
            self._pending_result = result
            return

        if not goal_handle.accepted:
            self.get_logger().error(f'Nav2 rejected waypoint {self.index}')
            self.phase = Phase.FAILED
            result = SearchForTag.Result()
            result.found = False
            result.message = f'Nav2 rejected waypoint {self.index}'
            self._pending_result = result
            return

        self.nav_goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda f: self._on_nav_result(f, search_id))

    def _on_nav_feedback(self, feedback_msg, search_id: int):
        # optional: could log distance_remaining
        pass

    def _on_nav_result(self, future, search_id: int):
        if search_id != self.search_id:
            return
        self.nav_goal_handle = None

        # If we already decided the search outcome (tag found / cancel), ignore
        if self._pending_result is not None or self.phase in (
                Phase.COMPLETE, Phase.FAILED, Phase.CANCELED, Phase.STOPPING):
            return

        try:
            wrapped = future.result()
            status = wrapped.status
            # status constants from action_msgs/msg/GoalStatus
            # 4 = SUCCEEDED
            if status != 4:
                self.get_logger().warn(
                    f'Nav2 finished waypoint {self.index} with status {status}')
                self.phase = Phase.FAILED
                result = SearchForTag.Result()
                result.found = False
                result.message = f'Navigation failed at waypoint {self.index} (status={status})'
                self._pending_result = result
                return
        except Exception as e:
            self.get_logger().error(f'Nav2 result error: {e}')
            self.phase = Phase.FAILED
            result = SearchForTag.Result()
            result.found = False
            result.message = f'Nav2 result error: {e}'
            self._pending_result = result
            return

        # Success → start scan
        self.get_logger().info(f'Arrived at waypoint {self.index}, starting scan')
        self.phase = Phase.SCANNING
        self.dwell_deadline = self.get_clock().now() + Duration(seconds=self.dwell_duration)
        self._publish_waypoint_markers()
        self._scan_timer.reset()

    # ------------------------------------------------------------------
    # Scanning (in-place turn)
    # ------------------------------------------------------------------
    def _scan_tick(self):
        if self.phase != Phase.SCANNING:
            self._scan_timer.cancel()
            self._publish_zero_cmd()
            return

        # Still within dwell window?
        if self.get_clock().now() < self.dwell_deadline:
            twist = Twist()
            twist.angular.z = self.scan_angular_z
            self.cmd_vel_pub.publish(twist)
            return

        # Dwell finished
        self._scan_timer.cancel()
        self._publish_zero_cmd()
        self.get_logger().info(f'Scan at waypoint {self.index} finished')
        self.index += 1
        self._send_next_nav_goal(self.search_id)

    def _publish_zero_cmd(self):
        self.cmd_vel_pub.publish(Twist())

    # ------------------------------------------------------------------
    # Detection / AprilTag
    # ------------------------------------------------------------------
    def _on_detection(self, msg: PoseStamped):
        if self.phase not in (Phase.NAVIGATING, Phase.SCANNING):
            return
        if self._pending_result is not None:
            return

        # Freshness check
        now = self.get_clock().now()
        stamp = Time.from_msg(msg.header.stamp)
        age = (now - stamp).nanoseconds / 1e9
        if age < 0.0 or age > self.max_detection_age:
            return
        if not msg.header.frame_id:
            return

        # Transform into map at the observation time
        try:
            map_pose = self.tf_buffer.transform(
                msg, 'map', timeout=Duration(seconds=0.0))
        except TransformException:
            return

        # Extract a tag ID if the frame looks like tag_0 / tag36h11:0 etc.
        tag_id = self._parse_tag_id(msg.header.frame_id)
        if tag_id is None:
            # Still accept any detection; ID 0 is fine if we cannot parse
            tag_id = 0

        self.get_logger().info(
            f'Valid tag observation (id={tag_id}) during {self.phase.value}')

        # Record and stop motion
        self.found_tag_id = tag_id
        pt = PointStamped()
        pt.header = map_pose.header
        pt.point = map_pose.pose.position
        self.found_location = pt

        # Publish required topics
        self.tag_pose_pub.publish(map_pose)
        self._publish_tag_marker(map_pose)

        # Stop whatever is moving, then finish
        self._stop_and_finish_found()

    def _parse_tag_id(self, frame_id: str) -> Optional[int]:
        # Common patterns: "tag_0", "tag36h11:0", "tag36h11_0"
        for sep in (':', '_'):
            if sep in frame_id:
                try:
                    return int(frame_id.split(sep)[-1])
                except ValueError:
                    pass
        return None

    def _stop_and_finish_found(self):
        my_id = self.search_id
        self.phase = Phase.STOPPING
        self._scan_timer.cancel()
        self._publish_zero_cmd()

        # Cancel active Nav2 goal if any
        if self.nav_goal_handle is not None:
            self.get_logger().info('Canceling active Nav2 goal after discovery')
            cancel_future = self.nav_goal_handle.cancel_goal_async()
            # We do not block here; the result callback is guarded by search_id
            # and by _pending_result

        result = SearchForTag.Result()
        result.found = True
        result.tag_id = self.found_tag_id if self.found_tag_id is not None else 0
        if self.found_location is not None:
            result.tag_location = self.found_location
        result.message = f'Found tag {result.tag_id}'
        self._pending_result = result

    async def _cleanup_motion(self, search_id: int):
        self._scan_timer.cancel()
        self._publish_zero_cmd()
        if self.nav_goal_handle is not None and search_id == self.search_id:
            try:
                cancel_future = self.nav_goal_handle.cancel_goal_async()
                await cancel_future
            except Exception as e:
                self.get_logger().warn(f'Nav2 cancel error: {e}')
            self.nav_goal_handle = None
        self.phase = Phase.STOPPING

    # ------------------------------------------------------------------
    # Visualization
    # ------------------------------------------------------------------
    def _publish_waypoint_markers(self):
        ma = MarkerArray()
        now = self.get_clock().now().to_msg()
        for i, wp in enumerate(self.waypoints):
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = now
            m.ns = 'a4_waypoints'
            m.id = i
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose = wp.pose
            m.scale.x = m.scale.y = m.scale.z = 0.25
            if i == self.index and self.phase in (Phase.NAVIGATING, Phase.SCANNING):
                m.color = ColorRGBA(r=1.0, g=0.55, b=0.0, a=1.0)  # orange
            else:
                m.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=0.8)   # white
            m.lifetime = Duration(seconds=0).to_msg()
            ma.markers.append(m)
        self.waypoint_markers_pub.publish(ma)

    def _clear_waypoint_markers(self):
        ma = MarkerArray()
        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'a4_waypoints'
        m.action = Marker.DELETEALL
        ma.markers.append(m)
        self.waypoint_markers_pub.publish(ma)

    def _publish_tag_marker(self, pose: PoseStamped):
        m = Marker()
        m.header = pose.header
        m.ns = 'a4_tag'
        m.id = 0
        m.type = Marker.CUBE
        m.action = Marker.ADD
        m.pose = pose.pose
        m.scale.x = self.marker_size
        m.scale.y = self.marker_size
        m.scale.z = 0.02
        m.color = ColorRGBA(r=0.1, g=0.9, b=0.2, a=1.0)
        m.lifetime = Duration(seconds=0).to_msg()
        self.tag_marker_pub.publish(m)

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------
    async def _sleep(self, seconds: float):
        """Pause this execute callback while other callbacks keep running.

        rclpy's executor drives coroutines itself; there is no asyncio event
        loop, so asyncio.sleep() raises "no running event loop". Blocking is
        fine here: MultiThreadedExecutor + ReentrantCallbackGroup run
        detections, Nav2 results and timers on other threads meanwhile.
        """
        time.sleep(seconds)


def main(args=None):
    rclpy.init(args=args)
    node = SearchCoordinator()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
