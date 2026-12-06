#!/usr/bin/env python3
"""Evidence recorder: one sim-time-stamped timeline of everything that matters.

Records, interleaved in arrival order:
  LOG     search_coordinator log lines (from /rosout)
  NAV2    child NavigateToPose goal status changes
  CMD     /cmd_vel (consecutive identical commands collapsed as "x N")
  TAGPOSE /a4/tag_pose publications

Run with use_sim_time so stamps match Gazebo/Nav2. Stops on Ctrl+C / SIGINT.
"""

import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import PoseStamped, Twist
from rcl_interfaces.msg import Log

STATUS = {0: 'UNKNOWN', 1: 'ACCEPTED', 2: 'EXECUTING', 3: 'CANCELING',
          4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}


class Recorder(Node):
    def __init__(self, out):
        super().__init__('a4_timeline_recorder')
        self.out = out
        self.last_cmd = None
        self.cmd_count = 0
        self.goal_status = {}
        rosout_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(Log, '/rosout', self.on_log, rosout_qos)
        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status',
                                 self.on_status, 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 50)
        self.create_subscription(PoseStamped, '/a4/tag_pose', self.on_tag, 10)

    def t(self):
        return self.get_clock().now().nanoseconds / 1e9

    def write(self, kind, text):
        self.flush_cmd()
        self._emit(kind, text)

    def _emit(self, kind, text):
        line = f'[{self.t():9.3f}] {kind:<7} {text}'
        print(line, file=self.out, flush=True)

    def flush_cmd(self):
        if self.last_cmd is not None and self.cmd_count > 1:
            self._emit('CMD', f'   ... previous command repeated x{self.cmd_count}')
        self.cmd_count = 0
        self.last_cmd = None

    def on_log(self, msg):
        if msg.name == 'search_coordinator' or msg.name.startswith('search_coordinator.'):
            self.write('LOG', msg.msg)

    def on_status(self, msg):
        for st in msg.status_list:
            gid = bytes(st.goal_info.goal_id.uuid).hex()[:8]
            if self.goal_status.get(gid) != st.status:
                self.goal_status[gid] = st.status
                self.write('NAV2', f'navigate_to_pose goal {gid}: {STATUS.get(st.status, st.status)}')

    def on_cmd(self, msg):
        key = (round(msg.linear.x, 3), round(msg.angular.z, 3))
        if key == self.last_cmd:
            self.cmd_count += 1
            return
        self.flush_cmd()
        self.last_cmd = key
        self.cmd_count = 1
        label = 'ZERO' if key == (0.0, 0.0) else ''
        self._emit('CMD', f'linear.x={key[0]:+.3f} angular.z={key[1]:+.3f} {label}')

    def on_tag(self, msg):
        p = msg.pose.position
        self.write('TAGPOSE', f'frame={msg.header.frame_id} '
                              f'stamp={msg.header.stamp.sec}.{msg.header.stamp.nanosec:09d} '
                              f'x={p.x:.3f} y={p.y:.3f} z={p.z:.3f}')


def main():
    rclpy.init(args=sys.argv + ['--ros-args', '-p', 'use_sim_time:=true'])
    out = open(sys.argv[1], 'w') if len(sys.argv) > 1 and not sys.argv[1].startswith('-') \
        else sys.stdout
    node = Recorder(out)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    node.flush_cmd()
    out.flush()


if __name__ == '__main__':
    main()
