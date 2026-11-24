#!/usr/bin/env python3
"""The monitor of task 3 (given): how good is the pose of slam_toolbox? Compares it and the odometry with the truth.

    ros2 run ohm_icp slam_monitor_node.py      (launch/slam.launch.py starts it)

slam_toolbox publishes the edge map -> <robot>/odom on /tf; its pose of the robot is that edge times the
odometry. A run starts with the first such edge, and starts again when the edge was missing for RESTART s
(slam_toolbox restarted). Truth, odometry and slam_toolbox are compared from the start of the run on
(ohm_icp/evaluate.py), every `period` s one line:

    driven    length of the true path since the start of the run, m
    error     position and heading error of the odometry and of slam_toolbox, now
    map->odom the correction slam_toolbox puts on the odometry, now

When a new map -> odom moves the pose of the robot by more than JUMP m or JUMP_DEG deg at once, one line says
so: slam_toolbox corrected the odometry in one step, e.g. at a loop closure. RViz gets the three paths on
/<robot>/slam_lab/*.
"""
import collections
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.realpath(__file__))))

import rclpy                                                  # noqa: E402
from geometry_msgs.msg import PoseStamped                     # noqa: E402
from nav_msgs.msg import Odometry, Path                       # noqa: E402
from rclpy.executors import ExternalShutdownException         # noqa: E402
from rclpy.node import Node                                   # noqa: E402
from tf2_msgs.msg import TFMessage                            # noqa: E402

from ohm_icp import evaluate                                  # noqa: E402

KEEP = 4000                     # samples of the odometry kept (50 Hz)
RESTART = 3.0                   # s without map -> odom: the next one starts a new run
JUMP, JUMP_DEG = 0.10, 2.0      # a jump of the robot's pose this large is printed


class SlamMonitorNode(Node):

    def __init__(self):
        super().__init__("slam_monitor")
        robot = self.declare_parameter("robot", "muster").value
        self.period = self.declare_parameter("period", 10.0).value
        self.odom_frame = f"{robot}/odom"
        self.odom = collections.deque(maxlen=KEEP)            # (t, x, y, theta)
        self.map_odom, self.map_odom_t = None, None           # the newest map -> odom, and its time
        self.run, self.last_report, self.samples = None, -1e9, 0
        self.paths = {name: collections.deque(maxlen=KEEP) for name in evaluate.Run.NAMES}
        self.create_subscription(PoseStamped, f"/{robot}/truth", self.on_truth, 50)
        self.create_subscription(Odometry, f"/{robot}/odom", self.on_odom, 100)
        self.create_subscription(TFMessage, "/tf", self.on_tf, 100)
        names = {"truth": "truth", "odom": "odom", "icp": "slam"}
        self.pubs = {name: self.create_publisher(Path, f"/{robot}/slam_lab/{names[name]}_path", 1)
                     for name in evaluate.Run.NAMES}
        self.create_timer(0.5, self.draw)
        self.now = 0.0
        self.get_logger().info(f"comparing /{robot}/odom and map -> {self.odom_frame} of slam_toolbox with "
                               f"/{robot}/truth; waiting for slam_toolbox")

    # ------------------------------------------------------------------ inputs

    def on_odom(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        self.odom.append((stamp(msg), msg.pose.pose.position.x, msg.pose.pose.position.y, yaw(q)))

    def on_tf(self, msg: TFMessage) -> None:
        for tf in msg.transforms:
            if tf.header.frame_id != "map" or tf.child_frame_id != self.odom_frame:
                continue
            r = tf.transform.translation
            edge = (r.x, r.y, yaw(tf.transform.rotation))
            if self.map_odom is not None and self.now - self.map_odom_t < RESTART:
                if self.odom:                                  # the robot's pose before and after the new edge
                    before = evaluate.compose(self.map_odom, self.odom[-1][1:])
                    after = evaluate.compose(edge, self.odom[-1][1:])
                    moved, turned = math.dist(before[:2], after[:2]), abs(evaluate.wrap(after[2] - before[2]))
                    if moved > JUMP or math.degrees(turned) > JUMP_DEG:
                        self.get_logger().info(f"t {self.now:6.1f} s | slam_toolbox moved the robot by "
                                               f"{moved:.2f} m {math.degrees(turned):.1f} deg at once")
            elif self.now > 0.0:
                self.new_run()
            self.map_odom, self.map_odom_t = edge, self.now

    def on_truth(self, msg: PoseStamped) -> None:
        t = stamp(msg)
        if t < self.now - 1.0:                                 # the simulator restarted
            self.odom.clear()
            self.map_odom, self.run = None, None
        self.now = t
        if self.map_odom is None or t - self.map_odom_t > RESTART or not self.odom:
            return
        odom = self.odom[-1]
        if abs(odom[0] - t) > 0.1:
            return
        if self.run is None:
            self.new_run()
        truth = (msg.pose.position.x, msg.pose.position.y, yaw(msg.pose.orientation))
        slam = evaluate.compose(self.map_odom, odom[1:])
        self.run.add(t, truth, odom[1:], slam)
        for name, pose in zip(evaluate.Run.NAMES, (truth, odom[1:], slam)):
            self.paths[name].append(self.run.aligned(name, pose))
        if t - self.last_report >= self.period and self.run.start is not None:
            self.last_report = t
            e, d, c = self.run.error, self.run.driven, self.map_odom
            self.get_logger().info(
                f"t {t:6.1f} s | driven {d['truth']:5.1f} m | error: odom {e['odom'][0]:.2f} m "
                f"{math.degrees(e['odom'][1]):4.1f} deg, slam_toolbox {e['icp'][0]:.2f} m "
                f"{math.degrees(e['icp'][1]):4.1f} deg | map -> odom ({c[0]:.2f}, {c[1]:.2f}) m "
                f"{math.degrees(c[2]):.1f} deg")

    def new_run(self) -> None:
        self.run, self.last_report = evaluate.Run(lap=math.inf), self.now
        for queue in self.paths.values():
            queue.clear()
        self.get_logger().info(f"slam_toolbox runs: new run at t = {self.now:.1f} s")

    # ------------------------------------------------------------------ RViz

    def draw(self) -> None:
        for name, pub in self.pubs.items():
            pub.publish(make_path(list(self.paths[name]), self.now))


def stamp(msg) -> float:
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def make_path(poses, now: float) -> Path:
    path = Path()
    path.header.frame_id = "map"
    path.header.stamp.sec, path.header.stamp.nanosec = int(now), int((now % 1.0) * 1e9)
    for x, y, th in poses:
        p = PoseStamped()
        p.header.frame_id = "map"
        p.pose.position.x, p.pose.position.y = x, y
        p.pose.orientation.z, p.pose.orientation.w = math.sin(th / 2), math.cos(th / 2)
        path.poses.append(p)
    return path


def main():
    rclpy.init()
    node = SlamMonitorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:                          # Ctrl-C in the middle of a callback: ROS is already gone
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
