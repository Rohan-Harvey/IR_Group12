#!/usr/bin/env python3
import csv
import json
import math
import signal
from pathlib import Path
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT))
from parking_system import bays as baylib
from parking_system.control import AisleFollower, PathTracker, path_blocked
from parking_system.geometry import Vehicle, compose, inverse, to_local, to_world, wrap
from parking_system.grid import LogOddsGrid, ObstacleMap
from parking_system.ros_io import pose_tuple, scan_points, stamp_seconds, transform_pose

SCANS = ("/scan", "/scan_low_front", "/scan_low_rear")


class ParkingMission(Node):
    def __init__(self):
        super().__init__("parking_mission", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.declare_parameter("log_dir", "")
        self.cfg = json.loads((PROJECT/"config/parking.json").read_text())
        self.vehicle = Vehicle(**self.cfg["vehicle"])
        self.follower = AisleFollower(self.vehicle, self.cfg["explore"])
        self.log_dir = Path(self.get_parameter("log_dir").value)
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.run_file = open(self.log_dir/"run.csv", "w", newline="")
        self.run_log = csv.writer(self.run_file)
        self.run_log.writerow(("sim_s", "state", "slam_x", "slam_y", "slam_yaw", "pf_x", "pf_y", "pf_yaw",
                               "odom_x", "odom_y", "odom_yaw"))
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.state_pub = self.create_publisher(String, "/parking/state", latched)
        self.preview_pub = self.create_publisher(point_cloud2.PointCloud2, "/map_preview", latched)
        for topic in SCANS:
            self.create_subscription(LaserScan, topic, lambda m, t=topic: self.on_scan(t, m),
                                     qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", self.on_odom, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, latched)
        self.create_subscription(PoseWithCovarianceStamped, "/parking/pf_pose", self.on_pf, 10)
        self.scans, self.sensor_pose, self.low_stamp = {}, {}, {}
        self.odom = self.map_msg = self.grid = self.low = None
        self.pf_correction = self.pf_cov = None
        self.pf_stamp = -math.inf
        self.bays, self.target, self.tracker = [], None, None
        self.state, self.state_since, self.started = None, 0.0, None
        self.last_bay_check = self.last_log = -math.inf
        self.set_state("waiting")
        self.create_timer(0.1, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds*1e-9

    def on_scan(self, topic, msg):
        frame = msg.header.frame_id
        if frame not in self.sensor_pose:
            try:
                self.sensor_pose[frame] = transform_pose(self.buffer, "rear_axle", frame, Time())
            except TransformException:
                return
        self.scans[topic] = msg
        stamp = stamp_seconds(msg.header.stamp)
        if topic != "/scan" and self.low is not None and stamp - self.low_stamp.get(topic, 0) > 0.15:
            try:
                pose = compose(self.slam_pose(), self.sensor_pose[frame])
            except TransformException:
                return
            angles = msg.angle_min + np.arange(len(msg.ranges))*msg.angle_increment
            self.low.update(pose, angles, msg.ranges, min(msg.range_max, 6.0))
            self.low_stamp[topic] = stamp

    def on_odom(self, msg):
        self.odom = msg

    def on_map(self, msg):
        self.map_msg, self.grid = msg, None
        info = msg.info
        j, i = np.nonzero(np.asarray(msg.data).reshape(info.height, info.width) >= 65)
        points = np.column_stack(((i + 0.5)*info.resolution + info.origin.position.x,
                                  (j + 0.5)*info.resolution + info.origin.position.y, np.zeros(len(i))))
        self.preview_pub.publish(point_cloud2.create_cloud_xyz32(msg.header, points.astype(np.float32)))

    def on_pf(self, msg):
        try:
            odom_then = transform_pose(self.buffer, "odom", "rear_axle", Time.from_msg(msg.header.stamp))
        except TransformException:
            return
        new = compose(pose_tuple(msg.pose.pose), inverse(odom_then))
        if self.pf_correction is not None:
            a, old = self.cfg["localisation"]["correction_smoothing"], self.pf_correction
            new = (old[0] + a*(new[0] - old[0]), old[1] + a*(new[1] - old[1]),
                   wrap(old[2] + a*wrap(new[2] - old[2])))
        self.pf_correction = new
        self.pf_cov = np.asarray(msg.pose.covariance).reshape(6, 6)[np.ix_([0, 1, 5], [0, 1, 5])]
        self.pf_stamp = stamp_seconds(msg.header.stamp)

    def odom_pose(self):
        return pose_tuple(self.odom.pose.pose)

    def slam_pose(self):
        return compose(transform_pose(self.buffer, "map", "odom", Time()), self.odom_pose())

    def pf_pose(self):
        return None if self.pf_correction is None else compose(self.pf_correction, self.odom_pose())

    def pf_healthy(self):
        c, pf = self.cfg["localisation"], self.pf_pose()
        if pf is None or self.now() - self.pf_stamp > c["max_pose_age_s"]:
            return False
        std = np.sqrt(np.maximum(np.diag(self.pf_cov), 0))
        slam = self.slam_pose()
        return (max(std[:2]) <= c["max_position_std_m"] and math.degrees(std[2]) <= c["max_heading_std_deg"]
                and math.hypot(pf[0] - slam[0], pf[1] - slam[1]) <= c["max_slam_disagreement_m"]
                and math.degrees(abs(wrap(pf[2] - slam[2]))) <= c["max_slam_disagreement_deg"])

    def local_points(self, topics=SCANS, max_age=0.5):
        out = [scan_points(m, self.sensor_pose[m.header.frame_id]) for t in topics
               if (m := self.scans.get(t)) is not None and self.now() - stamp_seconds(m.header.stamp) < max_age]
        return np.vstack(out) if out else np.empty((0, 2))

    def obstacle_map(self):
        if self.grid is None:
            info = self.map_msg.info
            q = info.origin.orientation
            self.grid = ObstacleMap(self.map_msg.data, info.width, info.height, info.resolution,
                                    (info.origin.position.x, info.origin.position.y,
                                     math.atan2(2*q.w*q.z, 1 - 2*q.z*q.z)), self.low)
        return self.grid

    def set_state(self, state, **detail):
        self.state, self.state_since = state, self.now()
        self.state_pub.publish(String(data=state))
        self.get_logger().info(f"{state} {detail if detail else ''}")

    def drive(self, v, curvature, parking=False):
        if path_blocked(self.local_points(), v, curvature, self.vehicle, self.cfg["guard"], parking) < math.inf:
            v = 0.0
        msg = Twist()
        msg.linear.x, msg.angular.z = float(v), float(v*curvature)
        self.cmd_pub.publish(msg)

    def stop(self):
        self.cmd_pub.publish(Twist())

    def tick(self):
        now = self.now()
        if self.state in ("parked", "failed"):
            return self.stop()
        if self.state == "waiting":
            self.stop()
            if self.odom is None or self.map_msg is None or "/scan" not in self.scans:
                return
            try:
                self.low = LogOddsGrid(self.slam_pose())
            except TransformException:
                return
            self.started = now
            return self.set_state("exploring")
        if now - self.last_log >= 0.2:
            self.last_log = now
            row = (round(now, 2), self.state, *self.slam_pose(), *(self.pf_pose() or (math.nan,)*3),
                   *self.odom_pose())
            self.run_log.writerow([round(v, 4) if isinstance(v, float) else v for v in row])
            self.run_file.flush()
        if now - self.started > self.cfg["mission"]["timeout_s"]:
            return self.finish("failed", reason="timeout")
        getattr(self, "do_" + self.state)(now)

    def do_exploring(self, now):
        pose = self.slam_pose()
        v, curvature = self.follower.update(self.local_points(("/scan",)), pose[2])
        if self.follower.mode == "follow" and now - self.last_bay_check >= self.cfg["mission"]["bay_check_interval_s"]:
            self.last_bay_check = now
            self.target = self.update_bays(pose)
            if self.target is not None:
                self.set_state("stopping", bay=self.target.id)
                return self.stop()
        self.drive(v, curvature)

    def update_bays(self, pose):
        grid, cfg = self.obstacle_map(), self.cfg["bay"]
        for found in baylib.detect(grid, pose, self.follower.aisle_heading(pose[2]), self.vehicle, cfg):
            bay = next((b for b in self.bays if b.side == found.side and
                        math.dist(b.mouth[:2], found.mouth[:2]) < 1.2), None)
            if bay is None:
                bay, found.id = found, len(self.bays) + 1
                self.bays.append(bay)
                previous = None
            else:
                previous = bay.decision
                bay.mouth, bay.goal = found.mouth, found.goal
                bay.decision, bay.detail = found.decision, found.detail
            if bay.goal is not None and self.now() >= bay.blocked_until:
                baylib.assess(grid, bay, pose, self.vehicle, cfg)
                if bay.decision == "accept" and self.occupied_now(bay):
                    bay.decision = "reject_live_obstacle"
            bay.clear_count = bay.clear_count + 1 if bay.decision == "accept" else 0
            if bay.decision != previous:
                self.get_logger().info(f"bay {bay.id}: {bay.decision} {bay.detail}")
            if bay.clear_count >= 3 and self.pf_healthy():
                return bay
        return None

    def occupied_now(self, bay):
        world = to_world(self.slam_pose(), self.local_points())
        return bool(self.vehicle.contains(bay.goal, world, 0.1).any())

    def abandon(self, reason):
        self.target.decision, self.target.blocked_until = "reject_" + reason, self.now() + 60.0
        self.tracker = None
        self.stop()
        self.set_state("exploring", reason=reason)

    def do_stopping(self, now):
        self.stop()
        if abs(self.odom.twist.twist.linear.x) > 0.03:
            return
        plan = baylib.assess(self.obstacle_map(), self.target, self.pf_pose(), self.vehicle, self.cfg["bay"])
        if plan is None or self.occupied_now(self.target):
            return self.abandon("replan_failed")
        self.tracker = PathTracker(plan.legs, self.vehicle, self.cfg["track"])
        self.set_state("parking", bay=self.target.id, radius=round(plan.radius, 2))

    def do_parking(self, now):
        if not self.pf_healthy():
            return self.stop()
        tracker = self.tracker
        if tracker.on_last_leg and tracker.index == 0 and self.occupied_now(self.target):
            return self.abandon("bay_occupied")
        v, curvature, status = tracker.update(self.pf_pose(), self.odom.twist.twist.linear.x)
        if tracker.on_last_leg and status == "track":
            room = self.rear_gap() - self.cfg["bay"]["rear_clearance_m"]
            if room <= 0.0:
                status = "done"
            else:
                v = -min(abs(v), max(self.cfg["track"]["min_speed_m_s"],
                                     math.sqrt(2*self.cfg["track"]["decel_m_s2"]*room)))
        if status == "deviated":
            return self.finish("failed", reason="tracking_error")
        if status == "done":
            self.stop()
            return self.set_state("verifying")
        self.drive(v, curvature, parking=True)

    def rear_gap(self):
        points = self.local_points(("/scan_low_rear",), max_age=0.3)
        behind = points[(points[:, 0] < -self.vehicle.rear) &
                        (np.abs(points[:, 1]) < self.vehicle.half_width - 0.1)]
        return float(-self.vehicle.rear - behind[:, 0].max()) if len(behind) else math.inf

    def do_verifying(self, now):
        self.stop()
        if now - self.state_since < self.cfg["mission"]["standstill_s"]:
            return
        pose, goal = self.pf_pose(), self.target.goal
        error = to_local(goal, [pose[:2]])[0]
        self.target.decision = "parked"
        self.finish("parked", bay=self.target.id, position_error_m=float(math.hypot(*error)),
                    heading_error_deg=math.degrees(abs(wrap(pose[2] - goal[2]))),
                    rear_gap_m=self.rear_gap())

    def finish(self, status, **metrics):
        self.stop()
        self.set_state(status, **metrics)
        result = {"status": status, **metrics,
                  "bays": [{"id": b.id, "decision": b.decision, "mouth": b.mouth, **b.detail} for b in self.bays]}
        (self.log_dir/"result.json").write_text(json.dumps(result, indent=2, default=float) + "\n")

    def destroy_node(self):
        if self.state not in ("parked", "failed") and self.started is not None:
            self.finish("interrupted")
        self.stop()
        self.run_file.close()
        super().destroy_node()


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stopping = []
    signal.signal(signal.SIGINT, lambda *_: stopping.append(True))
    signal.signal(signal.SIGTERM, lambda *_: stopping.append(True))
    node = ParkingMission()
    while not stopping:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
