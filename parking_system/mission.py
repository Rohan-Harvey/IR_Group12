#!/usr/bin/env python3
import csv
import json
import math
import signal
from pathlib import Path
import sys

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point, PoseWithCovarianceStamped, Twist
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
from visualization_msgs.msg import Marker, MarkerArray

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT))
from parking_system import bays as baylib
from parking_system.control import AisleFollower, PathTracker, moving_clusters, path_blocked
from parking_system.geometry import Vehicle, compose, inverse, to_local, to_world, wrap
from parking_system.grid import LogOddsGrid, ObstacleMap
from parking_system.ros_io import pose_tuple, scan_points, stamp_seconds, transform_pose

SCANS = ("/scan", "/scan_low_front", "/scan_low_rear")


class ParkingMission(Node):
    def __init__(self):
        super().__init__("parking_mission", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.declare_parameter("log_dir", "")
        self.cfg = json.loads((PROJECT/"config/parking.json").read_text())
        self.declare_parameter("max_extra_margin_m", self.cfg["uncertainty"]["max_extra_margin_m"])
        self.cfg["uncertainty"]["max_extra_margin_m"] = self.get_parameter("max_extra_margin_m").value
        self.check_path = self.declare_parameter("policy", "swept_path").value != "final_pose"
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
        self.people_pub = self.create_publisher(point_cloud2.PointCloud2, "/parking/people", 10)
        self.bay_pub = self.create_publisher(MarkerArray, "/parking/bays", 10)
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
        self.yielding, self.yields, self.person_seen, self.last_v = False, 0, -math.inf, 0.0
        self.blocked, self.held_since = False, None
        self.people_seen_at, self.people_points = None, np.empty((0, 2))
        self.state, self.state_since, self.started = None, 0.0, None
        self.last_bay_check = self.last_log = self.last_preview = -math.inf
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
        if self.now() - self.last_preview < 3.0:
            return
        self.last_preview = self.now()
        info = msg.info
        j, i = np.nonzero(np.asarray(msg.data).reshape(info.height, info.width)[::2, ::2] >= 65)
        j, i = 2*j, 2*i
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
            self.grid = ObstacleMap(self.map_msg.data, info.width, info.height, info.resolution,
                                    pose_tuple(info.origin), self.low)
        return self.grid

    def set_state(self, state, **detail):
        self.state, self.state_since = state, self.now()
        self.state_pub.publish(String(data=state))
        self.get_logger().info(f"{state} {detail if detail else ''}")

    def people(self):
        if self.people_seen_at == self.now():
            return self.people_points
        local, cfg = self.local_points(("/scan",)), self.cfg["people"]
        if self.map_msg is None or not len(local):
            return local
        world = to_world(self.slam_pose(), local)
        moving = self.obstacle_map().unexpected(world, cfg["map_clearance_m"])
        people = moving_clusters(local[moving], cfg["min_points"])
        header = self.map_msg.header
        cloud = np.column_stack((to_world(self.slam_pose(), people), np.zeros(len(people))))
        self.people_pub.publish(point_cloud2.create_cloud_xyz32(header, cloud.astype(np.float32)))
        self.people_seen_at, self.people_points = self.now(), people
        return people

    def surroundings(self):
        points, people = self.local_points(("/scan",)), self.people()
        if not len(people) or not len(points):
            return points
        gap = np.hypot(*(points[:, None, :] - people[None, :, :]).transpose(2, 0, 1)).min(axis=1)
        return points[gap > self.cfg["people"]["ignore_radius_m"]]

    def uncertainty_margin(self):
        c, pf = self.cfg["uncertainty"], self.pf_pose()
        if pf is None:
            return c["max_extra_margin_m"]
        std, slam, arm = np.sqrt(np.maximum(np.diag(self.pf_cov), 0)), self.slam_pose(), self.vehicle.front
        sigma = math.sqrt(std[0]**2 + std[1]**2 + (arm*std[2])**2 + (pf[0] - slam[0])**2 + (pf[1] - slam[1])**2
                          + (arm*wrap(pf[2] - slam[2]))**2 + c["map_sigma_m"]**2)
        return min(c["k_sigma"]*sigma, c["max_extra_margin_m"])

    def drive(self, v, curvature, parking=False):
        g, p, now = self.cfg["guard"], self.cfg["people"], self.now()
        reach = v*v/(2*g["decel_m_s2"]) + abs(v)*g["reaction_s"] + g["guard_parking_margin_m" if parking else "guard_margin_m"]
        blocked = path_blocked(self.local_points(), v, curvature, self.vehicle, reach, g["guard_side_margin_m"]) < math.inf
        people = self.people()
        in_path = path_blocked(people, v, curvature, self.vehicle, reach + p["stop_extra_m"], p["stop_side_m"]) < math.inf
        if in_path or parking and self.vehicle.contains((0.0, 0.0, 0.0), people, p["personal_space_m"]).any():
            self.person_seen = now
        yielding = now - self.person_seen < p["clear_s"]
        if yielding and not self.yielding:
            self.yields += 1
            self.get_logger().info("stopping for a person nearby")
        self.yielding = yielding
        if blocked and not self.blocked:
            self.get_logger().info(f"guard stop {{'parking': {parking}}}")
        self.blocked = blocked
        if blocked or yielding:
            v = 0.0
        else:
            if path_blocked(people, v, curvature, self.vehicle, p["slow_distance_m"], p["slow_side_m"]) < math.inf:
                v = math.copysign(min(abs(v), p["slow_speed_m_s"]), v)
            if abs(v) > abs(self.last_v):
                v = math.copysign(min(abs(v), abs(self.last_v) + g["accel_m_s2"]*0.1), v)
        self.last_v = v
        msg = Twist()
        msg.linear.x, msg.angular.z = float(v), float(v*curvature)
        self.cmd_pub.publish(msg)
        return v

    def stop(self):
        self.last_v = 0.0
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
        v, curvature = self.follower.update(self.surroundings(), pose[2])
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
                bay, found.id, found.seen = found, len(self.bays) + 1, [found.mouth[:2]]
                self.bays.append(bay)
                previous = None
            else:
                previous = bay.decision
                baylib.merge(bay, found)
            if bay.goal is not None and self.now() >= bay.blocked_until:
                baylib.assess(grid, bay, pose, self.vehicle, cfg, self.uncertainty_margin(), self.check_path)
                if bay.decision == "accept" and self.occupied_now(bay):
                    bay.decision = "reject_live_obstacle"
            ready = baylib.settled(bay)
            if bay.decision != previous:
                self.get_logger().info(f"bay {bay.id}: {bay.decision} {bay.detail}")
            self.show_bay(bay)
            if ready and self.pf_healthy():
                return bay
        return None

    def show_bay(self, bay):
        half, depth = bay.width/2, bay.side*bay.depth
        corners = to_world(bay.mouth, [(-half, 0.0), (half, 0.0), (half, depth), (-half, depth), (-half, 0.0)])
        colour = (0.2, 0.8, 0.3) if bay.decision in ("accept", "parked") else (
            (0.95, 0.2, 0.2) if bay.decision.startswith("reject") else (0.7, 0.7, 0.7))
        marker = Marker(type=Marker.LINE_STRIP, ns="bays", id=bay.id, lifetime=Duration(sec=0 if bay.decision == "parked" else 10))
        marker.header.frame_id, marker.header.stamp = "map", self.get_clock().now().to_msg()
        marker.scale.x = 0.12
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = (*colour, 1.0)
        marker.points = [Point(x=float(x), y=float(y)) for x, y in corners]
        self.bay_pub.publish(MarkerArray(markers=[marker]))

    def occupied_now(self, bay):
        pose = self.slam_pose()
        inside = self.vehicle.contains(bay.goal, to_world(pose, self.local_points()), 0.1).any()
        near = self.vehicle.contains(bay.goal, to_world(pose, self.people()), self.cfg["people"]["slow_side_m"]).any()
        return bool(inside or near)

    def abandon(self, reason):
        self.target.decision, self.target.blocked_until = "reject_" + reason, self.now() + 60.0
        self.tracker = None
        self.stop()
        self.set_state("exploring", reason=reason)

    def do_stopping(self, now):
        self.stop()
        if abs(self.odom.twist.twist.linear.x) > 0.03:
            return
        plan = baylib.assess(self.obstacle_map(), self.target, self.pf_pose(), self.vehicle, self.cfg["bay"],
                             self.uncertainty_margin(), self.check_path)
        if plan is None or self.occupied_now(self.target):
            return self.abandon("replan_failed")
        self.tracker, self.recentred = PathTracker(plan.legs, self.vehicle, self.cfg["track"]), False
        self.set_state("parking", bay=self.target.id, radius=round(plan.radius, 2))

    def recentre(self):
        self.recentred = True
        pose, bay, cfg = self.slam_pose(), self.target, self.cfg["bay"]
        found = baylib.detect(self.obstacle_map(), pose, self.follower.aisle_heading(pose[2]), self.vehicle,
                              {**cfg, "search_behind_m": cfg["recentre_behind_m"]})
        match = [b for b in found if b.side == bay.side and math.dist(b.mouth[:2], bay.mouth[:2]) < 1.0]
        if not match:
            return
        shift = float(np.clip(to_local(bay.mouth, [match[0].mouth[:2]])[0][0], -0.3, 0.3))
        step = shift*np.array([math.cos(bay.mouth[2]), math.sin(bay.mouth[2])])
        self.tracker.legs[-1][1][:, :2] += step
        bay.goal = (bay.goal[0] + step[0], bay.goal[1] + step[1], bay.goal[2])
        self.get_logger().info(f"bay {bay.id} re-centred by {shift:+.2f} m")

    def do_parking(self, now):
        if not self.pf_healthy():
            return self.stop()
        tracker = self.tracker
        if tracker.on_last_leg and tracker.index == 0 and self.occupied_now(self.target):
            return self.abandon("bay_occupied")
        if tracker.on_last_leg and not self.recentred:
            self.recentre()
        v, curvature, status = tracker.update(self.pf_pose(), self.odom.twist.twist.linear.x)
        if tracker.on_last_leg and status == "track":
            room = self.rear_gap() - self.cfg["bay"]["rear_clearance_m"]
            if room <= 0.0 and tracker.remaining < self.cfg["track"]["kerb_window_m"]:
                status = "done"
            elif room <= 0.0:
                v = 0.0
            else:
                v = -min(abs(v), max(self.cfg["track"]["min_speed_m_s"],
                                     math.sqrt(2*self.cfg["track"]["decel_m_s2"]*room)))
        if status == "deviated":
            return self.finish("failed", reason="tracking_error")
        if status == "done":
            self.stop()
            return self.set_state("verifying")
        sent = self.drive(v, curvature, parking=True)
        stalled = abs(sent) > 0.05 and abs(self.odom.twist.twist.linear.x) < 0.02
        held = (sent == 0.0 and not self.yielding) or stalled
        self.held_since = (self.held_since or now) if held else None
        if self.held_since is not None and now - self.held_since > self.cfg["guard"]["give_up_s"]:
            self.finish("failed", reason="stalled" if stalled else "held")

    def rear_gap(self):
        points = self.local_points(("/scan_low_rear",), max_age=0.3)
        behind = points[(points[:, 0] < -self.vehicle.rear) &
                        (np.abs(points[:, 1]) < self.vehicle.half_width - 0.1)]
        return float(-self.vehicle.rear - behind[:, 0].max()) if len(behind) else math.inf

    def do_verifying(self, now):
        self.stop()
        if now - self.state_since < self.cfg["mission"]["standstill_s"]:
            return
        pose, goal, cfg = self.pf_pose(), self.target.goal, self.cfg["mission"]
        position = float(math.hypot(*to_local(goal, [pose[:2]])[0]))
        heading = math.degrees(abs(wrap(pose[2] - goal[2])))
        inside = position <= cfg["final_position_tolerance_m"] and heading <= cfg["final_heading_tolerance_deg"]
        self.target.decision = "parked" if inside else "parked_out_of_tolerance"
        self.show_bay(self.target)
        self.finish("parked" if inside else "failed", reason="" if inside else "final_pose_out_of_tolerance",
                    bay=self.target.id, position_error_m=position, heading_error_deg=heading,
                    rear_gap_m=self.rear_gap())

    def finish(self, status, **metrics):
        self.stop()
        self.set_state(status, **metrics)
        result = {"status": status, **metrics, "yields_to_people": self.yields,
                  "max_extra_margin_m": self.cfg["uncertainty"]["max_extra_margin_m"],
                  "bays": [{"id": b.id, "decision": b.decision, "mouth": b.mouth, "width_m": round(b.width, 3),
                            "depth_m": round(b.depth, 3), **b.detail} for b in self.bays]}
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
