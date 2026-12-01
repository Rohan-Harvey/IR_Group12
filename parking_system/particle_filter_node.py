#!/usr/bin/env python3
import json
import math
from pathlib import Path
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseArray, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT))
from parking_system.geometry import compose
from parking_system.particle_filter import LikelihoodMap, ParticleFilter, odometry_delta
from parking_system.ros_io import stamp_seconds, transform_pose, yaw_of


class ParticleLocalisation(Node):
    def __init__(self):
        super().__init__("parking_particle_filter",
                         parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.cfg = json.loads((PROJECT/"config/parking.json").read_text())["pf"]
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.filter = self.previous_odom = self.map_message = None
        self.map_stamp = -math.inf
        self.last_update = -math.inf
        self.scan = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, "/parking/pf_pose", 10)
        self.particles_pub = self.create_publisher(PoseArray, "/parking/pf_particles", 10)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, latched)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_timer(0.05, self.tick)

    def on_map(self, message):
        self.map_message = message

    def on_scan(self, message):
        self.scan = message

    def likelihood_map(self, message):
        info = message.info
        data = np.asarray(message.data, dtype=np.int16).reshape(info.height, info.width)
        origin = [info.origin.position.x, info.origin.position.y, yaw_of(info.origin.orientation)]
        return LikelihoodMap(data, info.resolution, origin, self.cfg)

    def tick(self):
        scan, message = self.scan, self.map_message
        if scan is None or message is None:
            return
        stamp = stamp_seconds(scan.header.stamp)
        if stamp - self.last_update < self.cfg["update_interval_s"]:
            return
        at = Time.from_msg(scan.header.stamp)
        try:
            odom = transform_pose(self.buffer, "odom", self.cfg["robot_frame"], at)
            laser = transform_pose(self.buffer, self.cfg["robot_frame"], scan.header.frame_id, at)
            slam = transform_pose(self.buffer, "map", "odom", at) if self.filter is None else None
        except TransformException:
            return
        self.last_update = stamp
        try:
            if self.filter is None:
                candidate = ParticleFilter(self.likelihood_map(message), self.cfg)
                candidate.initialize(compose(slam, odom))
                self.filter, self.map_stamp = candidate, stamp
                self.get_logger().info("Particle filter initialised from the first SLAM map.")
            elif stamp - self.map_stamp >= self.cfg["map_refresh_interval_s"]:
                self.filter.map = self.likelihood_map(message)
                self.map_stamp = stamp
            if self.previous_odom is not None:
                self.filter.predict(odometry_delta(self.previous_odom, odom))
            self.previous_odom = np.asarray(odom)
            angles = scan.angle_min + np.arange(len(scan.ranges))*scan.angle_increment
            pose, covariance = self.filter.correct(angles, scan.ranges, scan.range_min, scan.range_max, laser)
        except ValueError as error:
            self.get_logger().warning(f"Particle filter: {error}", throttle_duration_sec=5.0)
            if "lost" in str(error):
                self.filter = self.previous_odom = None
            return
        out = PoseWithCovarianceStamped()
        out.header.frame_id, out.header.stamp = "map", scan.header.stamp
        out.pose.pose = self.pose(pose)
        full = np.zeros((6, 6))
        full[np.ix_([0, 1, 5], [0, 1, 5])] = covariance
        out.pose.covariance = full.ravel().tolist()
        self.pose_pub.publish(out)
        show = self.filter.particles[::max(1, self.filter.count//self.cfg["display_particles"])]
        self.particles_pub.publish(PoseArray(header=out.header, poses=[self.pose(p) for p in show]))

    @staticmethod
    def pose(p):
        pose = Pose()
        pose.position.x, pose.position.y = float(p[0]), float(p[1])
        pose.orientation.z, pose.orientation.w = math.sin(p[2]/2), math.cos(p[2]/2)
        return pose


def main():
    rclpy.init()
    try:
        rclpy.spin(ParticleLocalisation())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
