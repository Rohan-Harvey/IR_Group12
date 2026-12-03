import csv
from pathlib import Path
import sys

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from parking_system.ros_io import pose_tuple, stamp_seconds


class TruthRecorder(Node):
    def __init__(self):
        super().__init__("truth_recorder", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.declare_parameter("log_dir", "")
        self.declare_parameter("people", "")
        path = Path(self.get_parameter("log_dir").value)
        path.mkdir(parents=True, exist_ok=True)
        self.file = open(path/"truth.csv", "w", newline="")
        self.writer = csv.writer(self.file)
        self.writer.writerow(("sim_s", "x", "y", "yaw"))
        self.last = -1.0
        self.create_subscription(Odometry, "/evaluation/ground_truth", self.on_truth, qos_profile_sensor_data)
        names = [n for n in self.get_parameter("people").value.split(",") if n]
        if names:
            self.people_file = open(path/"people.csv", "w", newline="")
            self.people = csv.writer(self.people_file)
            self.people.writerow(("sim_s", "name", "x", "y"))
        for name in names:
            self.create_subscription(Odometry, f"/evaluation/{name}", lambda m, n=name: self.on_person(n, m), 10)

    def on_person(self, name, msg):
        self.people.writerow((round(stamp_seconds(msg.header.stamp), 2), name,
                              round(msg.pose.pose.position.x, 3), round(msg.pose.pose.position.y, 3)))
        self.people_file.flush()

    def on_truth(self, msg):
        t = stamp_seconds(msg.header.stamp)
        if t - self.last < 0.1:
            return
        self.last = t
        self.writer.writerow((round(t, 2), *(round(v, 4) for v in pose_tuple(msg.pose.pose))))
        self.file.flush()


def main():
    rclpy.init()
    try:
        rclpy.spin(TruthRecorder())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
