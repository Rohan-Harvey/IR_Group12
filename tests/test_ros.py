import os
import signal
import subprocess
import sys
import tempfile
import time
import unittest

from common import ROOT

try:
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import String
except ImportError:
    rclpy = None


@unittest.skipIf(rclpy is None, "needs a sourced ROS 2")
class NodeStartupTests(unittest.TestCase):
    def test_nodes_start_report_waiting_and_shut_down_cleanly(self):
        env = {**os.environ, "ROS_DOMAIN_ID": str(100 + os.getpid() % 100)}
        os.environ["ROS_DOMAIN_ID"] = env["ROS_DOMAIN_ID"]
        log_dir = tempfile.mkdtemp()
        nodes = [subprocess.Popen([sys.executable, str(ROOT/"parking_system"/name), "--ros-args", "-p", f"log_dir:={log_dir}"],
                                  env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                 for name in ("mission.py", "particle_filter_node.py")]
        rclpy.init()
        node = rclpy.create_node("startup_test")
        states = []
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String, "/parking/state", lambda m: states.append(m.data), latched)
        deadline = time.time() + 20
        while not states and time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        node.destroy_node()
        rclpy.shutdown()
        alive = [n.poll() is None for n in nodes]
        for n in nodes:
            n.send_signal(signal.SIGINT)
        codes = [n.wait(timeout=10) for n in nodes]
        self.assertEqual(states[:1], ["waiting"])
        self.assertEqual(alive, [True, True])
        self.assertEqual(codes[0], 0)
        self.assertTrue(os.path.exists(os.path.join(log_dir, "run.csv")))


if __name__ == "__main__":
    unittest.main()
