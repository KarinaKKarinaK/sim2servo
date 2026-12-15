"""Brings up the SO-101 on MujocoBus, runs the beam policy controller, checks motion and the CSV."""

import csv
import os
import subprocess
import tempfile
import time
import unittest

import launch
import launch_testing.actions
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from sensor_msgs.msg import JointState

CSV_PATH = os.path.join(tempfile.mkdtemp(prefix="sim2servo_ros_"), "run.csv")
JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory("sim2servo_ros")
    return launch.LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, "launch", "so101.launch.py")),
            launch_arguments={"log_csv": CSV_PATH}.items(),
        ),
        launch_testing.actions.ReadyToTest(),
    ])


def ros2_control(*args):
    return subprocess.run(["ros2", "control", *args], capture_output=True, text=True, timeout=30)


def controller_active(name):
    out = ros2_control("list_controllers").stdout
    return any(name in line and "active" in line and "inactive" not in line
               for line in out.splitlines())


class TestSo101Sim(unittest.TestCase):
    def test_policy_moves_joints_and_writes_csv(self):
        rclpy.init()
        node = rclpy.create_node("test_so101_sim")
        samples = []
        node.create_subscription(
            JointState, "/joint_states",
            lambda msg: samples.append(dict(zip(msg.name, msg.position))), 100)
        try:
            deadline = time.time() + 90
            while not controller_active("beam_policy_controller"):
                self.assertLess(time.time(), deadline, "beam_policy_controller never became active")
                rclpy.spin_once(node, timeout_sec=0.5)

            # Keep the samples from before activation: the policy may settle the ball
            # before a slow runner reports the controller as active.
            end = time.time() + 4.0
            while time.time() < end:
                rclpy.spin_once(node, timeout_sec=0.1)
            self.assertGreater(len(samples), 50, "too few /joint_states messages")
            self.assertEqual(set(JOINTS), set(samples[0]))
            wrist = [s["wrist_flex"] for s in samples]
            self.assertGreater(max(wrist) - min(wrist), 0.01, "wrist_flex did not move")
        finally:
            node.destroy_node()
            rclpy.shutdown()

        # Deactivate the hardware so it writes the CSV.
        r = ros2_control("switch_controllers", "--deactivate", "beam_policy_controller",
                         "joint_state_broadcaster")
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        r = ros2_control("set_hardware_component_state", "SO101", "inactive")
        self.assertEqual(r.returncode, 0, r.stdout + r.stderr)
        deadline = time.time() + 10
        while not os.path.exists(CSV_PATH) and time.time() < deadline:
            time.sleep(0.2)
        self.assertTrue(os.path.exists(CSV_PATH), "CSV not written")

        with open(CSV_PATH) as f:
            rows = list(csv.DictReader(f))
        header = list(rows[0].keys())
        self.assertEqual(
            header, ["t", "t_command"] + [f"command_{j}" for j in JOINTS] + [f"angle_{j}" for j in JOINTS])
        self.assertGreater(len(rows), 200)
        t = [float(r["t"]) for r in rows]
        self.assertTrue(all(b > a for a, b in zip(t, t[1:])), "t is not increasing")
        angle = [float(r["angle_wrist_flex"]) for r in rows]
        command = [float(r["command_wrist_flex"]) for r in rows]
        self.assertGreater(max(angle) - min(angle), 0.01)
        self.assertGreater(max(command) - min(command), 0.01)
