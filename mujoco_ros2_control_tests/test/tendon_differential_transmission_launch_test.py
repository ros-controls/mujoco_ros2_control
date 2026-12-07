#!/usr/bin/env python3

# Copyright 2026 PAL Robotics S.L.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Test: two MuJoCo actuators on fixed tendons, named unlike any joint, drive 'joint_a' and 'joint_b'
through a DifferentialTransmission whose actuators are the tendons. The actuators must report the
tendons' state (length and the force along them), so that the joints read back what they were
commanded and carry their bodies' weight. See register_mujoco_actuators() and read() in
mujoco_system_interface.cpp.
"""

import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from controller_manager.test_utils import check_controllers_running, check_if_js_published, check_node_running
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_testing.actions import ReadyToTest
from launch_testing.util import KeepAliveProc
from launch_testing_ros import WaitForTopics
import pytest
import rclpy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

JOINTS = ["joint_a", "joint_b"]
TENDONS = ["diff_actuator_1", "diff_actuator_2"]
# Joint reductions of the DifferentialTransmission, equal to the tendon coefficients in the MJCF.
JOINT_REDUCTIONS = [2.0, 0.5]
MASSES = [0.5, 0.2]
GRAVITY = 9.81
TARGETS = [0.1, -0.2]
POSITION_TOLERANCE = 0.002
EFFORT_TOLERANCE = 0.05


def tendon_lengths(joint_positions):
    """Lengths of the two fixed tendons, as MuJoCo computes them from the joint positions."""
    a = joint_positions[0] * JOINT_REDUCTIONS[0]
    b = joint_positions[1] * JOINT_REDUCTIONS[1]
    return [a + b, a - b]


def tendon_forces(joint_efforts):
    """Forces along the two tendons that produce the given joint efforts (the inverse of J^T)."""
    a = joint_efforts[0] / JOINT_REDUCTIONS[0]
    b = joint_efforts[1] / JOINT_REDUCTIONS[1]
    return [(a + b) / 2.0, (a - b) / 2.0]


@pytest.mark.rostest
def generate_test_description():
    launch_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("mujoco_ros2_control_tests"),
                "launch/tendon_differential_transmission_test_launch.py",
            )
        ),
        launch_arguments={"headless": "true"}.items(),
    )

    return LaunchDescription([launch_include, KeepAliveProc(), ReadyToTest()])


class TestTendonActuatorsInDifferentialTransmission(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node("tendon_differential_transmission_test_node")
        self._latest_js = None
        self._latest_actuator_js = None
        self.node.create_subscription(JointState, "/joint_states", self._joint_state_cb, 10)
        self.node.create_subscription(JointState, "/mujoco_actuators_states", self._actuator_state_cb, 10)

    def tearDown(self):
        self.node.destroy_node()

    def _joint_state_cb(self, msg):
        self._latest_js = msg

    def _actuator_state_cb(self, msg):
        self._latest_actuator_js = msg

    def spin_until(self, predicate, timeout=15.0, spin_period=0.05):
        end_time = time.time() + timeout
        while time.time() < end_time:
            rclpy.spin_once(self.node, timeout_sec=spin_period)
            if predicate():
                return True
        return False

    def get_values(self, msg, field, names):
        if msg is None or any(name not in msg.name for name in names):
            return None
        return [getattr(msg, field)[msg.name.index(name)] for name in names]

    def test_node_start(self):
        check_node_running(self.node, "robot_state_publisher")

    def test_clock(self):
        with WaitForTopics([("/clock", Clock)], timeout=10.0):
            print("/clock is receiving messages!")

    def test_tendon_actuators_go_by_the_tendon_names(self):
        check_if_js_published("/joint_states", JOINTS)
        # The joints have no actuator of their own, so they are listed as passive next to the tendons.
        check_if_js_published("/mujoco_actuators_states", TENDONS + JOINTS)

    def test_differential_through_tendons(self):
        check_controllers_running(self.node, ["joint_state_broadcaster", "position_controller"])

        pub = self.node.create_publisher(Float64MultiArray, "/position_controller/commands", 10)
        self.assertTrue(
            self.spin_until(lambda: pub.get_subscription_count() > 0, timeout=5.0),
            "Controller did not subscribe to commands",
        )

        command = Float64MultiArray()
        command.data = TARGETS
        end_time = time.time() + 2.0
        while time.time() < end_time:
            pub.publish(command)
            rclpy.spin_once(self.node, timeout_sec=0.05)

        # The command reaches the tendon actuators through the transmission, so the joints settle on it.
        def joints_at_targets():
            positions = self.get_values(self._latest_js, "position", JOINTS)
            return positions is not None and all(abs(p - t) < POSITION_TOLERANCE for p, t in zip(positions, TARGETS))

        reached = self.spin_until(joints_at_targets, timeout=10.0)
        self.assertTrue(
            reached,
            f"Joints are at {self.get_values(self._latest_js, 'position', JOINTS)}, expected {TARGETS}",
        )
        # Let a fresh state of the settled system arrive on both topics.
        self._latest_js = None
        self._latest_actuator_js = None
        self.spin_until(lambda: self._latest_js is not None and self._latest_actuator_js is not None, timeout=5.0)

        # The tendon actuators report the tendon lengths.
        expected_lengths = tendon_lengths(TARGETS)
        lengths = self.get_values(self._latest_actuator_js, "position", TENDONS)
        self.assertIsNotNone(lengths, "No state received for the tendon actuators")
        for tendon, length, expected in zip(TENDONS, lengths, expected_lengths):
            self.assertAlmostEqual(
                length,
                expected,
                delta=POSITION_TOLERANCE,
                msg=f"Tendon actuator '{tendon}' reads {length}, expected {expected}",
            )

        # At rest each joint carries its body's weight, read through the transmission from the
        # forces the actuators apply along their tendons.
        expected_joint_efforts = [m * GRAVITY for m in MASSES]
        joint_efforts = self.get_values(self._latest_js, "effort", JOINTS)
        self.assertIsNotNone(joint_efforts, "No joint state received")
        for joint, effort, expected in zip(JOINTS, joint_efforts, expected_joint_efforts):
            self.assertAlmostEqual(
                effort,
                expected,
                delta=EFFORT_TOLERANCE,
                msg=f"Joint '{joint}' effort is {effort}, expected {expected}",
            )

        expected_forces = tendon_forces(expected_joint_efforts)
        forces = self.get_values(self._latest_actuator_js, "effort", TENDONS)
        for tendon, force, expected in zip(TENDONS, forces, expected_forces):
            self.assertAlmostEqual(
                force,
                expected,
                delta=EFFORT_TOLERANCE,
                msg=f"Tendon actuator '{tendon}' effort is {force}, expected {expected}",
            )
