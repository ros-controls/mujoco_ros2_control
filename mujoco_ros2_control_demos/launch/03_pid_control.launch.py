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
Tutorial 3: PID Control

This tutorial demonstrates using PID controllers with MuJoCo simulation.
PID control enables velocity and effort control modes by using motor actuators
instead of position actuators in the MJCF model.

Key concepts:
- Using demo_resources/pid_control/test_robot_pid.xml with motor actuators
- Configuring PID gains in config/mujoco_pid.yaml
- Position and velocity command interfaces
- Motor actuators for torque-based control

Resources used:
- demo_resources/scenes/scene_pid.xml (scene with PID robot)
- demo_resources/pid_control/test_robot_pid.xml (robot with motor actuators)
- config/mujoco_pid.yaml (PID gain configuration)

Usage:
    ros2 launch mujoco_ros2_control_demos 03_pid_control.launch.py
    ros2 launch mujoco_ros2_control_demos 03_pid_control.launch.py headless:=true
    ros2 launch mujoco_ros2_control_demos 03_pid_control.launch.py position_pid_type:=derivative_on_measurement
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue, ParameterFile
from launch_ros.substitutions import FindPackageShare


def launch_setup(context, *args, **kwargs):
    pkg_share = FindPackageShare("mujoco_ros2_control_demos")

    # Build robot description with PID control enabled
    # This uses demo_resources/scenes/scene_pid.xml which includes the PID robot model
    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution([pkg_share, "demo_resources", "robot", "test_robot.urdf"]),
            " use_pid:=true",
            " headless:=",
            LaunchConfiguration("headless"),
            " position_pid_type:=",
            LaunchConfiguration("position_pid_type"),
            " use_mjcf_from_topic:=false",
            " use_transmissions:=false",
        ]
    )

    robot_description_str = robot_description_content.perform(context)
    robot_description = {"robot_description": ParameterValue(value=robot_description_str, value_type=str)}

    parameters_file = PathJoinSubstitution([pkg_share, "config", "controllers.yaml"])

    nodes = []

    # Robot state publisher
    nodes.append(
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="both",
            parameters=[robot_description, {"use_sim_time": True}],
        )
    )

    # ros2_control node with MuJoCo - PID gains loaded from mujoco_pid.yaml
    nodes.append(
        Node(
            package="mujoco_ros2_control",
            executable="ros2_control_node",
            emulate_tty=True,
            output="both",
            parameters=[
                {"use_sim_time": True},
                ParameterFile(parameters_file),
            ],
            remappings=(
                [("~/robot_description", "/robot_description")] if os.environ.get("ROS_DISTRO") == "humble" else []
            ),
            on_exit=Shutdown(),
        )
    )

    # Controller spawners
    controllers_to_spawn = ["joint_state_broadcaster", "position_controller", "gripper_controller"]
    for controller in controllers_to_spawn:
        nodes.append(
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[controller, "--param-file", parameters_file],
                output="both",
            )
        )

    return nodes


def generate_launch_description():
    headless = DeclareLaunchArgument(
        "headless",
        default_value="false",
        description="Run simulation without visualization window",
    )

    position_pid_type = DeclareLaunchArgument(
        "position_pid_type",
        default_value="derivative_on_error",
        description="How position PID controllers compute their derivative term: "
        "'derivative_on_error' or 'derivative_on_measurement'",
        choices=["derivative_on_error", "derivative_on_measurement"],
    )

    return LaunchDescription(
        [
            headless,
            position_pid_type,
            OpaqueFunction(function=launch_setup),
        ]
    )
