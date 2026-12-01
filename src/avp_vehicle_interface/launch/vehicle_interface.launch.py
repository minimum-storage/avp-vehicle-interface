"""Bring up the vehicle interface and (optionally) the mock vehicle on the same CAN bus.

    ros2 launch avp_vehicle_interface vehicle_interface.launch.py
    ros2 launch avp_vehicle_interface vehicle_interface.launch.py use_mock:=false  # real car
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(
        get_package_share_directory("avp_vehicle_interface"), "config", "params.yaml"
    )
    can_iface = LaunchConfiguration("can_interface")

    return LaunchDescription([
        DeclareLaunchArgument("can_interface", default_value="vcan0"),
        DeclareLaunchArgument("use_mock", default_value="true"),
        Node(
            package="avp_vehicle_interface",
            executable="vehicle_interface_node",
            name="vehicle_interface",
            parameters=[params, {"can_interface": can_iface}],
            output="screen",
        ),
        Node(
            package="avp_vehicle_interface",
            executable="mock_vehicle_node",
            name="mock_vehicle",
            parameters=[params, {"can_interface": can_iface}],
            output="screen",
            condition=IfCondition(LaunchConfiguration("use_mock")),
        ),
    ])
