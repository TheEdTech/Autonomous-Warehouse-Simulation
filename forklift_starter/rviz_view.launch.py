"""Geometry/joint-slider preview only; do not run alongside the simulated state publishers."""
from pathlib import Path
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    urdf=(Path(__file__).parent/'forklift.urdf').read_text()
    return LaunchDescription([
        Node(package='robot_state_publisher',executable='robot_state_publisher',parameters=[{'robot_description':urdf}]),
        Node(package='joint_state_publisher_gui',executable='joint_state_publisher_gui'),
        Node(package='rviz2',executable='rviz2',arguments=['-d',str(Path(__file__).parent/'forklift.rviz')])])
