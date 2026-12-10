"""Strand lab: one vertical PLA strand with a heat source and a cooling jet you drag in RViz.

ros2 launch fff_printer_sim lab.launch.py [rviz:=false]
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'world', '--child-frame-id', 'lab']),
        Node(package='fff_printer_sim', executable='strand_lab', output='screen'),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', PathJoinSubstitution([FindPackageShare('fff_printer_sim'), 'rviz',
                                                    'strand_lab.rviz'])]),
    ])
