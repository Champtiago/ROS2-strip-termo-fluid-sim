"""Lightweight sim: G-code player as ideal axes + strip tracker + RViz. No physics engine.

ros2 launch fff_printer_sim lite.launch.py [gcode:=/path/file.gcode] [rviz:=false]
                                          [time_scale:=2.0] [rate:=50.0]
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sim = FindPackageShare('fff_printer_sim')
    desc = FindPackageShare('fff_printer_description')
    urdf = ParameterValue(Command([
        'xacro ', PathJoinSubstitution([desc, 'urdf', 'fff_printer.urdf.xacro'])]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('gcode', default_value=PathJoinSubstitution(
            [sim, 'gcode', 'square_tower.gcode']), description='G-code file to play'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('time_scale', default_value='1.0',
                              description='playback speed multiplier'),
        DeclareLaunchArgument('rate', default_value='50.0',
                              description='setpoint / joint state rate [Hz]'),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf, 'publish_frequency': 100.0}]),
        Node(package='fff_printer_sim', executable='gcode_player', output='screen',
             parameters=[{'gcode': LaunchConfiguration('gcode'),
                          'publish_joint_states': True,
                          'rate': ParameterValue(LaunchConfiguration('rate'), value_type=float),
                          'time_scale': ParameterValue(LaunchConfiguration('time_scale'),
                                                       value_type=float)}]),
        Node(package='fff_printer_sim', executable='strip_tracker'),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', PathJoinSubstitution([desc, 'rviz', 'printer.rviz'])]),
    ])
