"""Lightweight sim: G-code player as ideal axes + strip tracker + RViz. No physics engine.

ros2 launch fff_printer_sim lite.launch.py [gcode:=/path/file.gcode] [printer:=my.cfg]
                                          [rviz:=false] [time_scale:=2.0] [rate:=50.0]
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from fff_printer_sim import printer


def printer_nodes(context):
    gcode = LaunchConfiguration('gcode').perform(context)
    p = printer.load(LaunchConfiguration('printer').perform(context) or gcode)
    urdf = ParameterValue(Command([
        'xacro ', PathJoinSubstitution([FindPackageShare('fff_printer_description'), 'urdf',
                                        'fff_printer.urdf.xacro']),
        ' ', printer.xacro_args(p)]), value_type=str)
    return [
        LogInfo(msg=printer.describe(p)),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf, 'publish_frequency': 100.0}]),
        Node(package='fff_printer_sim', executable='gcode_player', output='screen',
             parameters=[{'gcode': gcode,
                          'publish_joint_states': True,
                          'rate': ParameterValue(LaunchConfiguration('rate'), value_type=float),
                          'time_scale': ParameterValue(LaunchConfiguration('time_scale'),
                                                       value_type=float),
                          **{k: p[k] for k in printer.PLAYER_KEYS}}]),
    ]


def generate_launch_description():
    sim = FindPackageShare('fff_printer_sim')
    desc = FindPackageShare('fff_printer_description')

    return LaunchDescription([
        DeclareLaunchArgument('gcode', default_value=PathJoinSubstitution(
            [sim, 'gcode', 'square_tower.gcode']), description='G-code file to play'),
        DeclareLaunchArgument('printer', default_value='',
                              description='printer profile (see fff_printer_sim/printer.py); '
                                          'empty = read it from the G-code, else defaults'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('time_scale', default_value='1.0',
                              description='playback speed multiplier'),
        DeclareLaunchArgument('rate', default_value='50.0',
                              description='setpoint / joint state rate [Hz]'),

        OpaqueFunction(function=printer_nodes),
        Node(package='fff_printer_sim', executable='strip_tracker'),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', PathJoinSubstitution([desc, 'rviz', 'printer.rviz'])]),
    ])
