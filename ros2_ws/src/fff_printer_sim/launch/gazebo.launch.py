"""Gazebo sim: printer in gz-sim + ros_gz bridge + G-code player + strip tracker + RViz.

ros2 launch fff_printer_sim gazebo.launch.py [gcode:=...] [gui:=false] [rviz:=false]
                                            [render_engine:=ogre] [time_scale:=1.0] [rate:=50.0]
gui:=false runs the Gazebo server only (no 3D window), the cheapest physics option.
render_engine:=ogre (Ogre 1) is lighter than the default ogre2 on old integrated GPUs.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def gazebo(context):
    world = LaunchConfiguration('world').perform(context)
    engine = LaunchConfiguration('render_engine').perform(context)
    gui = LaunchConfiguration('gui').perform(context).lower() in ('1', 'true')
    gz_args = f'-r {world} --render-engine {engine}' + ('' if gui else ' -s')
    return [IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py']),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items())]


def generate_launch_description():
    sim = FindPackageShare('fff_printer_sim')
    desc = FindPackageShare('fff_printer_description')
    urdf = ParameterValue(Command([
        'xacro ', PathJoinSubstitution([desc, 'urdf', 'fff_printer.urdf.xacro']),
        ' gazebo:=true']), value_type=str)
    sim_time = {'use_sim_time': True}

    return LaunchDescription([
        DeclareLaunchArgument('gcode', default_value=PathJoinSubstitution(
            [sim, 'gcode', 'square_tower.gcode']), description='G-code file to play'),
        DeclareLaunchArgument('world', default_value=PathJoinSubstitution(
            [sim, 'worlds', 'printer.sdf'])),
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo 3D window'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('render_engine', default_value='ogre2',
                              description='ogre2 or ogre (lighter)'),
        DeclareLaunchArgument('time_scale', default_value='1.0',
                              description='playback speed multiplier'),
        DeclareLaunchArgument('rate', default_value='50.0',
                              description='setpoint rate [Hz]'),

        OpaqueFunction(function=gazebo),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf, 'publish_frequency': 100.0}, sim_time]),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-world', 'printer_world', '-topic', 'robot_description',
                        '-name', 'fff_printer']),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': PathJoinSubstitution(
                 [sim, 'config', 'gz_bridge.yaml'])}, sim_time]),
        Node(package='topic_tools', executable='throttle',
             arguments=['messages', '/gz/clock', '100.0', '/clock']),
        Node(package='fff_printer_sim', executable='gcode_player', output='screen',
             parameters=[{'gcode': LaunchConfiguration('gcode'),
                          'rate': ParameterValue(LaunchConfiguration('rate'), value_type=float),
                          'time_scale': ParameterValue(LaunchConfiguration('time_scale'),
                                                       value_type=float)}, sim_time]),
        Node(package='fff_printer_sim', executable='strip_tracker', parameters=[sim_time]),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', PathJoinSubstitution([desc, 'rviz', 'printer.rviz'])],
             parameters=[sim_time]),
    ])
