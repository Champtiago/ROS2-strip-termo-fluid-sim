"""Lite sim coupled to the OpenFOAM strand CFD through preCICE (./run.sh coupled).

ros2 launch fff_printer_sim coupled.launch.py [gcode:=...] [printer:=...] [rviz:=false]
                                              [out:=/ws/foam_runs/coupled]
                                              [any other foam/strip.py option:=value]

Runs foam/strip.py coupled:=true, the lite nodes on the simulation clock and cfd_bridge,
which owns that clock: while the CFD runs, the printer moves one preCICE window at a time.
Coupling starts at the first extrusion, so use strand-like G-code (single_strip.gcode).
"""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction,
                            IncludeLaunchDescription, OpaqueFunction)
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare

STRIP = Path(__file__).resolve().parent.parent / 'foam' / 'strip.py'   # symlink install
LITE_ARGS = ('gcode', 'printer', 'rviz', 'time_scale', 'rate')


def cfd(context):
    conf = context.launch_configurations
    out = conf.get('out', '/ws/foam_runs/coupled')
    opts = [f'{k}:={v}' for k, v in conf.items() if k not in LITE_ARGS + ('out',) and v]
    return [
        ExecuteProcess(cmd=['python3', str(STRIP), 'coupled:=true', f'out:={out}',
                            f'gcode:={conf["gcode"]}', f'printer:={conf["printer"]}', *opts],
                       output='screen'),
        Node(package='fff_printer_sim', executable='cfd_bridge', output='screen',
             parameters=[{'case': out}]),
    ]


def generate_launch_description():
    sim = FindPackageShare('fff_printer_sim')
    return LaunchDescription([
        DeclareLaunchArgument('gcode', default_value=PathJoinSubstitution(
            [sim, 'gcode', 'single_strip.gcode'])),
        DeclareLaunchArgument('printer', default_value=''),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=cfd),
        GroupAction([
            SetParameter(name='use_sim_time', value=True),
            IncludeLaunchDescription(
                PathJoinSubstitution([sim, 'launch', 'lite.launch.py']),
                launch_arguments={k: LaunchConfiguration(k)
                                  for k in ('gcode', 'printer', 'rviz')}.items()),
        ]),
    ])
