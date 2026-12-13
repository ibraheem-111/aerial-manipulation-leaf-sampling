# Copyright 2026 Ibraheem Saleem
# SPDX-License-Identifier: Apache-2.0
"""Open the prescribed-pose bench with a ROS joint-state bridge."""

from pathlib import Path
import uuid

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction,
    RegisterEventHandler, SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_nodes(context):
    """Resolve optional paths without passing empty CLI arguments."""
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    args = ['view' if gui else 'run', '--mode', LaunchConfiguration('mode').perform(context)]
    for key in ('config', 'output'):
        value = LaunchConfiguration(key).perform(context)
        if value:
            args += ['--' + key, value]
    executable = Path(get_package_prefix('aerial_contact')) / 'lib/aerial_contact/simulate'
    simulator = ExecuteProcess(cmd=[str(executable), *args], output='screen')
    return [
        RegisterEventHandler(OnProcessExit(target_action=simulator, on_exit=[
            EmitEvent(event=Shutdown(reason='Aerial-contact simulation finished'))])),
        simulator,
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=['/aerial_contact/joint_state@sensor_msgs/msg/JointState[gz.msgs.Model',
                        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'], output='screen'),
    ]


def generate_launch_description():
    """Keep the simulator and its bridge in the same isolated partition."""
    partition = 'aerial_contact_' + uuid.uuid4().hex
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('mode', default_value='airflow'),
        DeclareLaunchArgument('config', default_value=''),
        DeclareLaunchArgument('output', default_value=''),
        SetEnvironmentVariable('GZ_PARTITION', partition),
        OpaqueFunction(function=launch_nodes),
    ])
