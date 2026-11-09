"""Start RViz with a configurable config file and no robot specific defaults.

The default config shows the environment published by the planning server
(TesseractWorkbench in Monitor mode), so no robot description is needed here.
rviz_config_file accepts a package:// URI or a filesystem path.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PACKAGE_PREFIX = 'package://'
FILE_PREFIX = 'file://'


def _resolve_path(uri):
    if uri.startswith(PACKAGE_PREFIX):
        package_name, _, relative_path = uri[len(PACKAGE_PREFIX):].partition('/')
        return os.path.join(get_package_share_directory(package_name), relative_path)
    if uri.startswith(FILE_PREFIX):
        return uri[len(FILE_PREFIX):]
    return uri


def _launch_setup(context):
    rviz_config = _resolve_path(
        LaunchConfiguration('rviz_config_file').perform(context)
    )
    return [
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config],
            output='screen',
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'rviz_config_file',
                default_value=(
                    'package://revised_planning_server/config/'
                    'revised_planning_server_monitor.rviz'
                ),
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
