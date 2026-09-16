import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def _share_file(package_name, relative_path):
    return os.path.join(get_package_share_directory(package_name), relative_path)


def _load_semantic_description(semantic_file):
    root = ET.parse(semantic_file).getroot()
    root.insert(
        0,
        ET.Element(
            'contact_managers_plugin_config',
            {
                'filename': (
                    'package://tesseract/support/urdf/'
                    'contact_manager_plugins.yaml'
                )
            },
        ),
    )
    root.insert(
        0,
        ET.Element(
            'kinematics_plugin_config',
            {
                'filename': (
                    'package://revised_planning_server/config/'
                    'tesseract_kinematics_plugins.yaml'
                )
            },
        ),
    )
    return ET.tostring(root, encoding='unicode')


def _launch_setup(context):
    del context

    server_share = get_package_share_directory('revised_planning_server')
    description_file = _share_file(
        'simple_ur_cell_moveit_config', 'config/simple_ur_cell.urdf.xacro'
    )
    semantic_file = _share_file(
        'simple_ur_cell_moveit_config', 'config/simple_ur_cell.srdf'
    )
    initial_positions_file = os.path.join(
        server_share, 'config', 'initial_positions.yaml'
    )
    rviz_config = os.path.join(
        server_share, 'config', 'revised_planning_server.rviz'
    )

    robot_description_content = xacro.process_file(
        description_file,
        mappings={'initial_positions_file': initial_positions_file},
    ).toxml()
    robot_description_content = robot_description_content.replace(
        '<robot name="simple_ur_cell">',
        '<robot name="simple_ur_cell" '
        'xmlns:tesseract="https://github.com/tesseract-robotics/tesseract" '
        'tesseract:make_convex="true">',
        1,
    )
    robot_description = {
        'robot_description': ParameterValue(
            robot_description_content, value_type=str
        )
    }
    robot_description_semantic = {
        'robot_description_semantic': _load_semantic_description(semantic_file)
    }

    return [
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config],
            output='screen',
            parameters=[robot_description, robot_description_semantic],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=_launch_setup)])
