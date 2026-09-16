import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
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
    server_share = get_package_share_directory('revised_planning_server')
    description_file = _share_file(
        'simple_ur_cell_moveit_config', 'config/simple_ur_cell.urdf.xacro'
    )
    controllers_file = _share_file(
        'simple_ur_cell_moveit_config', 'config/ros2_controllers.yaml'
    )
    initial_positions_file = os.path.join(
        server_share, 'config', 'initial_positions.yaml'
    )
    semantic_file = _share_file(
        'simple_ur_cell_moveit_config', 'config/simple_ur_cell.srdf'
    )
    task_composer_config = _share_file(
        'tesseract_planning', 'task_composer/config/task_composer_plugins.yaml'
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

    start_control = IfCondition(LaunchConfiguration('start_control'))

    return [
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[robot_description],
        ),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            output='screen',
            condition=start_control,
            parameters=[robot_description, controllers_file],
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'joint_state_broadcaster',
                '--controller-manager',
                '/controller_manager',
            ],
            condition=start_control,
            output='screen',
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'ur_arm_controller',
                '--controller-manager',
                '/controller_manager',
            ],
            condition=start_control,
            output='screen',
        ),
        Node(
            package='revised_planning_server',
            executable='revised_planning_server_node',
            name='tesseract_planning_server',
            output='screen',
            parameters=[
                robot_description,
                robot_description_semantic,
                {
                    'monitor_namespace': 'revised_planning_server',
                    'publish_environment': LaunchConfiguration(
                        'publish_environment'
                    ),
                    'cache_size': 5,
                    'cache_refresh_rate': 0.1,
                    'task_composer_config': task_composer_config,
                },
            ],
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument('start_control', default_value='true'),
            DeclareLaunchArgument('publish_environment', default_value='false'),
            OpaqueFunction(function=_launch_setup),
        ]
    )
