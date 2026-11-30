import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
import yaml


def generate_launch_description():
    params_file = LaunchConfiguration('params_file')
    enabled = LaunchConfiguration('enabled')
    robot_ip = LaunchConfiguration('robot_ip')
    load_gripper = LaunchConfiguration('load_gripper')
    use_fake_hardware = LaunchConfiguration('use_fake_hardware')
    fake_sensor_commands = LaunchConfiguration('fake_sensor_commands')

    franka_description_share = get_package_share_directory('franka_description')
    franka_bringup_share = get_package_share_directory('franka_bringup')
    franka_moveit_share = get_package_share_directory('franka_fr3_moveit_config')
    robot_description = {
        'robot_description': ParameterValue(
            Command(
                [
                    'xacro ',
                    os.path.join(franka_bringup_share, 'urdf', 'franka_arm.urdf.xacro'),
                    ' hand:=',
                    load_gripper,
                    ' robot_type:=fr3 robot_ip:=',
                    robot_ip,
                    ' ee_id:=franka_hand use_fake_hardware:=',
                    use_fake_hardware,
                    ' fake_sensor_commands:=',
                    fake_sensor_commands,
                ]
            ),
            value_type=str,
        )
    }
    robot_description_semantic = {
        'robot_description_semantic': ParameterValue(
            Command(
                [
                    'xacro ',
                    os.path.join(
                        franka_description_share, 'robots', 'fr3', 'fr3.srdf.xacro'
                    ),
                    ' hand:=',
                    load_gripper,
                    ' ee_id:=franka_hand',
                ]
            ),
            value_type=str,
        )
    }
    with open(
        os.path.join(franka_moveit_share, 'config', 'kinematics.yaml'),
        encoding='utf-8',
    ) as kinematics_file:
        robot_description_kinematics = {
            'robot_description_kinematics': yaml.safe_load(kinematics_file)
        }

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'robot_ip',
                default_value='dont-care',
                description='Robot IP passed to the FR3 robot description xacro.',
            ),
            DeclareLaunchArgument(
                'load_gripper',
                default_value='true',
                description='Whether the FR3 robot description includes the gripper.',
            ),
            DeclareLaunchArgument(
                'use_fake_hardware',
                default_value='false',
                description='Use the fake-hardware FR3 robot description.',
            ),
            DeclareLaunchArgument(
                'fake_sensor_commands',
                default_value='false',
                description='Enable fake sensor commands in the robot description.',
            ),
            DeclareLaunchArgument(
                'params_file',
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare('fr3_pick_and_place'),
                        'config',
                        'pick_and_place.yaml',
                    ]
                ),
                description='Path to the pick-and-place node parameters.',
            ),
            DeclareLaunchArgument(
                'enabled',
                default_value='false',
                description='Enable the start-cycle service after validating the configuration.',
            ),
            Node(
                package='fr3_pick_and_place',
                executable='pick_and_place_node',
                name='pick_and_place',
                output='screen',
                parameters=[
                    params_file,
                    {'enabled': ParameterValue(enabled, value_type=bool)},
                    robot_description,
                    robot_description_semantic,
                    robot_description_kinematics,
                ],
            ),
        ]
    )
