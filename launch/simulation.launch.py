from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sequence_enabled = LaunchConfiguration('run_sequence')
    use_rviz = LaunchConfiguration('use_rviz')
    simulation_params = LaunchConfiguration('simulation_params_file')
    sequence_params = LaunchConfiguration('sequence_params_file')

    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare('franka_fr3_moveit_config'),
                    'launch',
                    'moveit.launch.py',
                ]
            )
        ),
        launch_arguments={
            'robot_ip': 'dont-care',
            'robot_type': 'fr3',
            'load_gripper': 'true',
            'use_fake_hardware': 'true',
            'fake_sensor_commands': 'true',
            'ros2_controllers_file': PathJoinSubstitution(
                [
                    FindPackageShare('fr3_pick_and_place'),
                    'config',
                    'fr3_simulation_ros_controllers.yaml',
                ]
            ),
            'use_rviz': use_rviz,
        }.items(),
    )

    setup = Node(
        package='fr3_pick_and_place',
        executable='simulation_setup.py',
        output='screen',
        parameters=[simulation_params],
    )
    simulated_gripper = Node(
        package='fr3_pick_and_place',
        executable='simulated_gripper.py',
        output='screen',
        parameters=[simulation_params],
    )
    pick_and_place = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare('fr3_pick_and_place'),
                    'launch',
                    'pick_and_place.launch.py',
                ]
            )
        ),
        launch_arguments={
            'params_file': sequence_params,
            'enabled': 'true',
            'robot_ip': 'dont-care',
            'load_gripper': 'true',
            'use_fake_hardware': 'true',
            'fake_sensor_commands': 'true',
        }.items(),
        condition=IfCondition(sequence_enabled),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'use_rviz',
                default_value='true',
                description='Launch MoveIt RViz for inspecting the planning scene.',
            ),
            DeclareLaunchArgument(
                'run_sequence',
                default_value='false',
                description='Enable the cycle service; request a cycle separately after inspection.',
            ),
            DeclareLaunchArgument(
                'simulation_params_file',
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare('fr3_pick_and_place'),
                        'config',
                        'simulation.yaml',
                    ]
                ),
                description='Object dimensions and pose for the MoveIt planning scene.',
            ),
            DeclareLaunchArgument(
                'sequence_params_file',
                default_value=PathJoinSubstitution(
                    [
                        FindPackageShare('fr3_pick_and_place'),
                        'config',
                        'pick_and_place.yaml',
                    ]
                ),
                description='Pick-and-place joint targets and gripper settings.',
            ),
            moveit,
            setup,
            simulated_gripper,
            pick_and_place,
        ]
    )
