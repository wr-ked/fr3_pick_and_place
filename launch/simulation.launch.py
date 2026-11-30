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
    gz_args = LaunchConfiguration('gz_args')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare('franka_gazebo_bringup'),
                    'launch',
                    'gazebo_franka_arm_example_controller.launch.py',
                ]
            )
        ),
        launch_arguments={
            'robot_type': 'fr3',
            'load_gripper': 'true',
            'franka_hand': 'franka_hand',
            'controller': 'fr3_arm_controller',
            'rviz': 'false',
            'enable_pick_and_place': 'true',
            'gz_args': gz_args,
        }.items(),
    )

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
            'robot_ip': 'gazebo',
            'robot_type': 'fr3',
            'load_gripper': 'true',
            'use_fake_hardware': 'true',
            'fake_sensor_commands': 'true',
            'use_gazebo': 'true',
            'use_rviz': use_rviz,
        }.items(),
    )

    gripper_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'fr3_gripper_controller',
            '--controller-manager-timeout',
            '60',
        ],
        output='screen',
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/pick_object/attach@std_msgs/msg/Empty]gz.msgs.Empty',
            '/pick_object/detach@std_msgs/msg/Empty]gz.msgs.Empty',
        ],
        output='screen',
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
            'robot_ip': 'gazebo',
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
                'gz_args',
                default_value='-r empty.sdf',
                description='Gazebo Sim arguments; use "-s -r empty.sdf" for headless mode.',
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
                description='Object dimensions, mass, and pose for Gazebo and MoveIt.',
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
            gazebo,
            moveit,
            gripper_controller,
            bridge,
            setup,
            simulated_gripper,
            pick_and_place,
        ]
    )
