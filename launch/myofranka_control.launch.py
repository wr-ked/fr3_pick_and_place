from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    robot_ip = LaunchConfiguration('robot_ip')
    cycle_enabled = LaunchConfiguration('cycle_enabled')
    motion_allowed = LaunchConfiguration('permitir_movimiento')
    scene_verified = LaunchConfiguration('mapa_verificado')
    gripper_allowed = LaunchConfiguration('habilitar_pinza')
    params_file = LaunchConfiguration('params_file')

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
            'robot_ip': robot_ip,
            'robot_type': 'fr3',
            'use_fake_hardware': 'false',
            'load_gripper': 'true',
            'use_rviz': 'true',
        }.items(),
    )

    sequence = IncludeLaunchDescription(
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
            'params_file': params_file,
            'enabled': cycle_enabled,
            'robot_ip': robot_ip,
            'load_gripper': 'true',
            'use_fake_hardware': 'false',
            'fake_sensor_commands': 'false',
        }.items(),
    )

    emg_gate = Node(
        package='fr3_pick_and_place',
        executable='myofranka_receptor_fr3.py',
        name='myofranka_cycle_gate',
        output='screen',
        parameters=[
            {
                'permitir_movimiento': ParameterValue(
                    motion_allowed, value_type=bool
                ),
                'mapa_verificado': ParameterValue(
                    scene_verified, value_type=bool
                ),
                'habilitar_pinza': ParameterValue(
                    gripper_allowed, value_type=bool
                ),
            }
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'robot_ip',
                description='Robot FCI IP supplied by the site operator.',
            ),
            DeclareLaunchArgument(
                'cycle_enabled',
                default_value='false',
                description='Allow the sequence service to execute a cycle.',
            ),
            DeclareLaunchArgument(
                'permitir_movimiento',
                default_value='false',
                description='Allow the EMG gate to request physical motion.',
            ),
            DeclareLaunchArgument(
                'mapa_verificado',
                default_value='false',
                description='Operator assertion that the real collision scene was checked.',
            ),
            DeclareLaunchArgument(
                'habilitar_pinza',
                default_value='false',
                description='Allow arming the cycle including gripper actions.',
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
                description='Validated pick-and-place poses and gripper settings.',
            ),
            moveit,
            sequence,
            emg_gate,
        ]
    )
