from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    world = LaunchConfiguration('world')
    spawn_y = LaunchConfiguration('spawn_y')
    headless = LaunchConfiguration('headless')

    robot_description = ParameterValue(
        Command([
            PathJoinSubstitution([FindExecutable(name='xacro')]), ' ',
            PathJoinSubstitution([
                FindPackageShare('line_follower_description'),
                'urdf',
                'line_bot.urdf.xacro',
            ]),
        ]),
        value_type=str,
    )

    gz_sim = [
        PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])
    ]

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
    )

    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'line_bot',
            '-x', '0.0',
            '-y', spawn_y,
            '-z', '0.0',
            '-allow_renaming', 'true',
        ],
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_bridge',
        output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/camera@sensor_msgs/msg/Image[gz.msgs.Image',
            '/truth@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        ],
    )

    controllers = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('line_follower_control'),
            'launch',
            'controllers.launch.py',
        ]))
    )

    line_follower = Node(
        package='line_follower',
        executable='line_follower.py',
        name='line_follower',
        output='screen',
        parameters=[
            PathJoinSubstitution([
                FindPackageShare('line_follower'), 'config', 'line_follower.yaml'
            ]),
            {'use_sim_time': True},
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value=PathJoinSubstitution([
                FindPackageShare('line_follower_sim'), 'worlds', 'track.sdf'
            ]),
            description='SDF-мир с трассой',
        ),
        DeclareLaunchArgument(
            'spawn_y',
            default_value='0.0',
            description='Начальное смещение робота вдоль оси Y, м',
        ),
        DeclareLaunchArgument(
            'headless',
            default_value='true',
            description='Запустить Gazebo без окна (false — с окном)',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_sim),
            launch_arguments=[('gz_args', [' -r -v 1 -s --headless-rendering ', world])],
            condition=IfCondition(headless),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz_sim),
            launch_arguments=[('gz_args', [' -r -v 1 ', world])],
            condition=UnlessCondition(headless),
        ),
        robot_state_publisher,
        bridge,
        spawn_entity,
        line_follower,
        RegisterEventHandler(
            OnProcessExit(
                target_action=spawn_entity,
                on_exit=[controllers],
            )
        ),
    ])
