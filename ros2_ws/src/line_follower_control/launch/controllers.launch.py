from launch import LaunchDescription
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    controllers_file = PathJoinSubstitution([
        FindPackageShare('line_follower_control'),
        'config',
        'controllers.yaml',
    ])

    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '30',
        ],
        output='screen',
    )

    diff_drive_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'diff_drive_controller',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '30',
            '--param-file', controllers_file,
        ],
        output='screen',
    )

    def after_broadcaster(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            raise RuntimeError(f'joint_state_broadcaster: код {event.returncode}')
        return [diff_drive_controller]

    def after_drive(event, context):
        if event.returncode != 0 and not context.is_shutdown:
            raise RuntimeError(f'diff_drive_controller: код {event.returncode}')

    return LaunchDescription([
        RegisterEventHandler(OnProcessExit(
            target_action=joint_state_broadcaster,
            on_exit=after_broadcaster,
        )),
        RegisterEventHandler(OnProcessExit(
            target_action=diff_drive_controller,
            on_exit=after_drive,
        )),
        joint_state_broadcaster,
    ])
