"""Preview SH5 bringdown, or park and shut down with execute:=true."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def start_bringdown(context):
    execute = LaunchConfiguration('execute').perform(context).lower()
    command = ['ros2', 'run', 'ffw_bringup', 'bringdown']
    if execute == 'true':
        command.append('--execute')
    return [ExecuteProcess(cmd=command, output='screen')]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('execute', default_value='false', choices=['true', 'false'],
                              description='Park robot and disable hardware when true'),
        OpaqueFunction(function=start_bringdown),
    ])
