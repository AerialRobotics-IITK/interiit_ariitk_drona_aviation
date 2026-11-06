from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'config',
            default_value=PathJoinSubstitution(
                [FindPackageShare('dpos_to_rpty'), 'config', 'position_controller.yaml']),
            description='YAML with ALL controller parameters (the node has no defaults)'),
        DeclareLaunchArgument('namespace', default_value=''),
        Node(package='dpos_to_rpty', executable='position_controller_node',
             name='position_controller', namespace=LaunchConfiguration('namespace'),
             parameters=[LaunchConfiguration('config')], output='screen'),
    ])
