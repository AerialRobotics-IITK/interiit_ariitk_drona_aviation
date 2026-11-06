"""position_controller + stick_commander for ANY number of drones in the Magis Gazebo simulation.

Start the simulation first (make sim), then in a dev shell (make dev):
  ros2 launch dpos_to_rpty magis_sim.launch.py drones:=drone1,drone2,drone3

Each drone gets its own pair of nodes in its own namespace (/drone1/position_controller, ...).
Every pair reads the same shared YAML (config/magis_sim.yaml, relative topics, "{ns}" frames).
If <overrides_dir>/<drone>.yaml exists it is loaded after the shared file, so it only needs
the values that differ for that drone. No parameter values are set here.
"""
import os
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare


def _namespaced_copy(path, name):
    """Foxy can't match '/**/node' in params files: write a copy with '/<name>/' instead."""
    with open(path) as f:
        text = f.read()
    if '/**/' not in text:
        return path
    fd, out = tempfile.mkstemp(prefix=f'dpos_{name}_', suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        f.write(text.replace('/**/', f'/{name}/'))
    return out

def _drone_groups(context):
    names = [n.strip() for n in LaunchConfiguration('drones').perform(context).split(',')]
    names = [n for n in names if n]
    if not names:
        raise RuntimeError("drones:= is empty; give e.g. drones:=drone1,drone2")
    if len(set(names)) != len(names):
        raise RuntimeError(f"duplicate drone names in drones:={','.join(names)}")

    config = LaunchConfiguration('config').perform(context)
    overrides_dir = LaunchConfiguration('overrides_dir').perform(context)

    groups = []
    for name in names:
        params = [_namespaced_copy(config, name)]
        override = os.path.join(overrides_dir, f'{name}.yaml') if overrides_dir else ''
        if override and os.path.isfile(override):
            params.append(_namespaced_copy(override, name))
        groups.append(GroupAction([
            PushRosNamespace(name),
            Node(package='dpos_to_rpty', executable='position_controller_node',
                 name='position_controller', parameters=params, output='screen'),
            Node(package='dpos_to_rpty', executable='stick_commander_node',
                 name='stick_commander', parameters=params, output='screen'),
        ]))
    return groups


def generate_launch_description():
    share = FindPackageShare('dpos_to_rpty')
    return LaunchDescription([
        DeclareLaunchArgument(
            'drones', default_value='drone1',
            description='comma-separated drone namespaces, e.g. drone1,drone2,drone3'),
        DeclareLaunchArgument(
            'config',
            default_value=PathJoinSubstitution([share, 'config', 'magis_sim.yaml']),
            description='shared YAML with ALL parameters for both nodes (neither node has defaults)'),
        DeclareLaunchArgument(
            'overrides_dir',
            default_value=PathJoinSubstitution([share, 'config', 'drones']),
            description="folder of optional per-drone overrides named <drone>.yaml ('' = none)"),
        OpaqueFunction(function=_drone_groups),
    ])
