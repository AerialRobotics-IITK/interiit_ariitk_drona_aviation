"""One magisros node.

  ros2 launch magisros magisros.launch.py                                # SITL instance 0
  ros2 launch magisros magisros.launch.py fcu_url:=tcp://192.168.4.1:23  # real Pluto over WiFi
  ros2 launch magisros magisros.launch.py namespace:=drone2 fcu_url:=tcp://127.0.0.1:5771
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("fcu_url", default_value="tcp://127.0.0.1:5761"),
        DeclareLaunchArgument("namespace", default_value=""),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        Node(package="magisros", executable="magisros_node", name="magisros",
             namespace=LaunchConfiguration("namespace"), output="screen",
             parameters=[{"fcu_url": LaunchConfiguration("fcu_url"),
                          "use_sim_time": LaunchConfiguration("use_sim_time")}]),
    ])
