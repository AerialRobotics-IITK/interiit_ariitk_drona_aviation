"""One magisros node.

  ros2 launch magisros magisros.launch.py                                # SITL instance 0
  ros2 launch magisros magisros.launch.py fcu_url:=tcp://192.168.4.1:23  # real Pluto over WiFi
  ros2 launch magisros magisros.launch.py namespace:=drone2 fcu_url:=tcp://127.0.0.1:5771
  ros2 launch magisros magisros.launch.py namespace:=drone1 default_takeoff_altitude:=1.5 arm_timeout:=3.0

Arm / take-off / land parameters (all optional; the defaults are the safe ones):
  allow_msg_arming          false  true: drone_command rc_aux4 1500 can arm again (escape hatch)
  default_takeoff_altitude  1.0    m, used by drone_command command_type 1
  takeoff_alt_min / _max    0.2 / 2.5   m, limits of the take_off request
  arm_timeout               2.0    s the arm service waits for the FCU to confirm
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("fcu_url", default_value="tcp://127.0.0.1:5761"),
        DeclareLaunchArgument("namespace", default_value=""),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("allow_msg_arming", default_value="false"),
        DeclareLaunchArgument("default_takeoff_altitude", default_value="1.0"),
        DeclareLaunchArgument("takeoff_alt_min", default_value="0.2"),
        DeclareLaunchArgument("takeoff_alt_max", default_value="2.5"),
        DeclareLaunchArgument("arm_timeout", default_value="2.0"),
        Node(package="magisros", executable="magisros_node", name="magisros",
             namespace=LaunchConfiguration("namespace"), output="screen",
             parameters=[{"fcu_url": LaunchConfiguration("fcu_url"),
                          "use_sim_time": LaunchConfiguration("use_sim_time"),
                          "allow_msg_arming": ParameterValue(LaunchConfiguration("allow_msg_arming"), value_type=bool),
                          "default_takeoff_altitude": ParameterValue(LaunchConfiguration("default_takeoff_altitude"), value_type=float),
                          "takeoff_alt_min": ParameterValue(LaunchConfiguration("takeoff_alt_min"), value_type=float),
                          "takeoff_alt_max": ParameterValue(LaunchConfiguration("takeoff_alt_max"), value_type=float),
                          "arm_timeout": ParameterValue(LaunchConfiguration("arm_timeout"), value_type=float)}]),
    ])
