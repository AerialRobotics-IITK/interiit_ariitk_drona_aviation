// Entry points of the three ROS programs of magis_fusion. One source, three executables (CMake defines MAGIS_PROGRAM):
//   ekf2_node      the filter (ros/ekf2_node)
//   tof_sim_node   simulated VL53L1X from Gazebo truth (ros/tof_sim_node)
//   ekf2_recorder  CSV recordings for analysis / replay (ros/recorder_node)
// A missing or wrong parameter throws in the node constructor and is caught here: the node prints every problem and
// exits with status 1 (it refuses to start, as magis_swarm_control does).
#include <iostream>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "magis_fusion/ros/ekf2_node.hpp"
#include "magis_fusion/ros/recorder_node.hpp"
#include "magis_fusion/ros/tof_sim_node.hpp"

#ifndef MAGIS_PROGRAM
#error "MAGIS_PROGRAM must be defined (CMakeLists.txt)"
#endif
#define MAGIS_STR2(x) #x
#define MAGIS_STR(x) MAGIS_STR2(x)

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int status = 0;
  try {
    rclcpp::Node::SharedPtr node = std::make_shared<magis_fusion::MAGIS_PROGRAM>();
    rclcpp::spin(node);  // single-threaded: callbacks never run concurrently, no locks needed
  } catch (const std::exception& error) {
    RCLCPP_FATAL(rclcpp::get_logger(MAGIS_STR(MAGIS_PROGRAM)), "refusing to start:\n%s", error.what());
    std::cerr << MAGIS_STR(MAGIS_PROGRAM) << ": refusing to start:\n" << error.what() << std::endl;
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
