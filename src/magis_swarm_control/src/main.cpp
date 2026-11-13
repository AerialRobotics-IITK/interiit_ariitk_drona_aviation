// Entry point: one node controls the whole swarm. 2 executor threads: one for the timer, one for
// subscriptions and service replies.
#include <iostream>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "magis_swarm_control/ros/swarm_control_node.hpp"

// starts ROS, builds the one swarm node and spins it on 2 threads (the timer on one, subscriptions and service replies on the other)
// a missing or wrong parameter throws in the node constructor and is caught below: the node prints it and exits
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int status = 0;
  try {
    auto node = std::make_shared<magis_swarm_control::SwarmControlNode>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception& error) {
    // a missing / invalid parameter ends up here: the node refuses to start
    RCLCPP_FATAL(rclcpp::get_logger("swarm_control_node"), "refusing to start:\n%s", error.what());
    std::cerr << "swarm_control_node: refusing to start:\n" << error.what() << std::endl;
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
