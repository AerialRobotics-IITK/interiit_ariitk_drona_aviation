// Everything that comes IN to the node: odometry, magisros state, the take-off hand-off and the
// operator commands (stdin console, /swarm/command, scripted steps).
#pragma once

#include <atomic>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <magisros_msgs/msg/state.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include "magis_swarm_control/ros/params.hpp"
#include "magis_swarm_control/utils/mission_types.hpp"
#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

struct ScriptedStep {  // mission.yaml, optional
  std::string line;           // e.g. "FORMATION 4 circle"
  OperatorCommandType type;   // decides which swarm state the step waits for
};

// Parses one operator line (case-insensitive words). Pure: no ROS. KILL's `target` is the drone NUMBER
// as written (-1 = all); the Subscriber maps it to a drone index. A bad line returns false and an error.
bool parseCommand(const std::string& line, double now, OperatorCommand& out, std::string& error);

class Subscriber {
 public:
  Subscriber(rclcpp::Node& node, const SwarmControlParams& params, const std::vector<DroneTopics>& topics);
  ~Subscriber();
  Subscriber(const Subscriber&) = delete;
  Subscriber& operator=(const Subscriber&) = delete;

  // One consistent copy of every drone. Sets odom_fresh; returns the take-off hand-off event once.
  SwarmSnapshot snapshot(double now);
  // Empties the command queue; also releases the next scripted step once the swarm `state` allows it
  // (the previous step is finished). At most one scripted step per call.
  std::vector<OperatorCommand> takeCommands(double now, SwarmState state);

 private:
  void onOdom(int index, const nav_msgs::msg::Odometry::SharedPtr msg);
  void onFcuState(int index, const magisros_msgs::msg::State::SharedPtr msg);
  void onHandoff(int index);
  void onCommandTopic(const std_msgs::msg::String::SharedPtr msg);
  void consoleLoop();
  void submitLine(const std::string& line, const char* source);
  double nowSeconds() const;

  rclcpp::Node& node_;
  double t_lost_ = 0.0;
  std::vector<int> drone_numbers_;  // name id of every drone index (swarm_id + id_offset)

  std::mutex mutex_;  // guards everything below
  std::vector<DroneState> cache_;
  std::vector<OperatorCommand> commands_;
  std::vector<ScriptedStep> script_;
  std::size_t script_next_ = 0;
  double script_arm_wait_ = 0.0;                    // s, scripted ARM waits this long after the first call
  double script_t0_ = -1.0;                         // time of the first takeCommands call
  bool script_check_ = false;                       // the step released last tick must have changed the state
  SwarmState script_from_ = SwarmState::INIT;       // swarm state when that step was released

  std::vector<rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr> odom_subs_;
  std::vector<rclcpp::Subscription<magisros_msgs::msg::State>::SharedPtr> state_subs_;
  std::vector<rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr> handoff_subs_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr command_sub_;

  std::atomic<bool> stop_{false};
  std::thread console_;
};

}  // namespace magis_swarm_control
