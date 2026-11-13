// ros/params: everything read or worked out once at start: parameters and topic / service names.
//
// loadAll() has NO defaults: every value comes from config/*.yaml (merged by the launch file). A key
// that is missing, or has the wrong type, makes it throw ONE std::runtime_error listing all of them,
// so the node refuses to start. Topic names live here (not in the node header) so that subscriber and
// publisher can include DroneTopics without an include loop.
#pragma once

#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

struct DroneTopics {
  std::string name;             // "drone1"
  std::string odom;             // /drone1/odom
  std::string fcu_state;        // /drone1/magisros/state
  std::string takeoff_handoff;  // /drone1/cmd_pos
  std::string rpty;             // /drone1/rpty
  std::string srv_arm;          // /drone1/arm
  std::string srv_take_off;     // /drone1/take_off
  std::string srv_land;         // /drone1/land
  std::string srv_set_mode;     // /drone1/magisros/set_mode
  std::string tracking;         // /drone1/controller/tracking
};

// Reads every parameter of the five YAMLs into the parameter structs, declares them on the node and
// runs validate(). Throws std::runtime_error (one message, one problem per line) on any problem.
SwarmControlParams loadAll(rclcpp::Node& node);

// "drone<K>" with K = swarm_ids[index] + id_offset.
std::string formatDroneName(const SwarmParams& swarm, int index);

// One DroneTopics per drone, namespace from namespace_format ("/drone%d").
std::vector<DroneTopics> resolveTopics(const SwarmParams& swarm);

}  // namespace magis_swarm_control
