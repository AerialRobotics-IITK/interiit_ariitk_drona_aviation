// ros/params: the ROS side of parameter loading.
//
// The launch file merges config/*.yaml (and the mode's section of modes.yaml) into ONE flat parameter dict for each
// node (as magis_swarm_control does, because Foxy drops a wildcard YAML when a dict is passed too). Here those
// overrides become FlatParams for utils/param_reader, which has NO defaults and throws one error listing every
// missing / unknown / wrongly typed key; afterwards every key that was read is declared on the node (visible in
// `ros2 param list`).
#pragma once

#include <rclcpp/rclcpp.hpp>

#include "magis_fusion/utils/param_reader.hpp"

namespace magis_fusion {

// every parameter override of the node, as FlatParams
FlatParams flatParamsFromNode(rclcpp::Node& node);

// declares every key the reader used (after a successful finish())
void declareUsed(rclcpp::Node& node, const ParamReader& reader);

// "/drone{k}/ekf2/{mode}/odom" -> "/drone1/ekf2/px4/odom"  (also {c} for camera indices)
std::string formatTopic(std::string pattern, int k, const std::string& mode = "", int c = -1);

}  // namespace magis_fusion
