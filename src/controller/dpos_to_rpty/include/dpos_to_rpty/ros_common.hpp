// ROS 2 helpers shared by every node in this package: required-parameter loading,
// QoS from strings, message <-> Eigen conversion and per-namespace frame names.
// Keeping them in one place means a new node (or a new drone type) reuses the same rules.
#pragma once

#include <Eigen/Dense>

#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

#include "dpos_to_rpty/position_controller.hpp"   // kEpsilon
#include "geometry_msgs/msg/quaternion.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include <rclcpp/expand_topic_or_service_name.hpp>

namespace drone::ros
{

template<typename T>
Eigen::Vector3d to_eigen(const T & v) {return Eigen::Vector3d(v.x, v.y, v.z);}

// OK TO HARDCODE: ROS stores quaternions as (x, y, z, w); Eigen's constructor takes (w, x, y, z).
inline Eigen::Matrix3d to_rotation(const geometry_msgs::msg::Quaternion & q)
{
  Eigen::Quaterniond e(q.w, q.x, q.y, q.z);
  if (!e.coeffs().allFinite() || e.norm() < control::kEpsilon) {
    throw std::invalid_argument("zero-length or non-finite quaternion");
  }
  e.normalize();
  return e.toRotationMatrix();
}

inline geometry_msgs::msg::Quaternion to_msg(const Eigen::Matrix3d & R)
{
  Eigen::Quaterniond e(R);
  e.normalize();
  geometry_msgs::msg::Quaternion q;
  q.x = e.x();
  q.y = e.y();
  q.z = e.z();
  q.w = e.w();
  return q;
}

inline double yaw_of(const Eigen::Matrix3d & R) {return std::atan2(R(1, 0), R(0, 0));}

inline rclcpp::QoS make_qos(const std::string & reliability, int64_t depth, const std::string & name)
{
  if (depth < 1) {throw std::invalid_argument(name + "_depth must be >= 1");}
  rclcpp::QoS qos{rclcpp::KeepLast(static_cast<size_t>(depth))};
  if (reliability == "reliable") {
    qos.reliable();
  } else if (reliability == "best_effort") {
    qos.best_effort();
  } else {
    throw std::invalid_argument(name + "_reliability must be 'reliable' or 'best_effort'");
  }
  return qos;
}

// Frame ids may contain "{ns}", replaced by the node's namespace without the leading '/'.
// One YAML then serves every drone: "{ns}/base_link" -> "drone1/base_link" under /drone1,
// and plain "base_link" when the node runs in the root namespace.
inline std::string resolve_frame(const std::string & frame, const rclcpp::Node & node)
{
  std::string ns = node.get_namespace();
  while (!ns.empty() && ns.front() == '/') {ns.erase(0, 1);}
  std::string out = frame;
  const std::string key = "{ns}";
  for (auto pos = out.find(key); pos != std::string::npos; pos = out.find(key, pos)) {
    out.replace(pos, key.size(), ns);
    pos += ns.size();
  }
  while (!out.empty() && out.front() == '/') {out.erase(0, 1);}   // empty ns: "/base_link"
  if (out.empty()) {throw std::invalid_argument("frame '" + frame + "' resolves to an empty id");}
  return out;
}

// Galactic+ refuses to declare a parameter without a default unless dynamic_typing is set;
// Foxy has no such field. Set it only where it exists so one source builds on both.
template<typename D>
auto allow_unset_default(D & d, int) -> decltype(d.dynamic_typing = true, void())
{
  d.dynamic_typing = true;
}
template<typename D>
void allow_unset_default(D &, long) {}

// Required parameters: declared without a default, so a missing YAML line stops the node.
class Params
{
public:
  explicit Params(rclcpp::Node & node)
  : node_(node) {}

  template<typename T>
  T require(const std::string & name, const std::string & description)
  {
    rcl_interfaces::msg::ParameterDescriptor d;
    d.description = description;
    allow_unset_default(d, 0);   // the type is still checked by get_value<T>() below
    try {
      node_.declare_parameter(name, rclcpp::ParameterValue{}, d);  // no default value
      return node_.get_parameter(name).get_value<T>();
    } catch (const std::exception & e) {
      throw std::runtime_error(
              "required parameter '" + name + "' (" + description +
              ") is missing or has the wrong type: " + e.what());
    }
  }

  double require_positive(const std::string & name, const std::string & description)
  {
    const double v = require<double>(name, description);
    if (!std::isfinite(v) || v <= 0.0) {throw std::invalid_argument(name + " must be > 0");}
    return v;
  }

  Eigen::Vector3d require_vec3(const std::string & name, const std::string & description)
  {
    const auto v = require<std::vector<double>>(name, description);
    if (v.size() != 3) {throw std::invalid_argument(name + " must have exactly 3 values [x, y, z]");}
    return Eigen::Vector3d(v[0], v[1], v[2]);
  }

  std::string require_frame(const std::string & name, const std::string & description)
  {
    return resolve_frame(require<std::string>(name, description), node_);
  }

private:
  rclcpp::Node & node_;
};

}  // namespace drone::ros
