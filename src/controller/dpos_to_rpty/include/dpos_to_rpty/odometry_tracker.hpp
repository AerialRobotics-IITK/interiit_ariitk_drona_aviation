// Turns nav_msgs/Odometry (plus, optionally, an acceleration topic) into a control::State:
// world-frame position, velocity, attitude and acceleration.
//
// Acceleration sources (odom.accel_source):
//   none            acceleration stays zero (only allowed with gains.ka = 0)
//   odom_derivative differentiate odometry velocity by header stamp, then low-pass
//                   (nav_msgs/Odometry has no acceleration field)
//   topic           geometry_msgs/AccelWithCovarianceStamped from an estimator, e.g.
//                   robot_localization's accel/filtered. Must be KINEMATIC acceleration
//                   (gravity removed), in the body or the world frame.
//
// The conversion happens once per odometry message, in the callback, so the control timer
// only copies a ready State. Single-threaded executor assumed (same as the nodes).
#pragma once

#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

#include "dpos_to_rpty/ros_common.hpp"
#include "dpos_to_rpty/position_controller.hpp"
#include "dpos_to_rpty/acceleration_estimator.hpp"
#include "geometry_msgs/msg/accel_with_covariance_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

namespace drone::ros
{

enum class AccelSource {kNone, kOdomDerivative, kTopic};

inline AccelSource parse_accel_source(const std::string & s)
{
  if (s == "none") {return AccelSource::kNone;}
  if (s == "odom_derivative") {return AccelSource::kOdomDerivative;}
  if (s == "topic") {return AccelSource::kTopic;}
  throw std::invalid_argument("odom.accel_source must be 'none', 'odom_derivative' or 'topic'");
}

struct OdometryTrackerConfig
{
  std::string world_frame;
  std::string body_frame;
  bool twist_in_body_frame;
  AccelSource accel_source;
  control::AccelEstimatorConfig accel_estimator;   // used by odom_derivative
  bool accel_in_body_frame;                        // used by topic
  std::string topic_odom;
  std::string topic_accel;                         // used by topic
};

class OdometryTracker
{
public:
  OdometryTracker(rclcpp::Node & node, const OdometryTrackerConfig & cfg, const rclcpp::QoS & qos)
  : cfg_(cfg), logger_(node.get_logger()), clock_(node.get_clock()),
    differentiator_(cfg.accel_estimator)
  {
    odom_sub_ = node.create_subscription<nav_msgs::msg::Odometry>(
      cfg_.topic_odom, qos,
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {on_odom(*m);});
    if (cfg_.accel_source == AccelSource::kTopic) {
      accel_sub_ = node.create_subscription<geometry_msgs::msg::AccelWithCovarianceStamped>(
        cfg_.topic_accel, qos,
        [this](geometry_msgs::msg::AccelWithCovarianceStamped::ConstSharedPtr m) {on_accel(*m);});
    }
  }

  // Latest state if every input it needs is fresh; otherwise nullopt and `why` says what's missing.
  std::optional<control::State> latest(
    const rclcpp::Time & now, double timeout_s, std::string & why) const
  {
    if (!state_) {
      why = "waiting for odometry";
      return std::nullopt;
    }
    const double age = (now - stamp_).seconds();
    if (age > timeout_s) {
      why = "odometry stale (" + std::to_string(age) + " s)";
      return std::nullopt;
    }
    control::State s = *state_;
    switch (cfg_.accel_source) {
      case AccelSource::kNone:
        s.acceleration.setZero();
        break;
      case AccelSource::kOdomDerivative:
        if (!differentiator_.valid()) {
          why = "acceleration estimate not ready (needs two odometry messages)";
          return std::nullopt;
        }
        s.acceleration = differentiator_.acceleration();
        break;
      case AccelSource::kTopic: {
          if (!accel_) {
            why = "waiting for acceleration on '" + cfg_.topic_accel + "'";
            return std::nullopt;
          }
          const double a_age = (now - accel_stamp_).seconds();
          if (a_age > timeout_s) {
            why = "acceleration stale (" + std::to_string(a_age) + " s)";
            return std::nullopt;
          }
          s.acceleration = cfg_.accel_in_body_frame ? Eigen::Vector3d(s.attitude * *accel_) : *accel_;
          break;
        }
    }
    return s;
  }

  const OdometryTrackerConfig & config() const {return cfg_;}

private:
  void on_odom(const nav_msgs::msg::Odometry & m)
  {
    if (m.header.frame_id != cfg_.world_frame || m.child_frame_id != cfg_.body_frame) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 2000, "ignoring odometry '%s'->'%s', expected '%s'->'%s'",
        m.header.frame_id.c_str(), m.child_frame_id.c_str(),
        cfg_.world_frame.c_str(), cfg_.body_frame.c_str());
      return;
    }
    control::State s;
    try {
      s.attitude = to_rotation(m.pose.pose.orientation);
    } catch (const std::exception & e) {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000, "ignoring odometry: %s", e.what());
      return;
    }
    s.position = to_eigen(m.pose.pose.position);
    s.velocity = control::world_velocity(
      s.attitude, to_eigen(m.twist.twist.linear), cfg_.twist_in_body_frame);
    if (!s.position.allFinite() || !s.velocity.allFinite()) {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000, "ignoring non-finite odometry");
      return;
    }

    const rclcpp::Time stamp(m.header.stamp, clock_->get_clock_type());
    if (cfg_.accel_source == AccelSource::kOdomDerivative) {
      differentiator_.update(stamp.seconds(), s.velocity);
    }
    state_ = s;
    stamp_ = stamp;
  }

  void on_accel(const geometry_msgs::msg::AccelWithCovarianceStamped & m)
  {
    const std::string & expected = cfg_.accel_in_body_frame ? cfg_.body_frame : cfg_.world_frame;
    if (m.header.frame_id != expected) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 2000, "ignoring acceleration in '%s', expected '%s'",
        m.header.frame_id.c_str(), expected.c_str());
      return;
    }
    const Eigen::Vector3d a = to_eigen(m.accel.accel.linear);
    if (!a.allFinite()) {return;}
    accel_ = a;
    accel_stamp_ = rclcpp::Time(m.header.stamp, clock_->get_clock_type());
  }

  OdometryTrackerConfig cfg_;
  rclcpp::Logger logger_;
  rclcpp::Clock::SharedPtr clock_;
  control::VelocityDifferentiator differentiator_;

  std::optional<control::State> state_;
  rclcpp::Time stamp_;
  std::optional<Eigen::Vector3d> accel_;
  rclcpp::Time accel_stamp_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::AccelWithCovarianceStamped>::SharedPtr accel_sub_;
};

}  // namespace drone::ros
