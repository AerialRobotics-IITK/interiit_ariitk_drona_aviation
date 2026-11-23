// ToFSimNode: a simulated downward VL53L1X from Gazebo truth, until the SITL firmware sends the real one
// (the MagisV2 firmware has the driver, but LASER_TOF_L1x is compiled out and no MSP message carries the range).
//
//   /droneK/gz/odom  ->  /droneK/magisros/tof  (sensor_msgs/Range, tof_sim.rate Hz)
//
// range = (z + (R mount)_z - z_floor) / (R e_z)_z, i.e. the distance along the tilted body axis, taken tof_sim.delay
// seconds in the past (33 ms timing budget + link) with Gaussian noise. Stamped at publication ("arrival"), like
// magisros, so the filter's tof.delay applies. Outside [min_range, max_range] the range is +inf (no reading).
#pragma once

#include <deque>
#include <map>
#include <random>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/range.hpp>

#include "magis_fusion/utils/types.hpp"

namespace magis_fusion {

class ToFSimNode : public rclcpp::Node {
 public:
  ToFSimNode();

 private:
  struct Truth {
    double t, z, cos_tilt, mount_z;
  };
  void onTruth(int id, const nav_msgs::msg::Odometry::SharedPtr m);
  void tick();

  ToFSimParams p_;
  std::map<int, std::deque<Truth>> history_;
  std::map<int, rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr> pubs_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::mt19937 rng_{7};
};

}  // namespace magis_fusion
