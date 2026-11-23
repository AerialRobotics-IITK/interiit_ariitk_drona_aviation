// RecorderNode: writes everything needed to grade and REPLAY the estimators into CSV files (io/recording.hpp), one per
// drone and stream, column 0 = arrival time at this node. C++ because a Python recorder for 4 drones (~3000 msg/s)
// fell up to 0.8 s behind under the load of Gazebo + camera rendering; the launch file still starts one per drone.
// Files are flushed every recorder.flush_period seconds, so a killed run keeps its data.
#pragma once

#include <map>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <magisros_msgs/msg/altitude.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/range.hpp>

#include "magis_fusion/io/recording.hpp"

namespace magis_fusion {

class RecorderNode : public rclcpp::Node {
 public:
  RecorderNode();
  ~RecorderNode() override;

 private:
  CsvWriter& writer(int drone, const std::string& label, const std::vector<std::string>& columns);
  double arrival() { return now().seconds(); }
  void flushAll();

  RecorderParams p_;
  std::map<std::string, std::unique_ptr<CsvWriter>> writers_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  rclcpp::TimerBase::SharedPtr flush_timer_;
};

}  // namespace magis_fusion
