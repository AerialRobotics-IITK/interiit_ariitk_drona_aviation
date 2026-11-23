#include "magis_fusion/ros/tof_sim_node.hpp"

#include <cmath>
#include <limits>

#include "magis_fusion/ros/params.hpp"

namespace magis_fusion {

ToFSimNode::ToFSimNode() : rclcpp::Node("tof_sim_node") {
  ParamReader reader(flatParamsFromNode(*this));
  p_ = readToFSimParams(reader);
  reader.finish({"tof_sim"});
  declareUsed(*this, reader);
  for (int id : p_.drones) {
    pubs_[id] = create_publisher<sensor_msgs::msg::Range>(formatTopic(p_.out_topic, id), 10);
    subs_.push_back(create_subscription<nav_msgs::msg::Odometry>(
        formatTopic(p_.truth_topic, id), rclcpp::QoS(rclcpp::KeepLast(20)).best_effort(),
        [this, id](nav_msgs::msg::Odometry::SharedPtr m) { onTruth(id, m); }));
  }
  timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / p_.rate), [this]() { tick(); });
  RCLCPP_INFO(get_logger(), "simulated VL53L1X: %.0f Hz, %.0f ms delay, %.1f mm noise", p_.rate, p_.delay * 1e3,
              p_.noise * 1e3);
}

void ToFSimNode::onTruth(int id, const nav_msgs::msg::Odometry::SharedPtr m) {
  const double t = m->header.stamp.sec + m->header.stamp.nanosec * 1e-9;
  const auto& o = m->pose.pose.orientation;
  const Mat3 R = Quat(o.w, o.x, o.y, o.z).normalized().toRotationMatrix();
  std::deque<Truth>& h = history_[id];
  if (!h.empty() && t <= h.back().t) {
    if (t < h.back().t - 1.0) h.clear();  // the sim was restarted
    else return;
  }
  h.push_back({t, m->pose.pose.position.z, R(2, 2), (R * p_.mount).z()});
  while (h.size() > 400) h.pop_front();
}

void ToFSimNode::tick() {
  const double now = this->now().seconds();
  const double t_meas = now - p_.delay;
  for (auto& kv : history_) {
    const std::deque<Truth>& h = kv.second;
    const Truth* s = nullptr;
    for (const Truth& x : h)
      if (x.t <= t_meas) s = &x;
    if (!s || t_meas - s->t > 0.2) continue;
    double r = (s->z + s->mount_z - p_.z_floor) / std::max(s->cos_tilt, 0.3) +
               std::normal_distribution<double>(0.0, p_.noise)(rng_);
    sensor_msgs::msg::Range msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = "drone" + std::to_string(kv.first) + "/tof";
    msg.radiation_type = sensor_msgs::msg::Range::INFRARED;
    msg.field_of_view = static_cast<float>(p_.field_of_view);
    msg.min_range = static_cast<float>(p_.min_range);
    msg.max_range = static_cast<float>(p_.max_range);
    if (r < p_.min_range || r > p_.max_range) r = std::numeric_limits<double>::infinity();
    msg.range = static_cast<float>(r);
    pubs_[kv.first]->publish(msg);
  }
}

}  // namespace magis_fusion
