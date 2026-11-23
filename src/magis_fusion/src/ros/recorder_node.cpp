#include "magis_fusion/ros/recorder_node.hpp"

#include <sys/stat.h>

#include "magis_fusion/ros/params.hpp"

namespace magis_fusion {

namespace {
double toSec(const builtin_interfaces::msg::Time& t) { return t.sec + t.nanosec * 1e-9; }

Row odomRowOf(double arrival, const nav_msgs::msg::Odometry& m) {
  const auto& p = m.pose.pose.position;
  const auto& q = m.pose.pose.orientation;
  const auto& v = m.twist.twist.linear;
  const auto& w = m.twist.twist.angular;
  Row r = {arrival, toSec(m.header.stamp), p.x, p.y, p.z, q.w, q.x, q.y, q.z, v.x, v.y, v.z, w.x, w.y, w.z};
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) r.push_back(m.pose.covariance[6 * i + j]);
  r.push_back(m.pose.covariance[35]);
  r.push_back(m.twist.covariance[0]);
  r.push_back(m.twist.covariance[7]);
  r.push_back(m.twist.covariance[14]);
  return r;
}
}  // namespace

RecorderNode::RecorderNode() : rclcpp::Node("ekf2_recorder") {
  ParamReader reader(flatParamsFromNode(*this));
  p_ = readRecorderParams(reader);
  reader.finish({"recorder"});
  declareUsed(*this, reader);
  ::mkdir(p_.out_dir.c_str(), 0755);
  const auto best_effort = rclcpp::QoS(rclcpp::KeepLast(50)).best_effort();

  for (int k : p_.drones) {
    // nav_msgs/Odometry streams: "label=topic"
    std::vector<std::pair<std::string, std::string>> odoms;
    for (const std::string& s : p_.odom_streams) {
      const size_t eq = s.find('=');
      if (eq != std::string::npos) odoms.emplace_back(s.substr(0, eq), s.substr(eq + 1));
    }
    for (const std::string& m : p_.modes)
      if (m != "none") odoms.emplace_back("ekf2_" + m, formatTopic(p_.ekf2_topic, k, m));
    for (const auto& lt : odoms) {
      CsvWriter* w = &writer(k, lt.first, odomColumns());
      subs_.push_back(create_subscription<nav_msgs::msg::Odometry>(
          formatTopic(lt.second, k), best_effort,
          [this, w](nav_msgs::msg::Odometry::SharedPtr m) { w->write(odomRowOf(arrival(), *m)); }));
    }
    CsvWriter* wi = &writer(k, "imu", {"arrival", "stamp", "gx", "gy", "gz", "ax", "ay", "az"});
    subs_.push_back(create_subscription<sensor_msgs::msg::Imu>(
        formatTopic(p_.imu_topic, k), 100, [this, wi](sensor_msgs::msg::Imu::SharedPtr m) {
          wi->write({arrival(), toSec(m->header.stamp), m->angular_velocity.x, m->angular_velocity.y,
                     m->angular_velocity.z, m->linear_acceleration.x, m->linear_acceleration.y,
                     m->linear_acceleration.z});
        }));
    CsvWriter* wa = &writer(k, "att", {"arrival", "stamp", "roll", "pitch", "yaw"});
    subs_.push_back(create_subscription<geometry_msgs::msg::Vector3Stamped>(
        formatTopic(p_.attitude_topic, k), 50, [this, wa](geometry_msgs::msg::Vector3Stamped::SharedPtr m) {
          wa->write({arrival(), toSec(m->header.stamp), m->vector.x, m->vector.y, m->vector.z});
        }));
    CsvWriter* wt = &writer(k, "tof", {"arrival", "stamp", "range", "min_range", "max_range"});
    subs_.push_back(create_subscription<sensor_msgs::msg::Range>(
        formatTopic(p_.tof_topic, k), 50, [this, wt](sensor_msgs::msg::Range::SharedPtr m) {
          wt->write({arrival(), toSec(m->header.stamp), m->range, m->min_range, m->max_range});
        }));
    CsvWriter* wb = &writer(k, "baro", {"arrival", "stamp", "altitude", "vario"});
    subs_.push_back(create_subscription<magisros_msgs::msg::Altitude>(
        formatTopic(p_.altitude_topic, k), 50, [this, wb](magisros_msgs::msg::Altitude::SharedPtr m) {
          wb->write({arrival(), toSec(m->header.stamp), m->altitude, m->vario});
        }));
  }
  flush_timer_ = create_wall_timer(std::chrono::duration<double>(p_.flush_period), [this]() { flushAll(); });
  RCLCPP_INFO(get_logger(), "recording %zu streams -> %s", writers_.size(), p_.out_dir.c_str());
}

RecorderNode::~RecorderNode() { flushAll(); }

CsvWriter& RecorderNode::writer(int drone, const std::string& label, const std::vector<std::string>& columns) {
  const std::string path = recordingPath(p_.out_dir, drone, label);
  auto& w = writers_[path];
  if (!w) {
    w = std::make_unique<CsvWriter>();
    if (!w->open(path, columns)) RCLCPP_ERROR(get_logger(), "cannot write %s", path.c_str());
  }
  return *w;
}

void RecorderNode::flushAll() {
  for (auto& kv : writers_) kv.second->flush();
}

}  // namespace magis_fusion
