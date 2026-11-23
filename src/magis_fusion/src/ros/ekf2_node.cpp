#include "magis_fusion/ros/ekf2_node.hpp"

#include <cmath>
#include <sstream>

#include "magis_fusion/ros/params.hpp"
#include "magis_fusion/utils/rotation.hpp"

namespace magis_fusion {

namespace {

double toSec(const builtin_interfaces::msg::Time& t) { return t.sec + t.nanosec * 1e-9; }

builtin_interfaces::msg::Time toStamp(double t) {
  builtin_interfaces::msg::Time s;
  s.sec = static_cast<int32_t>(std::floor(t));
  s.nanosec = static_cast<uint32_t>(std::min(999999999.0, std::round((t - std::floor(t)) * 1e9)));
  return s;
}

rclcpp::QoS bestEffort(size_t depth) { return rclcpp::QoS(rclcpp::KeepLast(depth)).best_effort(); }

}  // namespace

Ekf2Node::Ekf2Node() : rclcpp::Node("ekf2_node") {
  // ---- parameters: strict, every key from config/*.yaml (merged by the launch file); throws on any problem
  const FlatParams flat = flatParamsFromNode(*this);
  ParamReader reader(flat);
  ekf_params_ = readEkf2Params(reader);
  node_params_ = readNodeParams(reader);
  fault_params_ = readFaultParams(reader);
  std::vector<std::string> owned = ekf2Sections();
  for (const char* s : {"node", "faults", "gazebo_camera", "pnp"}) owned.push_back(s);
  reader.finish(owned);
  declareUsed(*this, reader);
  const NodeParams& np = node_params_;
  const std::string& mode = np.mode;

  // ---- one filter (+ fault injector) per drone
  for (int id : np.drones) {
    Drone d;
    d.id = id;
    d.ekf = std::make_unique<Ekf2>(ekf_params_);
    d.faults = std::make_unique<FaultInjector>(fault_params_);
    d.odom_pub = create_publisher<nav_msgs::msg::Odometry>(formatTopic(np.out_topic, id, mode), 10);
    d.diag_pub = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(formatTopic(np.diag_topic, id, mode), 10);
    if (ekf_params_.camera.input == CameraInput::kRaw)
      d.pnp_pub = create_publisher<nav_msgs::msg::Odometry>(formatTopic(np.pnp_topic, id, mode), 20);
    drones_.emplace(id, std::move(d));
  }

  // ---- subscriptions (single-threaded executor: no locking needed)
  for (int id : np.drones) {
    subs_.push_back(create_subscription<sensor_msgs::msg::Imu>(
        formatTopic(np.imu_topic, id), 50, [this, id](sensor_msgs::msg::Imu::SharedPtr m) { onImu(id, m); }));
    if (ekf_params_.fc_attitude.enabled)
      subs_.push_back(create_subscription<geometry_msgs::msg::Vector3Stamped>(
          formatTopic(np.attitude_topic, id), 20,
          [this, id](geometry_msgs::msg::Vector3Stamped::SharedPtr m) { onAttitude(id, m); }));
    if (ekf_params_.tof.enabled)
      subs_.push_back(create_subscription<sensor_msgs::msg::Range>(
          formatTopic(np.tof_topic, id), 20, [this, id](sensor_msgs::msg::Range::SharedPtr m) { onRange(id, m); }));
    if (ekf_params_.baro.enabled)
      subs_.push_back(create_subscription<magisros_msgs::msg::Altitude>(
          formatTopic(np.altitude_topic, id), 20,
          [this, id](magisros_msgs::msg::Altitude::SharedPtr m) { onAltitude(id, m); }));
    if (ekf_params_.camera.input == CameraInput::kCascade)
      subs_.push_back(create_subscription<nav_msgs::msg::Odometry>(
          formatTopic(np.cascade_topic, id), 50,
          [this, id](nav_msgs::msg::Odometry::SharedPtr m) { onCascade(id, m); }));
    if (ekf_params_.camera.input == CameraInput::kGazebo)
      subs_.push_back(create_subscription<nav_msgs::msg::Odometry>(
          formatTopic(np.gazebo_topic, id), bestEffort(20),
          [this, id](nav_msgs::msg::Odometry::SharedPtr m) { onTruth(id, m); }));
  }
  if (ekf_params_.camera.input == CameraInput::kRaw) {
    pnp_ = std::make_unique<PnpCamera>(np.pnp);
    for (int c : np.pnp.camera_indices)
      subs_.push_back(create_subscription<magis_aruco_msgs::msg::MarkerDetections>(
          formatTopic(np.markers_topic, 0, mode, c), bestEffort(10),
          [this](magis_aruco_msgs::msg::MarkerDetections::SharedPtr m) { onMarkers(m); }));
  }
  subs_.push_back(create_subscription<std_msgs::msg::Empty>(
      np.fault_start_topic, 10, [this](std_msgs::msg::Empty::SharedPtr) { onFaultStart(); }));

  output_timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / np.output_rate), [this]() { tick(); });
  diag_timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / np.diag_rate),
                                  [this]() { publishDiagnostics(); });

  const Ekf2Params& p = ekf_params_;
  std::ostringstream info;
  info << "mode " << mode << ": drones";
  for (int id : np.drones) info << " " << id;
  info << ", camera "
       << (p.camera.input == CameraInput::kRaw ? "raw PnP" : p.camera.input == CameraInput::kCascade ? "cascade"
                                                                                                    : "gazebo")
       << (p.camera.use_velocity ? " +velocity" : "") << (p.fc_attitude.enabled ? " +FC attitude" : "")
       << (p.tof.enabled ? " +ToF" : "") << (p.baro.enabled ? " +baro" : "") << ", horizon "
       << (p.filter.horizon_adaptive ? "adaptive <= " : "") << p.filter.horizon_delay << " s, output "
       << (p.filter.output_mode == OutputMode::kReintegrate ? "reintegrate" : "predictor")
       << (fault_params_.enabled ? ", FAULT INJECTION ARMED (starts on " + np.fault_start_topic + ")" : "");
  RCLCPP_INFO(get_logger(), "%s", info.str().c_str());
}

Ekf2Node::Drone* Ekf2Node::drone(int id) {
  auto it = drones_.find(id);
  return it == drones_.end() ? nullptr : &it->second;
}

double Ekf2Node::gaussian(double sigma) {
  return sigma > 0.0 ? std::normal_distribution<double>(0.0, sigma)(rng_) : 0.0;
}

// ============================================================================================ inputs
// Every input goes through the drone's fault injector (a pass-through unless faults.yaml enables it).

void Ekf2Node::onImu(int id, const sensor_msgs::msg::Imu::SharedPtr m) {
  Drone* d = drone(id);
  ImuSample s;
  s.arrival = toSec(m->header.stamp);  // magisros stamps on reception
  s.t = s.arrival - ekf_params_.imu.delay;
  s.gyro = Vec3(m->angular_velocity.x, m->angular_velocity.y, m->angular_velocity.z);
  s.accel = Vec3(m->linear_acceleration.x, m->linear_acceleration.y, m->linear_acceleration.z);
  d->faults->feedImu(s);
  drain(*d, nowSec());
}

void Ekf2Node::onAttitude(int id, const geometry_msgs::msg::Vector3Stamped::SharedPtr m) {
  AttitudeSample s;
  s.arrival = toSec(m->header.stamp);
  s.t = s.arrival - ekf_params_.fc_attitude.delay;
  s.roll = m->vector.x;
  s.pitch = m->vector.y;
  drone(id)->faults->feedAttitude(s);
}

void Ekf2Node::onRange(int id, const sensor_msgs::msg::Range::SharedPtr m) {
  if (!std::isfinite(m->range) || m->range < m->min_range || m->range > m->max_range) return;  // no reading
  RangeSample s;
  s.arrival = toSec(m->header.stamp);
  s.t = s.arrival - ekf_params_.tof.delay;
  s.range = m->range;
  drone(id)->faults->feedRange(s);
}

void Ekf2Node::onAltitude(int id, const magisros_msgs::msg::Altitude::SharedPtr m) {
  BaroSample s;
  s.arrival = toSec(m->header.stamp);
  s.t = s.arrival - ekf_params_.baro.delay;
  s.altitude = m->altitude;
  drone(id)->ekf->addBaro(s);  // the baro is not part of the fault injection
}

void Ekf2Node::onCascade(int id, const nav_msgs::msg::Odometry::SharedPtr m) {
  CameraSample s;
  s.t = toSec(m->header.stamp);
  s.arrival = nowSec();
  const auto& p = m->pose.pose.position;
  s.position = Vec3(p.x, p.y, p.z);
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) s.cov(i, j) = m->pose.covariance[6 * i + j];
  s.has_cov = s.cov.cwiseAbs().maxCoeff() > 0.0;
  const auto& q = m->pose.pose.orientation;
  s.yaw = yawFromQuat(Quat(q.w, q.x, q.y, q.z).normalized());
  s.has_yaw = true;
  s.var_yaw = m->pose.covariance[35];
  if (ekf_params_.camera.use_velocity) {
    const auto& v = m->twist.twist.linear;  // magis_aruco: WORLD-frame velocity
    s.velocity = Vec3(v.x, v.y, v.z);
    s.var_velocity = std::max({m->twist.covariance[0], m->twist.covariance[7], m->twist.covariance[14]});
    s.has_velocity = true;
  }
  drone(id)->faults->feedCamera(s);
}

void Ekf2Node::onTruth(int id, const nav_msgs::msg::Odometry::SharedPtr m) {
  // gazebo input: a synthetic camera = truth + noise at gazebo_camera.rate, delivered gazebo_camera.delay later
  Drone* d = drone(id);
  const GazeboCameraParams& g = node_params_.gazebo_camera;
  const double t = toSec(m->header.stamp);
  if (t - d->gazebo_last < 1.0 / g.rate - 1e-4) return;
  d->gazebo_last = t;
  CameraSample s;
  s.t = t;
  s.arrival = t + g.delay;
  const auto& p = m->pose.pose.position;
  s.position = Vec3(p.x + gaussian(g.noise_xy), p.y + gaussian(g.noise_xy), p.z + gaussian(g.noise_z));
  s.cov = Vec3(g.noise_xy * g.noise_xy, g.noise_xy * g.noise_xy, g.noise_z * g.noise_z).asDiagonal();
  s.has_cov = true;
  const auto& q = m->pose.pose.orientation;
  s.yaw = yawFromQuat(Quat(q.w, q.x, q.y, q.z).normalized()) + gaussian(g.noise_yaw);
  s.var_yaw = g.noise_yaw * g.noise_yaw;
  s.has_yaw = true;
  if (ekf_params_.camera.use_velocity) {
    const auto& v = m->twist.twist.linear;
    s.velocity = Vec3(v.x, v.y, v.z);
    s.var_velocity = ekf_params_.camera.vel_noise * ekf_params_.camera.vel_noise;
    s.has_velocity = true;
  }
  d->gazebo_pending.push_back(s);
}

void Ekf2Node::onMarkers(const magis_aruco_msgs::msg::MarkerDetections::SharedPtr m) {
  // raw input: every marker of a configured drone in one frame -> one PnP position (marker centre) at the exposure
  if (!pnp_->hasCamera(m->camera_index)) return;
  const double t = toSec(m->header.stamp);
  const double now = nowSec();
  for (const auto& mk : m->markers) {
    Drone* d = drone(mk.id);
    if (!d) continue;
    const auto res = pnp_->solve(m->camera_index, m->k.data(), mk.corners.data());
    if (!res) continue;
    CameraSample s;
    s.t = t;
    s.arrival = now;
    s.position = res->marker_centre;
    s.cov = res->cov;
    s.has_cov = true;
    s.yaw = res->yaw;
    s.var_yaw = res->var_yaw;
    s.has_yaw = true;
    d->faults->feedCamera(s);

    nav_msgs::msg::Odometry o;  // for analysis: the raw camera, stamped at the exposure
    o.header.stamp = m->header.stamp;
    o.header.frame_id = "world";
    o.child_frame_id = "drone" + std::to_string(mk.id) + "/aruco_marker";
    o.pose.pose.position.x = s.position.x();
    o.pose.pose.position.y = s.position.y();
    o.pose.pose.position.z = s.position.z();
    const Quat q = quatFromEuler(0.0, 0.0, s.yaw);
    o.pose.pose.orientation.w = q.w();
    o.pose.pose.orientation.x = q.x();
    o.pose.pose.orientation.y = q.y();
    o.pose.pose.orientation.z = q.z();
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) o.pose.covariance[6 * i + j] = s.cov(i, j);
    o.pose.covariance[35] = s.var_yaw;
    d->pnp_pub->publish(o);
  }
}

void Ekf2Node::onFaultStart() {
  const double now = nowSec();
  for (auto& kv : drones_) kv.second.faults->start(now);
  RCLCPP_WARN(get_logger(), "fault clock started at %.2f s (faults.yaml %s)", now,
              fault_params_.enabled ? "ENABLED" : "disabled: nothing will happen");
}

// ============================================================================================ filter + outputs

void Ekf2Node::drain(Drone& d, double now) {
  while (!d.gazebo_pending.empty() && d.gazebo_pending.front().arrival <= now) {
    d.faults->feedCamera(d.gazebo_pending.front());
    d.gazebo_pending.pop_front();
  }
  for (const ImuSample& s : d.faults->takeImu(now)) d.ekf->addImu(s);
  for (const AttitudeSample& s : d.faults->takeAttitude(now)) d.ekf->addAttitude(s);
  for (const RangeSample& s : d.faults->takeRange(now)) d.ekf->addRange(s);
  for (const CameraSample& s : d.faults->takeCamera(now)) d.ekf->addCamera(s);
}

void Ekf2Node::tick() {
  const double now = nowSec();
  for (auto& kv : drones_) {
    Drone& d = kv.second;
    drain(d, now);
    d.ekf->update(now);
    const Status st = d.ekf->status(now);
    if (st != d.last_status) {
      if (st == Status::kLost || st == Status::kCoasting)
        RCLCPP_WARN(get_logger(), "drone%d [%s]: %s", d.id, node_params_.mode.c_str(), toString(st));
      else
        RCLCPP_INFO(get_logger(), "drone%d [%s]: %s", d.id, node_params_.mode.c_str(), toString(st));
      d.last_status = st;
    }
    if (const auto o = d.ekf->output(now)) publishOdom(d, *o);
  }
}

void Ekf2Node::publishOdom(Drone& d, const Output& o) {
  nav_msgs::msg::Odometry msg;
  msg.header.stamp = toStamp(o.t);
  msg.header.frame_id = "world";
  msg.child_frame_id = "drone" + std::to_string(d.id) + "/base_link";
  msg.pose.pose.position.x = o.p.x();
  msg.pose.pose.position.y = o.p.y();
  msg.pose.pose.position.z = o.p.z();
  msg.pose.pose.orientation.w = o.q.w();
  msg.pose.pose.orientation.x = o.q.x();
  msg.pose.pose.orientation.y = o.q.y();
  msg.pose.pose.orientation.z = o.q.z();
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) {
      msg.pose.covariance[6 * i + j] = o.cov_p(i, j);
      msg.pose.covariance[6 * (i + 3) + j + 3] = o.cov_att(i, j);  // global small-angle ~ roll / pitch / yaw
      msg.twist.covariance[6 * i + j] = o.cov_v(i, j);
    }
  for (int i = 3; i < 6; ++i) msg.twist.covariance[6 * i + i] = o.var_rate;
  msg.twist.twist.linear.x = o.v.x();
  msg.twist.twist.linear.y = o.v.y();
  msg.twist.twist.linear.z = o.v.z();
  msg.twist.twist.angular.x = o.w.x();
  msg.twist.twist.angular.y = o.w.y();
  msg.twist.twist.angular.z = o.w.z();
  d.odom_pub->publish(msg);
  d.published++;
}

void Ekf2Node::publishDiagnostics() {
  const double now = nowSec();
  for (auto& kv : drones_) {
    Drone& d = kv.second;
    const Diagnostics g = d.ekf->diagnostics(now);
    diagnostic_msgs::msg::DiagnosticStatus s;
    s.name = "drone" + std::to_string(d.id) + " ekf2 " + node_params_.mode;
    s.hardware_id = "drone" + std::to_string(d.id);
    s.level = g.status == Status::kTracking ? diagnostic_msgs::msg::DiagnosticStatus::OK
              : g.status == Status::kLost   ? diagnostic_msgs::msg::DiagnosticStatus::ERROR
                                            : diagnostic_msgs::msg::DiagnosticStatus::WARN;
    s.message = toString(g.status);
    auto kvp = [&s](const std::string& k, const std::string& v) {
      diagnostic_msgs::msg::KeyValue x;
      x.key = k;
      x.value = v;
      s.values.push_back(x);
    };
    auto num = [](double v) {
      char b[32];
      std::snprintf(b, sizeof(b), "%.5g", v);
      return std::string(b);
    };
    auto cnt = [](const SensorCounters& c) {
      return std::to_string(c.fused) + "/" + std::to_string(c.rejected) + "/" + std::to_string(c.late);
    };
    const Counters& c = g.counters;
    kvp("published", std::to_string(d.published));
    kvp("horizon_s", num(g.horizon));
    kvp("camera_age_s", num(g.camera_age));
    kvp("pos_sigma_m", num(g.pos_sigma));
    kvp("att_sigma_deg", num(g.att_sigma_deg));
    kvp("gyro_bias", num(g.gyro_bias.x()) + " " + num(g.gyro_bias.y()) + " " + num(g.gyro_bias.z()));
    kvp("accel_bias", num(g.accel_bias.x()) + " " + num(g.accel_bias.y()) + " " + num(g.accel_bias.z()));
    kvp("cam_z_bias_m", num(g.cam_z_bias));
    kvp("tof_active", g.tof_active ? "true" : "false");
    kvp("fused/rejected/late cam_pos", cnt(c.cam_pos));
    kvp("fused/rejected/late cam_yaw", cnt(c.cam_yaw));
    kvp("fused/rejected/late cam_vel", cnt(c.cam_vel));
    kvp("fused/rejected/late fc_att", cnt(c.fc_att));
    kvp("fused/rejected/late tof", cnt(c.tof));
    kvp("imu samples/restamped/gaps", std::to_string(c.imu_samples) + "/" + std::to_string(c.imu_restamped) + "/" +
                                          std::to_string(c.imu_gaps));
    kvp("resets", std::to_string(c.resets));
    kvp("faults dropped/altered", std::to_string(d.faults->dropped()) + "/" + std::to_string(d.faults->altered()));
    diagnostic_msgs::msg::DiagnosticArray arr;
    arr.header.stamp = toStamp(now);
    arr.status.push_back(s);
    d.diag_pub->publish(arr);
  }
}

}  // namespace magis_fusion
