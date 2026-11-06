// ROS 2 node around drone::control::compute.
// Every value is a REQUIRED parameter (see config/position_controller.yaml).
// If any is missing or invalid, the node logs why and exits with code 1.
//
// Scaling to many drones: run one instance per drone in its own namespace (/drone1, /drone2...).
// Use RELATIVE topic names and "{ns}" in frame ids in the YAML, and one file serves the fleet.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "dpos_to_rpty/odometry_tracker.hpp"
#include "dpos_to_rpty/ros_common.hpp"
#include "dpos_to_rpty/position_controller.hpp"
#include "geometry_msgs/msg/quaternion_stamped.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "trajectory_msgs/msg/multi_dof_joint_trajectory.hpp"

namespace
{
using geometry_msgs::msg::QuaternionStamped;
using geometry_msgs::msg::Vector3Stamped;
using trajectory_msgs::msg::MultiDOFJointTrajectory;
namespace ctl = drone::control;
namespace dros = drone::ros;

// OK TO HARDCODE: unit conversions are definitions.
constexpr double kDegToRad = ctl::kPi / 180.0;
constexpr double kRadToDeg = 180.0 / ctl::kPi;

Vector3Stamped stamped(const Eigen::Vector3d & v, const rclcpp::Time & t, const std::string & frame)
{
  Vector3Stamped m;
  m.header.stamp = t;
  m.header.frame_id = frame;
  m.vector.x = v.x();
  m.vector.y = v.y();
  m.vector.z = v.z();
  return m;
}
}  // namespace

class PositionControllerNode : public rclcpp::Node
{
public:
  // The node name can be changed at launch with `name=...`; it is not a tuning value.
  explicit PositionControllerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("position_controller", options)
  {
    load_parameters();
    create_interfaces();
    param_cb_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & p) {return on_parameter_change(p);});
    RCLCPP_INFO(
      get_logger(),
      "ready: mass %.3f kg, rate %.1f Hz, max tilt %.1f deg, thrust '%s', accel '%s', "
      "frames '%s'->'%s', odom '%s'",
      cfg_.mass_kg, rate_hz_, cfg_.max_tilt_rad * kRadToDeg, thrust_mode_.c_str(),
      accel_source_name_.c_str(), tracker_cfg_.world_frame.c_str(),
      tracker_cfg_.body_frame.c_str(), odom_sub_topic().c_str());
  }

private:
  // ---------------- parameters: all required, no defaults ----------------
  void load_parameters()
  {
    dros::Params p(*this);

    // vehicle and controller
    cfg_.mass_kg = p.require<double>("vehicle.mass_kg", "take-off mass incl. battery [kg]");
    cfg_.gravity_mps2 = p.require<double>("vehicle.gravity_mps2", "local gravity [m/s^2]");
    cfg_.min_thrust_n = p.require<double>("vehicle.min_thrust_n", "minimum commanded thrust [N]");
    cfg_.max_thrust_n = p.require<double>("vehicle.max_thrust_n", "total maximum thrust [N]");
    cfg_.max_tilt_rad =
      p.require<double>("limits.max_tilt_deg", "maximum tilt from vertical [deg]") * kDegToRad;
    cfg_.kp = p.require_vec3("gains.kp", "position gain [x, y, z] [N/m]");
    cfg_.kv = p.require_vec3("gains.kv", "velocity gain [x, y, z] [N/(m/s)]");
    cfg_.ka = p.require_vec3("gains.ka", "acceleration gain [x, y, z] [N/(m/s^2)], 0 = off");
    ctl::validate(cfg_);

    // loop timing and behaviour
    rate_hz_ = p.require_positive("control.rate_hz", "control loop rate [Hz]");
    state_timeout_s_ = p.require_positive("control.state_timeout_s", "max odometry age [s]");
    setpoint_timeout_s_ = p.require_positive("control.setpoint_timeout_s", "max setpoint age [s]");
    use_feedforward_ = p.require<bool>("control.use_feedforward", "use setpoint acceleration");
    allow_runtime_gain_tuning_ =
      p.require<bool>("control.allow_runtime_gain_tuning", "accept gain changes while running");

    // frames ("{ns}" is replaced by this node's namespace)
    tracker_cfg_.world_frame = p.require_frame("frames.world", "world (ENU) frame id");
    tracker_cfg_.body_frame = p.require_frame("frames.body", "body (FLU) frame id");

    // odometry -> state
    tracker_cfg_.twist_in_body_frame =
      p.require<bool>("odom.twist_in_body_frame", "true if odometry twist is in the body frame");
    accel_source_name_ = p.require<std::string>(
      "odom.accel_source", "none | odom_derivative | topic");
    tracker_cfg_.accel_source = dros::parse_accel_source(accel_source_name_);
    tracker_cfg_.accel_estimator.cutoff_hz = p.require_positive(
      "odom.accel_cutoff_hz", "low-pass cutoff on differentiated velocity [Hz] (odom_derivative)");
    // A gap longer than the staleness limit restarts the derivative.
    tracker_cfg_.accel_estimator.max_gap_s = state_timeout_s_;
    tracker_cfg_.accel_in_body_frame = p.require<bool>(
      "odom.accel_in_body_frame", "true if the acceleration topic is in the body frame (topic)");
    if (tracker_cfg_.accel_source == dros::AccelSource::kNone && !cfg_.ka.isZero()) {
      throw std::invalid_argument(
              "gains.ka is non-zero but odom.accel_source is 'none': "
              "set ka to [0, 0, 0] or choose an acceleration source");
    }

    // output
    thrust_mode_ = p.require<std::string>("output.thrust_mode", "'newtons' or 'normalized'");
    if (thrust_mode_ != "newtons" && thrust_mode_ != "normalized") {
      throw std::invalid_argument("output.thrust_mode must be 'newtons' or 'normalized'");
    }
    hover_thrust_normalized_ =
      p.require<double>("output.hover_thrust_normalized", "normalized thrust that hovers (0, 1]");
    if (!(hover_thrust_normalized_ > 0.0 && hover_thrust_normalized_ <= 1.0)) {
      throw std::invalid_argument("output.hover_thrust_normalized must be in (0, 1]");
    }
    publish_debug_ = p.require<bool>("output.publish_debug", "publish debug topics");

    // topic names (relative names resolve inside the node's namespace)
    tracker_cfg_.topic_odom = p.require<std::string>("topics.odom", "odometry input");
    tracker_cfg_.topic_accel = p.require<std::string>("topics.accel", "acceleration input (topic)");
    topic_setpoint_ = p.require<std::string>("topics.setpoint", "trajectory setpoint input");
    topic_attitude_ = p.require<std::string>("topics.attitude_cmd", "attitude command output");
    topic_thrust_ = p.require<std::string>("topics.thrust_cmd", "thrust command output");
    topic_debug_euler_ = p.require<std::string>("topics.debug_euler", "debug euler output");
    topic_debug_error_ = p.require<std::string>("topics.debug_error", "debug error output");
    topic_debug_accel_ =
      p.require<std::string>("topics.debug_accel", "debug measured acceleration output");

    // QoS
    odom_reliability_ = p.require<std::string>("qos.odom_reliability", "reliable | best_effort");
    odom_depth_ = p.require<int64_t>("qos.odom_depth", "odometry (and acceleration) queue depth");
    setpoint_reliability_ =
      p.require<std::string>("qos.setpoint_reliability", "reliable | best_effort");
    setpoint_depth_ = p.require<int64_t>("qos.setpoint_depth", "setpoint queue depth");
    cmd_reliability_ = p.require<std::string>("qos.cmd_reliability", "reliable | best_effort");
    cmd_depth_ = p.require<int64_t>("qos.cmd_depth", "command queue depth");
  }

  // ---------------- topics ----------------
  void create_interfaces()
  {
    const auto odom_qos = dros::make_qos(odom_reliability_, odom_depth_, "qos.odom");
    const auto setpoint_qos = dros::make_qos(setpoint_reliability_, setpoint_depth_, "qos.setpoint");
    const auto cmd_qos = dros::make_qos(cmd_reliability_, cmd_depth_, "qos.cmd");

    tracker_ = std::make_unique<dros::OdometryTracker>(*this, tracker_cfg_, odom_qos);
    setpoint_sub_ = create_subscription<MultiDOFJointTrajectory>(
      topic_setpoint_, setpoint_qos,
      [this](MultiDOFJointTrajectory::ConstSharedPtr msg) {on_setpoint(msg);});

    attitude_pub_ = create_publisher<QuaternionStamped>(topic_attitude_, cmd_qos);
    thrust_pub_ = create_publisher<Vector3Stamped>(topic_thrust_, cmd_qos);
    if (publish_debug_) {
      euler_pub_ = create_publisher<Vector3Stamped>(topic_debug_euler_, cmd_qos);
      error_pub_ = create_publisher<Vector3Stamped>(topic_debug_error_, cmd_qos);
      accel_pub_ = create_publisher<Vector3Stamped>(topic_debug_accel_, cmd_qos);
    }

    const auto period = std::chrono::nanoseconds(static_cast<int64_t>(1e9 / rate_hz_));
    timer_ = create_wall_timer(period, [this]() {step();});
  }

  std::string odom_sub_topic()
  {
    return rclcpp::expand_topic_or_service_name(tracker_cfg_.topic_odom, get_name(), get_namespace());
  }

  void on_setpoint(const MultiDOFJointTrajectory::ConstSharedPtr & msg)
  {
    if (msg->points.empty() || msg->points[0].transforms.empty()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "ignoring empty setpoint");
      return;
    }
    if (msg->header.frame_id != tracker_cfg_.world_frame) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "ignoring setpoint in frame '%s', expected '%s'",
        msg->header.frame_id.c_str(), tracker_cfg_.world_frame.c_str());
      return;
    }
    setpoint_ = msg;
  }

  // ---------------- control loop ----------------
  void step()
  {
    // Stale or missing data: publish NOTHING. Downstream (e.g. PX4 offboard-loss failsafe,
    // magisros override timeout) then takes over.
    const rclcpp::Time t = now();
    std::string why;
    const auto state = tracker_->latest(t, state_timeout_s_, why);
    if (!state) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "not commanding: %s", why.c_str());
      return;
    }
    if (!setpoint_) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "waiting for setpoint");
      return;
    }
    const double setpoint_age =
      (t - rclcpp::Time(setpoint_->header.stamp, t.get_clock_type())).seconds();
    if (setpoint_age > setpoint_timeout_s_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000, "stale setpoint (%.2f s): not commanding", setpoint_age);
      return;
    }

    ctl::Command cmd;
    try {
      const auto & pt = setpoint_->points[0];
      ctl::Setpoint sp{
        dros::to_eigen(pt.transforms[0].translation),
        pt.velocities.empty() ? Eigen::Vector3d::Zero() : dros::to_eigen(pt.velocities[0].linear),
        pt.accelerations.empty() ? Eigen::Vector3d::Zero() :
        dros::to_eigen(pt.accelerations[0].linear),
        ctl::euler_from_rotmat(dros::to_rotation(pt.transforms[0].rotation)).z()};
      if (!use_feedforward_) {sp.acceleration.setZero();}

      cmd = ctl::compute(*state, sp, cfg_);
    } catch (const std::exception & e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "not commanding: %s", e.what());
      return;
    }

    if (cmd.tilt_limited) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "tilt limit active");
    }
    if (cmd.thrust_saturated) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "thrust saturated");
    }

    QuaternionStamped att;
    att.header.stamp = t;
    att.header.frame_id = tracker_cfg_.world_frame;
    att.quaternion = dros::to_msg(cmd.attitude);
    attitude_pub_->publish(att);

    Vector3Stamped thr;
    thr.header.stamp = t;
    thr.header.frame_id = tracker_cfg_.body_frame;
    if (thrust_mode_ == "newtons") {
      thr.vector.z = cmd.thrust_n;
    } else {
      // Linear map through the hover point. Real motor curves are not linear: calibrate
      // hover_thrust_normalized on your vehicle (PX4: MPC_THR_HOVER).
      const double hover_n = cfg_.mass_kg * cfg_.gravity_mps2;
      thr.vector.z = std::clamp(cmd.thrust_n / hover_n * hover_thrust_normalized_, 0.0, 1.0);
    }
    thrust_pub_->publish(thr);

    if (publish_debug_) {
      const auto & w = tracker_cfg_.world_frame;
      euler_pub_->publish(stamped(cmd.euler_rpy * kRadToDeg, t, w));
      error_pub_->publish(stamped(cmd.position_error, t, w));
      accel_pub_->publish(stamped(state->acceleration, t, w));
    }
  }

  // ---------------- runtime parameter changes ----------------
  // Everything is read-only while running, except gains.kp / kv / ka when
  // control.allow_runtime_gain_tuning is true. (Single-threaded executor: no locking needed.)
  rcl_interfaces::msg::SetParametersResult on_parameter_change(
    const std::vector<rclcpp::Parameter> & params)
  {
    rcl_interfaces::msg::SetParametersResult r;
    r.successful = false;
    ctl::Config next = cfg_;
    for (const auto & p : params) {
      const auto & name = p.get_name();
      Eigen::Vector3d * target = name == "gains.kp" ? &next.kp :
        name == "gains.kv" ? &next.kv : name == "gains.ka" ? &next.ka : nullptr;
      if (!allow_runtime_gain_tuning_ || target == nullptr) {
        r.reason = "'" + name + "' is read-only at runtime: edit the YAML file and restart";
        return r;
      }
      if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY ||
        p.as_double_array().size() != 3)
      {
        r.reason = name + " must be a list of 3 doubles";
        return r;
      }
      const auto & v = p.as_double_array();
      *target = Eigen::Vector3d(v[0], v[1], v[2]);
    }
    if (tracker_cfg_.accel_source == dros::AccelSource::kNone && !next.ka.isZero()) {
      r.reason = "gains.ka must stay 0 while odom.accel_source is 'none'";
      return r;
    }
    try {
      ctl::validate(next);
    } catch (const std::exception & e) {
      r.reason = e.what();
      return r;
    }
    cfg_ = next;
    r.successful = true;
    RCLCPP_INFO(get_logger(), "gains updated");
    return r;
  }

  // ---------------- members (all filled from parameters) ----------------
  ctl::Config cfg_{};
  dros::OdometryTrackerConfig tracker_cfg_{};
  double rate_hz_{}, state_timeout_s_{}, setpoint_timeout_s_{}, hover_thrust_normalized_{};
  bool use_feedforward_{}, allow_runtime_gain_tuning_{}, publish_debug_{};
  std::string thrust_mode_, accel_source_name_;
  std::string topic_setpoint_, topic_attitude_, topic_thrust_;
  std::string topic_debug_euler_, topic_debug_error_, topic_debug_accel_;
  std::string odom_reliability_, setpoint_reliability_, cmd_reliability_;
  int64_t odom_depth_{}, setpoint_depth_{}, cmd_depth_{};

  std::unique_ptr<dros::OdometryTracker> tracker_;
  MultiDOFJointTrajectory::ConstSharedPtr setpoint_;

  rclcpp::Subscription<MultiDOFJointTrajectory>::SharedPtr setpoint_sub_;
  rclcpp::Publisher<QuaternionStamped>::SharedPtr attitude_pub_;
  rclcpp::Publisher<Vector3Stamped>::SharedPtr thrust_pub_;
  rclcpp::Publisher<Vector3Stamped>::SharedPtr euler_pub_;
  rclcpp::Publisher<Vector3Stamped>::SharedPtr error_pub_;
  rclcpp::Publisher<Vector3Stamped>::SharedPtr accel_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    rclcpp::spin(std::make_shared<PositionControllerNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("position_controller"), "startup failed: %s", e.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
