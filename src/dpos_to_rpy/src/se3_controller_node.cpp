// ROS 2 node around drone::control::compute.
// Every value is a REQUIRED parameter (see config/se3_controller.yaml).
// If any is missing or invalid, the node logs why and exits with code 1.
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "dpos_to_rpy/se3_controller.hpp"
#include "geometry_msgs/msg/quaternion_stamped.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "trajectory_msgs/msg/multi_dof_joint_trajectory.hpp"

namespace
{

using geometry_msgs::msg::QuaternionStamped;
using geometry_msgs::msg::Vector3Stamped;
using nav_msgs::msg::Odometry;
using trajectory_msgs::msg::MultiDOFJointTrajectory;
namespace ctl = drone::control;

// OK TO HARDCODE: unit conversions are definitions.
constexpr double kDegToRad = ctl::kPi / 180.0;
constexpr double kRadToDeg = 180.0 / ctl::kPi;

template<typename T>
Eigen::Vector3d to_eigen(const T & v) {return Eigen::Vector3d(v.x, v.y, v.z);}

// OK TO HARDCODE: ROS stores quaternions as (x, y, z, w); Eigen's constructor takes (w, x, y, z).
Eigen::Matrix3d to_rotation(const geometry_msgs::msg::Quaternion & q)
{
  Eigen::Quaterniond e(q.w, q.x, q.y, q.z);
  if (e.norm() < ctl::kEpsilon) {throw std::invalid_argument("zero-length quaternion");}
  e.normalize();
  return e.toRotationMatrix();
}

geometry_msgs::msg::Quaternion to_msg(const Eigen::Matrix3d & R)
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

rclcpp::QoS make_qos(const std::string & reliability, int64_t depth, const std::string & name)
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

}  // namespace

class Se3ControllerNode : public rclcpp::Node
{
public:
  // The node name can be changed at launch with `name=...`; it is not a tuning value.
  explicit Se3ControllerNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("se3_controller", options)
  {
    load_parameters();
    create_interfaces();
    param_cb_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & p) {return on_parameter_change(p);});
    RCLCPP_INFO(
      get_logger(), "ready: mass %.3f kg, rate %.1f Hz, max tilt %.1f deg, thrust mode '%s'",
      cfg_.mass_kg, rate_hz_, cfg_.max_tilt_rad * kRadToDeg, thrust_mode_.c_str());
  }

private:
  // ---------------- parameters: all required, no defaults ----------------
  template<typename T>
  T require(const std::string & name, const std::string & description)
  {
    rcl_interfaces::msg::ParameterDescriptor d;
    d.description = description;
    try {
      declare_parameter(name, rclcpp::ParameterValue{}, d);  // no default value
      return get_parameter(name).get_value<T>();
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

  void load_parameters()
  {
    // vehicle and controller
    cfg_.mass_kg = require<double>("vehicle.mass_kg", "take-off mass incl. battery [kg]");
    cfg_.gravity_mps2 = require<double>("vehicle.gravity_mps2", "local gravity [m/s^2]");
    cfg_.min_thrust_n = require<double>("vehicle.min_thrust_n", "minimum commanded thrust [N]");
    cfg_.max_thrust_n = require<double>("vehicle.max_thrust_n", "total maximum thrust [N]");
    cfg_.max_tilt_rad =
      require<double>("limits.max_tilt_deg", "maximum tilt from vertical [deg]") * kDegToRad;
    cfg_.kp = require_vec3("gains.kp", "position gain [x, y, z] [N/m]");
    cfg_.kv = require_vec3("gains.kv", "velocity gain [x, y, z] [N/(m/s)]");
    ctl::validate(cfg_);

    // loop timing and behaviour
    rate_hz_ = require_positive("control.rate_hz", "control loop rate [Hz]");
    state_timeout_s_ = require_positive("control.state_timeout_s", "max odometry age [s]");
    setpoint_timeout_s_ = require_positive("control.setpoint_timeout_s", "max setpoint age [s]");
    use_feedforward_ = require<bool>("control.use_feedforward", "use setpoint acceleration");
    allow_runtime_gain_tuning_ =
      require<bool>("control.allow_runtime_gain_tuning", "accept gain changes while running");

    // frames
    world_frame_ = require<std::string>("frames.world", "world (ENU) frame id");
    body_frame_ = require<std::string>("frames.body", "body (FLU) frame id");
    twist_in_body_frame_ =
      require<bool>("odom.twist_in_body_frame", "true if odometry twist is in the body frame");

    // output
    thrust_mode_ = require<std::string>("output.thrust_mode", "'newtons' or 'normalized'");
    if (thrust_mode_ != "newtons" && thrust_mode_ != "normalized") {
      throw std::invalid_argument("output.thrust_mode must be 'newtons' or 'normalized'");
    }
    hover_thrust_normalized_ =
      require<double>("output.hover_thrust_normalized", "normalized thrust that hovers (0, 1]");
    if (!(hover_thrust_normalized_ > 0.0 && hover_thrust_normalized_ <= 1.0)) {
      throw std::invalid_argument("output.hover_thrust_normalized must be in (0, 1]");
    }
    publish_debug_ = require<bool>("output.publish_debug", "publish debug topics");

    // topic names
    topic_odom_ = require<std::string>("topics.odom", "odometry input");
    topic_setpoint_ = require<std::string>("topics.setpoint", "trajectory setpoint input");
    topic_attitude_ = require<std::string>("topics.attitude_cmd", "attitude command output");
    topic_thrust_ = require<std::string>("topics.thrust_cmd", "thrust command output");
    topic_debug_euler_ = require<std::string>("topics.debug_euler", "debug euler output");
    topic_debug_error_ = require<std::string>("topics.debug_error", "debug error output");

    // QoS
    odom_reliability_ = require<std::string>("qos.odom_reliability", "reliable | best_effort");
    odom_depth_ = require<int64_t>("qos.odom_depth", "odometry queue depth");
    setpoint_reliability_ =
      require<std::string>("qos.setpoint_reliability", "reliable | best_effort");
    setpoint_depth_ = require<int64_t>("qos.setpoint_depth", "setpoint queue depth");
    cmd_reliability_ = require<std::string>("qos.cmd_reliability", "reliable | best_effort");
    cmd_depth_ = require<int64_t>("qos.cmd_depth", "command queue depth");
  }

  // ---------------- topics ----------------
  void create_interfaces()
  {
    const auto odom_qos = make_qos(odom_reliability_, odom_depth_, "qos.odom");
    const auto setpoint_qos = make_qos(setpoint_reliability_, setpoint_depth_, "qos.setpoint");
    const auto cmd_qos = make_qos(cmd_reliability_, cmd_depth_, "qos.cmd");

    odom_sub_ = create_subscription<Odometry>(
      topic_odom_, odom_qos, [this](Odometry::ConstSharedPtr msg) {on_odom(msg);});
    setpoint_sub_ = create_subscription<MultiDOFJointTrajectory>(
      topic_setpoint_, setpoint_qos,
      [this](MultiDOFJointTrajectory::ConstSharedPtr msg) {on_setpoint(msg);});

    attitude_pub_ = create_publisher<QuaternionStamped>(topic_attitude_, cmd_qos);
    thrust_pub_ = create_publisher<Vector3Stamped>(topic_thrust_, cmd_qos);
    if (publish_debug_) {
      euler_pub_ = create_publisher<Vector3Stamped>(topic_debug_euler_, cmd_qos);
      error_pub_ = create_publisher<Vector3Stamped>(topic_debug_error_, cmd_qos);
    }

    const auto period = std::chrono::nanoseconds(static_cast<int64_t>(1e9 / rate_hz_));
    timer_ = create_wall_timer(period, [this]() {step();});
  }

  void on_odom(const Odometry::ConstSharedPtr & msg)
  {
    if (msg->header.frame_id != world_frame_ || msg->child_frame_id != body_frame_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "ignoring odometry '%s'->'%s', expected '%s'->'%s'",
        msg->header.frame_id.c_str(), msg->child_frame_id.c_str(),
        world_frame_.c_str(), body_frame_.c_str());
      return;
    }
    odom_ = msg;
  }

  void on_setpoint(const MultiDOFJointTrajectory::ConstSharedPtr & msg)
  {
    if (msg->points.empty() || msg->points[0].transforms.empty()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "ignoring empty setpoint");
      return;
    }
    if (msg->header.frame_id != world_frame_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "ignoring setpoint in frame '%s', expected '%s'",
        msg->header.frame_id.c_str(), world_frame_.c_str());
      return;
    }
    setpoint_ = msg;
  }

  // ---------------- control loop ----------------
  void step()
  {
    if (!odom_ || !setpoint_) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "waiting for odometry and setpoint");
      return;
    }

    // Stale data: publish NOTHING. Downstream (e.g. PX4 offboard-loss failsafe) then takes over.
    const rclcpp::Time t = now();
    const double odom_age =
      (t - rclcpp::Time(odom_->header.stamp, t.get_clock_type())).seconds();
    const double setpoint_age =
      (t - rclcpp::Time(setpoint_->header.stamp, t.get_clock_type())).seconds();
    if (odom_age > state_timeout_s_ || setpoint_age > setpoint_timeout_s_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "stale input (odom %.2f s, setpoint %.2f s): not commanding", odom_age, setpoint_age);
      return;
    }

    ctl::Command cmd;
    try {
      const auto & pose = odom_->pose.pose;
      const Eigen::Matrix3d R = to_rotation(pose.orientation);
      const Eigen::Vector3d v_msg = to_eigen(odom_->twist.twist.linear);
      const ctl::State state{
        to_eigen(pose.position), twist_in_body_frame_ ? Eigen::Vector3d(R * v_msg) : v_msg, R};

      const auto & pt = setpoint_->points[0];
      ctl::Setpoint sp{
        to_eigen(pt.transforms[0].translation),
        pt.velocities.empty() ? Eigen::Vector3d::Zero() : to_eigen(pt.velocities[0].linear),
        pt.accelerations.empty() ? Eigen::Vector3d::Zero() : to_eigen(pt.accelerations[0].linear),
        ctl::euler_from_rotmat(to_rotation(pt.transforms[0].rotation)).z()};
      if (!use_feedforward_) {sp.acceleration.setZero();}

      cmd = ctl::compute(state, sp, cfg_);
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
    att.header.frame_id = world_frame_;
    att.quaternion = to_msg(cmd.attitude);
    attitude_pub_->publish(att);

    Vector3Stamped thr;
    thr.header.stamp = t;
    thr.header.frame_id = body_frame_;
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
      Vector3Stamped eul;
      eul.header.stamp = t;
      eul.header.frame_id = world_frame_;
      eul.vector.x = cmd.euler_rpy.x() * kRadToDeg;
      eul.vector.y = cmd.euler_rpy.y() * kRadToDeg;
      eul.vector.z = cmd.euler_rpy.z() * kRadToDeg;
      euler_pub_->publish(eul);

      Vector3Stamped err;
      err.header.stamp = t;
      err.header.frame_id = world_frame_;
      err.vector.x = cmd.position_error.x();
      err.vector.y = cmd.position_error.y();
      err.vector.z = cmd.position_error.z();
      error_pub_->publish(err);
    }
  }

  // ---------------- runtime parameter changes ----------------
  // Everything is read-only while running, except gains.kp / gains.kv when
  // control.allow_runtime_gain_tuning is true. (Single-threaded executor: no locking needed.)
  rcl_interfaces::msg::SetParametersResult on_parameter_change(
    const std::vector<rclcpp::Parameter> & params)
  {
    rcl_interfaces::msg::SetParametersResult r;
    r.successful = false;
    ctl::Config next = cfg_;
    for (const auto & p : params) {
      const auto & name = p.get_name();
      if (!allow_runtime_gain_tuning_ || (name != "gains.kp" && name != "gains.kv")) {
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
      (name == "gains.kp" ? next.kp : next.kv) = Eigen::Vector3d(v[0], v[1], v[2]);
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
  double rate_hz_{}, state_timeout_s_{}, setpoint_timeout_s_{}, hover_thrust_normalized_{};
  bool use_feedforward_{}, allow_runtime_gain_tuning_{}, twist_in_body_frame_{}, publish_debug_{};
  std::string world_frame_, body_frame_, thrust_mode_;
  std::string topic_odom_, topic_setpoint_, topic_attitude_, topic_thrust_;
  std::string topic_debug_euler_, topic_debug_error_;
  std::string odom_reliability_, setpoint_reliability_, cmd_reliability_;
  int64_t odom_depth_{}, setpoint_depth_{}, cmd_depth_{};

  Odometry::ConstSharedPtr odom_;
  MultiDOFJointTrajectory::ConstSharedPtr setpoint_;

  rclcpp::Subscription<Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<MultiDOFJointTrajectory>::SharedPtr setpoint_sub_;
  rclcpp::Publisher<QuaternionStamped>::SharedPtr attitude_pub_;
  rclcpp::Publisher<Vector3Stamped>::SharedPtr thrust_pub_;
  rclcpp::Publisher<Vector3Stamped>::SharedPtr euler_pub_;
  rclcpp::Publisher<Vector3Stamped>::SharedPtr error_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    rclcpp::spin(std::make_shared<Se3ControllerNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("se3_controller"), "startup failed: %s", e.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
