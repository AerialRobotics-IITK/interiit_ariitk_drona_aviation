// Turns the controller's desired attitude into Pluto/MagisV2 stick overrides.
// Publishes magisros_msgs/OverrideRCIn: channels [roll, pitch, throttle, yaw] in us.
// magisros lets an override expire after 0.5 s (rc_override_timeout) and then falls back
// to centre sticks, or to a held drone_command / rpty if one exists. So if this node stops
// sending (stale input, crash), the drone hovers in altitude hold instead of flying away.
// That expiry is why this node uses rc/override and not the held rpty topic.
// Every value is a REQUIRED parameter (see config/magis_sim_drone1.yaml).
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <type_traits>
#include <utility>

#include "dpos_to_rpy/stick_mapping.hpp"
#include "geometry_msgs/msg/quaternion_stamped.hpp"
#include "magisros_msgs/msg/override_rc_in.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "trajectory_msgs/msg/multi_dof_joint_trajectory.hpp"

namespace
{
using geometry_msgs::msg::QuaternionStamped;
using magisros_msgs::msg::OverrideRCIn;
using nav_msgs::msg::Odometry;
using trajectory_msgs::msg::MultiDOFJointTrajectory;
namespace ctl = drone::control;

// OK TO HARDCODE: ROS stores quaternions as (x, y, z, w); Eigen's constructor takes (w, x, y, z).
Eigen::Matrix3d to_rotation(const geometry_msgs::msg::Quaternion & q)
{
  Eigen::Quaterniond e(q.w, q.x, q.y, q.z);
  if (e.norm() < ctl::kEpsilon) {throw std::invalid_argument("zero-length quaternion");}
  e.normalize();
  return e.toRotationMatrix();
}

double yaw_of(const Eigen::Matrix3d & R) {return std::atan2(R(1, 0), R(0, 0));}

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

// OverrideRCIn.channels may be generated as a fixed array or a vector: handle both.
template<typename T, typename = void>
struct has_resize : std::false_type {};
template<typename T>
struct has_resize<T, std::void_t<decltype(std::declval<T &>().resize(std::size_t{4}))>>
  : std::true_type {};

template<typename C>
void fill_channels(C & ch, const std::array<double, 4> & us)
{
  if constexpr (has_resize<C>::value) {ch.resize(us.size());}
  for (std::size_t i = 0; i < us.size(); ++i) {
    ch[i] = static_cast<typename C::value_type>(std::lround(us[i]));
  }
}
}  // namespace

class PlutoStickAdapter : public rclcpp::Node
{
public:
  explicit PlutoStickAdapter(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("pluto_stick_adapter", options)
  {
    load_parameters();
    create_interfaces();
    RCLCPP_INFO(
      get_logger(), "ready: %.1f Hz, %.1f us/deg tilt (max %.1f deg), output %s",
      rate_hz_, cfg_.tilt_us_per_deg, cfg_.max_tilt_deg, topic_rc_.c_str());
  }

private:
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

  void load_parameters()
  {
    rate_hz_ = require_positive("control.rate_hz", "stick output rate [Hz]");
    state_timeout_s_ = require_positive("control.state_timeout_s", "max odometry age [s]");
    setpoint_timeout_s_ = require_positive("control.setpoint_timeout_s", "max setpoint age [s]");
    command_timeout_s_ = require_positive("control.command_timeout_s", "max attitude command age [s]");

    world_frame_ = require<std::string>("frames.world", "world (ENU) frame id");
    body_frame_ = require<std::string>("frames.body", "body (FLU) frame id");

    cfg_.center_us = require<double>("sticks.center_us", "stick centre [us]");
    cfg_.min_us = require<double>("sticks.min_us", "lowest stick value [us]");
    cfg_.max_us = require<double>("sticks.max_us", "highest stick value [us]");
    cfg_.tilt_us_per_deg = require<double>("sticks.tilt_us_per_deg", "roll/pitch [us per deg]");
    cfg_.max_tilt_deg = require<double>("sticks.max_tilt_deg", "tilt clamp [deg]");
    cfg_.yaw_us_per_radps = require<double>("sticks.yaw_us_per_radps", "yaw [us per rad/s]");
    cfg_.yaw_kp = require<double>("sticks.yaw_kp", "turn rate per heading error [1/s]");
    cfg_.max_yaw_rate_radps = require<double>("sticks.max_yaw_rate_radps", "turn-rate clamp [rad/s]");
    cfg_.climb_us_per_mps = require<double>("sticks.climb_us_per_mps", "throttle [us per m/s]");
    cfg_.climb_min_offset_us = require<double>("sticks.climb_min_offset_us", "min throttle offset [us]");
    cfg_.climb_deadband_mps = require<double>("sticks.climb_deadband_mps", "climb deadband [m/s]");
    cfg_.z_kp = require<double>("sticks.z_kp", "climb rate per height error [1/s]");
    cfg_.max_climb_mps = require<double>("sticks.max_climb_mps", "climb-rate clamp [m/s]");
    ctl::validate(cfg_);

    topic_odom_ = require<std::string>("topics.odom", "odometry input");
    topic_setpoint_ = require<std::string>("topics.setpoint", "trajectory setpoint input");
    topic_attitude_ = require<std::string>("topics.attitude_cmd", "attitude command input");
    topic_rc_ = require<std::string>("topics.rc_override", "stick override output");

    odom_reliability_ = require<std::string>("qos.odom_reliability", "reliable | best_effort");
    odom_depth_ = require<int64_t>("qos.odom_depth", "odometry queue depth");
    input_reliability_ = require<std::string>("qos.input_reliability", "reliable | best_effort");
    input_depth_ = require<int64_t>("qos.input_depth", "setpoint/attitude queue depth");
    output_reliability_ = require<std::string>("qos.output_reliability", "reliable | best_effort");
    output_depth_ = require<int64_t>("qos.output_depth", "override queue depth");
  }

  void create_interfaces()
  {
    const auto odom_qos = make_qos(odom_reliability_, odom_depth_, "qos.odom");
    const auto in_qos = make_qos(input_reliability_, input_depth_, "qos.input");
    const auto out_qos = make_qos(output_reliability_, output_depth_, "qos.output");

    odom_sub_ = create_subscription<Odometry>(
      topic_odom_, odom_qos, [this](Odometry::ConstSharedPtr m) {
        if (m->header.frame_id != world_frame_ || m->child_frame_id != body_frame_) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000, "ignoring odometry '%s'->'%s'",
            m->header.frame_id.c_str(), m->child_frame_id.c_str());
          return;
        }
        odom_ = m;
      });
    setpoint_sub_ = create_subscription<MultiDOFJointTrajectory>(
      topic_setpoint_, in_qos, [this](MultiDOFJointTrajectory::ConstSharedPtr m) {
        if (m->points.empty() || m->points[0].transforms.empty() ||
        m->header.frame_id != world_frame_)
        {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "ignoring setpoint");
          return;
        }
        setpoint_ = m;
      });
    attitude_sub_ = create_subscription<QuaternionStamped>(
      topic_attitude_, in_qos, [this](QuaternionStamped::ConstSharedPtr m) {
        if (m->header.frame_id != world_frame_) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "ignoring attitude command");
          return;
        }
        attitude_ = m;
      });

    rc_pub_ = create_publisher<OverrideRCIn>(topic_rc_, out_qos);
    const auto period = std::chrono::nanoseconds(static_cast<int64_t>(1e9 / rate_hz_));
    timer_ = create_wall_timer(period, [this]() {step();});
  }

  void step()
  {
    if (!odom_ || !setpoint_ || !attitude_) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 2000, "waiting for odometry, setpoint and attitude command");
      return;
    }
    const rclcpp::Time t = now();
    auto age = [&t](const builtin_interfaces::msg::Time & s) {
        return (t - rclcpp::Time(s, t.get_clock_type())).seconds();
      };
    const double a_odom = age(odom_->header.stamp);
    const double a_sp = age(setpoint_->header.stamp);
    const double a_att = age(attitude_->header.stamp);
    if (a_odom > state_timeout_s_ || a_sp > setpoint_timeout_s_ || a_att > command_timeout_s_) {
      // Send NOTHING: magisros drops the override after 0.5 s -> centre sticks (hover).
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "stale input (odom %.2f s, setpoint %.2f s, attitude %.2f s): not overriding",
        a_odom, a_sp, a_att);
      return;
    }

    ctl::Sticks s{};
    try {
      const Eigen::Matrix3d R = to_rotation(odom_->pose.pose.orientation);
      const Eigen::Matrix3d R_d = to_rotation(attitude_->quaternion);
      const auto & pt = setpoint_->points[0];
      const double z_d = pt.transforms[0].translation.z;
      const double yaw_d = yaw_of(to_rotation(pt.transforms[0].rotation));
      s = ctl::compute_sticks(R_d, yaw_of(R), odom_->pose.pose.position.z, z_d, yaw_d, cfg_);
    } catch (const std::exception & e) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "not overriding: %s", e.what());
      return;
    }

    OverrideRCIn out;
    // Channel order [roll, pitch, throttle, yaw], per the Magis README (section 5).
    fill_channels(out.channels, std::array<double, 4>{s.roll_us, s.pitch_us, s.throttle_us, s.yaw_us});
    rc_pub_->publish(out);

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "sticks roll %.0f pitch %.0f thr %.0f yaw %.0f  (tilt r %.1f p %.1f deg, climb %.2f m/s)",
      s.roll_us, s.pitch_us, s.throttle_us, s.yaw_us, s.roll_deg, s.pitch_deg, s.climb_mps);
  }

  ctl::StickConfig cfg_{};
  double rate_hz_{}, state_timeout_s_{}, setpoint_timeout_s_{}, command_timeout_s_{};
  std::string world_frame_, body_frame_;
  std::string topic_odom_, topic_setpoint_, topic_attitude_, topic_rc_;
  std::string odom_reliability_, input_reliability_, output_reliability_;
  int64_t odom_depth_{}, input_depth_{}, output_depth_{};

  Odometry::ConstSharedPtr odom_;
  MultiDOFJointTrajectory::ConstSharedPtr setpoint_;
  QuaternionStamped::ConstSharedPtr attitude_;

  rclcpp::Subscription<Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<MultiDOFJointTrajectory>::SharedPtr setpoint_sub_;
  rclcpp::Subscription<QuaternionStamped>::SharedPtr attitude_sub_;
  rclcpp::Publisher<OverrideRCIn>::SharedPtr rc_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    rclcpp::spin(std::make_shared<PlutoStickAdapter>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("pluto_stick_adapter"), "startup failed: %s", e.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
