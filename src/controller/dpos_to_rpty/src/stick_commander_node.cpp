// Turns the controller's desired attitude into Pluto/MagisV2 stick values [us] and sends them
// on one of two outputs (output.mode):
//   rpty         magisros_msgs/Rpty on /droneK/rpty. HELD by magisros until the next message,
//                so this node RELEASES it (all four channels 0) whenever it stops commanding:
//                stale or invalid input, Ctrl-C / SIGTERM, normal exit. A hard crash or kill -9
//                cannot release it: keep the disarm command ready.
//   rc_override  magisros_msgs/OverrideRCIn on /droneK/magisros/rc/override. Expires after 0.5 s
//                by itself, so a crash falls back to centre sticks (hover in altitude hold).
// Either way, stopping means centre sticks + altitude hold = hover.
// Every value is a REQUIRED parameter (see config/magis_sim.yaml).
// One instance per drone, in that drone's namespace; topics in the YAML are relative.
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <memory>
#include <thread>
#include <string>
#include <type_traits>
#include <utility>

#include "dpos_to_rpty/ros_common.hpp"
#include "dpos_to_rpty/attitude_to_sticks.hpp"
#include "geometry_msgs/msg/quaternion_stamped.hpp"
#include "magisros_msgs/msg/override_rc_in.hpp"
#include "magisros_msgs/msg/rpty.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "trajectory_msgs/msg/multi_dof_joint_trajectory.hpp"

namespace
{
using geometry_msgs::msg::QuaternionStamped;
using magisros_msgs::msg::OverrideRCIn;
using magisros_msgs::msg::Rpty;
using nav_msgs::msg::Odometry;
using trajectory_msgs::msg::MultiDOFJointTrajectory;
namespace ctl = drone::control;

using drone::ros::make_qos;
using drone::ros::to_rotation;
using drone::ros::yaw_of;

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

class StickCommanderNode : public rclcpp::Node
{
public:
  explicit StickCommanderNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("stick_commander", options)
  {
    load_parameters();
    create_interfaces();
    RCLCPP_INFO(
      get_logger(), "ready: %.1f Hz, %.1f us/deg tilt (max %.1f deg), body '%s', output %s on %s",
      rate_hz_, cfg_.tilt_us_per_deg, cfg_.max_tilt_deg, body_frame_.c_str(), output_mode_.c_str(),
      rclcpp::expand_topic_or_service_name(use_rpty_ ? topic_rpty_ : topic_rc_, get_name(), get_namespace()).c_str());
  }

  ~StickCommanderNode() override {release("node shutting down");}

  // rpty only: send all-zero (= release every channel) once, if we are currently holding it.
  void release(const char * why)
  {
    if (!use_rpty_ || !holding_rpty_ || !rpty_pub_) {return;}
    rpty_pub_->publish(Rpty{});   // all fields 0
    holding_rpty_ = false;
    RCLCPP_WARN(get_logger(), "released rpty (%s): centre sticks, altitude hold", why);
  }

private:
  // Thin wrappers so the parameter list below reads the same as in position_controller_node.
  template<typename T>
  T require(const std::string & name, const std::string & description)
  {
    return drone::ros::Params(*this).require<T>(name, description);
  }

  double require_positive(const std::string & name, const std::string & description)
  {
    return drone::ros::Params(*this).require_positive(name, description);
  }

  void load_parameters()
  {
    rate_hz_ = require_positive("control.rate_hz", "stick output rate [Hz]");
    state_timeout_s_ = require_positive("control.state_timeout_s", "max odometry age [s]");
    setpoint_timeout_s_ = require_positive("control.setpoint_timeout_s", "max setpoint age [s]");
    command_timeout_s_ = require_positive("control.command_timeout_s", "max attitude command age [s]");

    // "{ns}" is replaced by this node's namespace (e.g. "{ns}/base_link" -> "drone2/base_link")
    world_frame_ = drone::ros::Params(*this).require_frame("frames.world", "world (ENU) frame id");
    body_frame_ = drone::ros::Params(*this).require_frame("frames.body", "body (FLU) frame id");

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
    topic_rc_ = require<std::string>("topics.rc_override", "stick override output (rc_override)");
    topic_rpty_ = require<std::string>("topics.rpty", "held stick output (rpty)");
    output_mode_ = require<std::string>("output.mode", "'rpty' or 'rc_override'");
    if (output_mode_ != "rpty" && output_mode_ != "rc_override") {
      throw std::invalid_argument("output.mode must be 'rpty' or 'rc_override'");
    }
    use_rpty_ = output_mode_ == "rpty";
    use_climb_feedforward_ = require<bool>(
      "control.use_climb_feedforward", "add the setpoint's vertical velocity to the climb rate");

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

    if (use_rpty_) {
      rpty_pub_ = create_publisher<Rpty>(topic_rpty_, out_qos);
    } else {
      rc_pub_ = create_publisher<OverrideRCIn>(topic_rc_, out_qos);
    }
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
      // rc_override: send NOTHING, magisros drops it after 0.5 s -> centre sticks (hover).
      // rpty: it would be held forever, so release it now.
      release("stale input");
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
      const double vz_d = (use_climb_feedforward_ && !pt.velocities.empty()) ?
        pt.velocities[0].linear.z : 0.0;
      s = ctl::compute_sticks(
        R_d, yaw_of(R), odom_->pose.pose.position.z, z_d, vz_d, yaw_d, cfg_);
    } catch (const std::exception & e) {
      release("invalid input");
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "not overriding: %s", e.what());
      return;
    }

    if (use_rpty_) {
      // compute_sticks clamps to [min_us, max_us] and validate() requires min_us > 0,
      // so a commanded channel can never be 0 (= release).
      Rpty out;
      out.roll = static_cast<uint16_t>(std::lround(s.roll_us));
      out.pitch = static_cast<uint16_t>(std::lround(s.pitch_us));
      out.throttle = static_cast<uint16_t>(std::lround(s.throttle_us));
      out.yaw = static_cast<uint16_t>(std::lround(s.yaw_us));
      rpty_pub_->publish(out);
      holding_rpty_ = true;
    } else {
      OverrideRCIn out;
      // Channel order [roll, pitch, throttle, yaw], per the Magis README (section 5).
      fill_channels(
        out.channels, std::array<double, 4>{s.roll_us, s.pitch_us, s.throttle_us, s.yaw_us});
      rc_pub_->publish(out);
    }

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "sticks roll %.0f pitch %.0f thr %.0f yaw %.0f  (tilt r %.1f p %.1f deg, climb %.2f m/s)",
      s.roll_us, s.pitch_us, s.throttle_us, s.yaw_us, s.roll_deg, s.pitch_deg, s.climb_mps);
  }

  ctl::StickConfig cfg_{};
  double rate_hz_{}, state_timeout_s_{}, setpoint_timeout_s_{}, command_timeout_s_{};
  std::string world_frame_, body_frame_;
  std::string topic_odom_, topic_setpoint_, topic_attitude_, topic_rc_, topic_rpty_, output_mode_;
  bool use_rpty_{}, use_climb_feedforward_{}, holding_rpty_{false};
  std::string odom_reliability_, input_reliability_, output_reliability_;
  int64_t odom_depth_{}, input_depth_{}, output_depth_{};

  Odometry::ConstSharedPtr odom_;
  MultiDOFJointTrajectory::ConstSharedPtr setpoint_;
  QuaternionStamped::ConstSharedPtr attitude_;

  rclcpp::Subscription<Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<MultiDOFJointTrajectory>::SharedPtr setpoint_sub_;
  rclcpp::Subscription<QuaternionStamped>::SharedPtr attitude_sub_;
  rclcpp::Publisher<OverrideRCIn>::SharedPtr rc_pub_;
  rclcpp::Publisher<Rpty>::SharedPtr rpty_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

namespace
{
std::atomic<bool> g_stop{false};
void on_signal(int) {g_stop = true;}
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  // Handle Ctrl-C / SIGTERM ourselves: rclcpp's handler shuts the context down at once, and a
  // shut-down node can no longer publish the rpty release.
  rclcpp::uninstall_signal_handlers();
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);

  int exit_code = 0;
  try {
    auto node = std::make_shared<StickCommanderNode>();
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(node);
    while (rclcpp::ok() && !g_stop) {
      exec.spin_once(std::chrono::milliseconds(50));
    }
    node->release("shutdown signal");
    // OK TO HARDCODE: give the middleware a moment to deliver the release before exiting.
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("stick_commander"), "startup failed: %s", e.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
