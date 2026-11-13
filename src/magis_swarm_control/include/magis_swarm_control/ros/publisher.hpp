#pragma once
// Everything that goes OUT of the node: service calls, rpty sticks, the tracking topic, the terminal log
// and the per-drone flight-log CSVs.
#include <cmath>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <magisros_msgs/msg/rpty.hpp>
#include <magisros_msgs/srv/set_mode.hpp>
#include <magisros_msgs/srv/take_off.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include "magis_swarm_control/ros/params.hpp"
#include "magis_swarm_control/utils/mission_types.hpp"
#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

struct DroneClients {  // one drone's ROS handles (types as magisros really declares them)
  rclcpp::Publisher<magisros_msgs::msg::Rpty>::SharedPtr rpty;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr tracking;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr arm;
  rclcpp::Client<magisros_msgs::srv::TakeOff>::SharedPtr take_off;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr land;
  rclcpp::Client<magisros_msgs::srv::SetMode>::SharedPtr set_mode;
};

struct TrackingSample {  // one drone, one tick (what the tracking topic carries)
  double stamp = 0.0;  // s
  Vec3 ref_position = Vec3::Zero(), ref_velocity = Vec3::Zero();
  Vec3 position = Vec3::Zero(), velocity = Vec3::Zero();
  double ref_yaw = 0.0, yaw = 0.0;  // rad
};

struct ErrorStats {  // running RMS / max of one error signal
  double sum_sq = 0.0, max = 0.0;
  long count = 0;
  // adds one error value to the statistics
  void add(double e) {
    sum_sq += e * e;
    if (e > max) max = e;
    ++count;
  }
  // root mean square of the errors added since the last reset
  double rms() const { return count > 0 ? std::sqrt(sum_sq / static_cast<double>(count)) : 0.0; }
  // starts the statistics again
  void reset() { *this = ErrorStats(); }
};

// One CSV per drone in <flight_log_dir>/<run time>/, opened at the drone's first ACTIVE tick.
class TrackingRecorder {
 public:
  TrackingRecorder(const std::string& base_dir, const std::vector<std::string>& drone_names,
                   std::string* error);  // error filled (and ok() false) if the directory cannot be made
  bool ok() const { return ok_; }
  const std::string& runDir() const { return run_dir_; }
  void write(size_t drone, const std::string& row, double now);  // opens the file on first use
  void flushIfDue(double now);                                   // at most once per second

 private:
  bool ok_ = false;
  std::string run_dir_;
  std::vector<std::string> names_;
  std::vector<std::ofstream> files_;
  double last_flush_ = -1.0;
};

class Publisher {
 public:
  Publisher(rclcpp::Node& node, const SwarmControlParams& params, const std::vector<DroneTopics>& topics);

  // Fire the requested service calls. Never waits: replies arrive on the executor thread and are queued.
  void send(const std::vector<ActionRequest>& actions, double now);

  // Hand the replies received since the last call to the tick (empties the queue).
  std::vector<ActionResult> takeResults();

  // One Rpty per drone: release -> all four 0 (once, magisros takes the sticks), else the sticks of an ACTIVE drone.
  void publishSticks(const std::vector<AttitudeThrustCommand>& cmds, const std::vector<bool>& active);

  // Tracking topic (decimated), RMS / max line every tracking_log_period, flight-log CSV rows (ACTIVE drones only).
  void record(const SwarmSnapshot& snap, const std::vector<DesiredState>& desired,
              const std::vector<ControllerDebug>& debug, const std::vector<ControllerState>& controller,
              SwarmState swarm, const std::vector<FlightState>& flights, double now);

  // Print log lines (multi-line strings are split). ERROR / WARN in the text picks the log level.
  void log(const std::vector<std::string>& lines);

 private:
  struct ReplyQueue {  // shared with the callbacks, so a late reply never touches a destroyed Publisher
    std::mutex mutex;
    std::vector<ActionResult> results;
    void push(ActionResult result);
  };

  void pushNow(DroneId drone, DroneAction action, bool success, const std::string& message);
  // async call of any service whose response has `success` and `message`
  template <typename Srv>
  void callService(DroneId drone, DroneAction action, const typename rclcpp::Client<Srv>::SharedPtr& client,
                   std::shared_ptr<typename Srv::Request> request);
  void publishRelease(DroneId drone);

  rclcpp::Node& node_;
  DebugParams debug_;
  double control_rate_;
  std::vector<DroneClients> clients_;
  std::vector<std::string> names_;
  std::shared_ptr<ReplyQueue> queue_;

  // record() state
  std::vector<ErrorStats> pos_stats_, vel_stats_;
  std::vector<long> tick_;
  double t0_ = -1.0;        // clock at the first record(): CSV time counts from here
  double last_now_ = 0.0;
  double last_report_ = -1.0;
  std::unique_ptr<TrackingRecorder> recorder_;
};

}  // namespace magis_swarm_control
