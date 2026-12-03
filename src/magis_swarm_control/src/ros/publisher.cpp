#include "magis_swarm_control/ros/publisher.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <limits>
#include <sstream>
#include <utility>

namespace magis_swarm_control {

namespace {
const char* const CSV_HEADER =
    "t,drone_id,swarm_state,drone_state,x,y,z,vx,vy,vz,roll,pitch,yaw,x_d,y_d,z_d,vx_d,vy_d,vz_d,yaw_d,"
    "cmd_roll_deg,cmd_pitch_deg,cmd_yaw_deg,cmd_yaw_rate_deg_s\n";

// digits of a drone name, drone3 -> 3
// "drone3" -> "3" (the drone number written in the CSV)
std::string droneNumber(const std::string& name) {
  size_t i = name.find_first_of("0123456789");
  return i == std::string::npos ? name : name.substr(i);
}
}  // namespace

// ------------------------------------------------------------------------ TrackingRecorder

// makes the folder flight_log_dir/<date_time>/ for this run; ok() is false if it cannot be created
TrackingRecorder::TrackingRecorder(const std::string& base_dir, const std::vector<std::string>& drone_names,
                                   std::string* error)
    : names_(drone_names), files_(drone_names.size()) {
  char stamp[32];
  const std::time_t wall = std::time(nullptr);
  std::tm tm_buf{};
  localtime_r(&wall, &tm_buf);
  std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", &tm_buf);
  std::error_code ec;
  const std::filesystem::path dir = std::filesystem::path(base_dir) / stamp;
  std::filesystem::create_directories(dir, ec);
  if (ec) {
    if (error) *error = "cannot create flight-log directory " + dir.string() + ": " + ec.message();
    return;
  }
  run_dir_ = dir.string();
  ok_ = true;
}

// adds one row to a drone's csv, opening the file and writing the header on first use
void TrackingRecorder::write(size_t drone, const std::string& row, double now) {
  if (!ok_ || drone >= files_.size()) return;
  std::ofstream& f = files_[drone];
  if (!f.is_open()) {
    f.open(run_dir_ + "/" + names_[drone] + ".csv", std::ios::out | std::ios::trunc);
    if (!f.is_open()) return;
    f << CSV_HEADER;
  }
  f << row;
  (void)now;
}

// saves the csv files to disk, at most once per second
void TrackingRecorder::flushIfDue(double now) {
  if (!ok_ || (last_flush_ >= 0.0 && now >= last_flush_ && now - last_flush_ < 1.0)) return;
  last_flush_ = now;
  for (auto& f : files_)
    if (f.is_open()) f.flush();
}

// ------------------------------------------------------------------------ Publisher

// stores a service reply (called from the reply thread) until the next tick collects it
void Publisher::ReplyQueue::push(ActionResult result) {
  std::lock_guard<std::mutex> lock(mutex);
  results.push_back(std::move(result));
}

// creates the rpty publisher and the arm / take_off / land / set_mode clients of every drone, and the flight log writer if enabled
Publisher::Publisher(rclcpp::Node& node, const SwarmControlParams& params, const std::vector<DroneTopics>& topics)
    : node_(node),
      debug_(params.debug),
      control_rate_(params.mission.control_rate),
      queue_(std::make_shared<ReplyQueue>()) {
  clients_.reserve(topics.size());
  for (const DroneTopics& t : topics) {
    DroneClients c;
    c.rpty = node_.create_publisher<magisros_msgs::msg::Rpty>(t.rpty, 10);
    if (debug_.publish_tracking)
      c.tracking = node_.create_publisher<std_msgs::msg::Float64MultiArray>(t.tracking, 10);
    c.arm = node_.create_client<std_srvs::srv::SetBool>(t.srv_arm);
    c.take_off = node_.create_client<magisros_msgs::srv::TakeOff>(t.srv_take_off);
    c.land = node_.create_client<std_srvs::srv::SetBool>(t.srv_land);
    c.set_mode = node_.create_client<magisros_msgs::srv::SetMode>(t.srv_set_mode);
    clients_.push_back(std::move(c));
    names_.push_back(t.name);
  }
  pos_stats_.assign(topics.size(), ErrorStats());
  vel_stats_.assign(topics.size(), ErrorStats());
  tick_.assign(topics.size(), 0);

  if (debug_.flight_log_enabled) {
    std::string error;
    recorder_ = std::make_unique<TrackingRecorder>(debug_.flight_log_dir, names_, &error);
    if (recorder_->ok()) {
      RCLCPP_INFO(node_.get_logger(), "flight log: %s", recorder_->runDir().c_str());
    } else {
      RCLCPP_WARN(node_.get_logger(), "flight log disabled: %s", error.c_str());
      recorder_.reset();
    }
  }
}

// stores a result right away without calling a service, e.g. 'service not available'
void Publisher::pushNow(DroneId drone, DroneAction action, bool success, const std::string& message) {
  ActionResult r;
  r.drone = drone;
  r.action = action;
  r.success = success;
  r.message = message;
  r.stamp = node_.now().seconds();
  queue_->push(std::move(r));
}

// sends one service request without waiting: if the server is not there a failure is stored at once, otherwise the reply callback stores the result later
template <typename Srv>
void Publisher::callService(DroneId drone, DroneAction action,
                            const typename rclcpp::Client<Srv>::SharedPtr& client,
                            std::shared_ptr<typename Srv::Request> request) {
  if (!client->wait_for_service(std::chrono::seconds(0))) {  // returns at once, never blocks the tick
    pushNow(drone, action, false, "service not available");
    return;
  }
  std::shared_ptr<ReplyQueue> queue = queue_;
  rclcpp::Node* node = &node_;
  client->async_send_request(
      request, [queue, node, drone, action](typename rclcpp::Client<Srv>::SharedFuture future) {
        ActionResult r;
        r.drone = drone;
        r.action = action;
        r.stamp = node->now().seconds();
        auto response = future.get();
        r.success = response->success;
        r.message = response->message;
        queue->push(std::move(r));
      });
}

// sends the all-zero rpty message: magisros takes the sticks back and the firmware holds level and altitude
void Publisher::publishRelease(DroneId drone) {
  magisros_msgs::msg::Rpty msg;  // all four fields 0 = release the override completely
  msg.roll = msg.pitch = msg.throttle = msg.yaw = 0;
  clients_[drone].rpty->publish(msg);
}

// turns the mission's requests (arm, disarm, land, take_off, set_mode, release) into service calls
void Publisher::send(const std::vector<ActionRequest>& actions, double /*now*/) {
  for (const ActionRequest& a : actions) {
    if (a.drone < 0 || a.drone >= static_cast<int>(clients_.size())) {
      pushNow(a.drone, a.action, false, "unknown drone id");
      continue;
    }
    const DroneClients& c = clients_[a.drone];
    switch (a.action) {
      case DroneAction::ARM:
      case DroneAction::DISARM: {
        auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
        request->data = (a.action == DroneAction::ARM);
        callService<std_srvs::srv::SetBool>(a.drone, a.action, c.arm, request);
        break;
      }
      case DroneAction::LAND: {
        auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
        request->data = true;
        callService<std_srvs::srv::SetBool>(a.drone, a.action, c.land, request);
        break;
      }
      case DroneAction::TAKE_OFF: {
        auto request = std::make_shared<magisros_msgs::srv::TakeOff::Request>();
        request->altitude = static_cast<float>(a.value);  // metres above the start point (h - z0)
        callService<magisros_msgs::srv::TakeOff>(a.drone, a.action, c.take_off, request);
        break;
      }
      case DroneAction::SET_MODE_ANGLE:
      case DroneAction::SET_MODE_ALTHOLD: {
        auto request = std::make_shared<magisros_msgs::srv::SetMode::Request>();
        request->mode = (a.action == DroneAction::SET_MODE_ANGLE) ? "ANGLE" : "ALTHOLD";
        callService<magisros_msgs::srv::SetMode>(a.drone, a.action, c.set_mode, request);
        break;
      }
      case DroneAction::RELEASE:
        publishRelease(a.drone);
        pushNow(a.drone, a.action, true, "released");
        break;
    }
  }
}

// hands the service replies collected since the last tick to the mission and empties the queue
std::vector<ActionResult> Publisher::takeResults() {
  std::vector<ActionResult> out;
  std::lock_guard<std::mutex> lock(queue_->mutex);
  out.swap(queue_->results);
  return out;
}

// sends roll, pitch, throttle, yaw to /droneK/rpty for every active drone, and the release message for a drone going back to idle
void Publisher::publishSticks(const std::vector<AttitudeThrustCommand>& cmds, const std::vector<bool>& active) {
  for (size_t i = 0; i < clients_.size() && i < cmds.size(); ++i) {
    if (cmds[i].release) {
      publishRelease(static_cast<DroneId>(i));
    } else if (i < active.size() && active[i]) {
      magisros_msgs::msg::Rpty msg;
      msg.roll = static_cast<uint16_t>(cmds[i].roll_us);
      msg.pitch = static_cast<uint16_t>(cmds[i].pitch_us);
      msg.throttle = static_cast<uint16_t>(cmds[i].throttle_us);
      msg.yaw = static_cast<uint16_t>(cmds[i].yaw_us);
      clients_[i].rpty->publish(msg);
    }
  }
}

// per active drone: adds its error to the statistics, publishes the tracking topic and writes a csv row
// every tracking_log_period s prints the rms and max error line
void Publisher::record(const SwarmSnapshot& snap, const std::vector<DesiredState>& desired,
                       const std::vector<ControllerDebug>& debug, const std::vector<ControllerState>& controller,
                       SwarmState swarm, const std::vector<FlightState>& flights, double now) {
  if (t0_ < 0.0 || now < last_now_) t0_ = now;  // first call, or the clock was reset (Gazebo relaunched)
  last_now_ = now;
  if (last_report_ < 0.0 || now < last_report_) last_report_ = now;

  const long every = std::max<long>(1, std::lround(control_rate_ / std::max(debug_.tracking_publish_rate, 1e-6)));
  const size_t n = std::min({clients_.size(), snap.drones.size(), desired.size(), controller.size()});
  for (size_t i = 0; i < n; ++i) {
    if (controller[i] != ControllerState::ACTIVE) continue;
    const DroneState& s = snap.drones[i];
    const ReferencePoint& ref = desired[i].ref;

    pos_stats_[i].add((ref.position - s.position).norm());
    vel_stats_[i].add((ref.velocity - s.velocity).norm());

    if (clients_[i].tracking && tick_[i]++ % every == 0) {
      std_msgs::msg::Float64MultiArray msg;
      msg.data = {now,
                  ref.position.x(), ref.position.y(), ref.position.z(),
                  s.position.x(), s.position.y(), s.position.z(),
                  ref.velocity.x(), ref.velocity.y(), ref.velocity.z(),
                  s.velocity.x(), s.velocity.y(), s.velocity.z(),
                  ref.yaw, s.yaw};
      // 15..18, for the drone pane of swarm_controller.sh: m inside the camera view (NaN: none), the nearest other drone (its id,
      // -1: none) and its centre distance (m, 3-D), the low level's limit flags (LimitBit). analyze.py reads only 0..14.
      double nearest = -1.0, gap = std::numeric_limits<double>::quiet_NaN();
      for (size_t j = 0; j < snap.drones.size() && j < names_.size(); ++j) {
        if (j == i || snap.drones[j].stamp < 0.0) continue;
        const double d = (snap.drones[j].position - s.position).norm();
        if (!(d >= gap)) {
          gap = d;
          const std::string& nm = names_[j];
          const size_t k = nm.find_first_of("0123456789");
          nearest = k == std::string::npos ? static_cast<double>(j) : std::stod(nm.substr(k));
        }
      }
      const double view = i < debug.size() ? debug[i].view_depth : std::numeric_limits<double>::quiet_NaN();
      const double limits = i < debug.size() ? static_cast<double>(debug[i].limits) : 0.0;
      msg.data.insert(msg.data.end(), {view, nearest, gap, limits});
      clients_[i].tracking->publish(msg);
    }

    if (recorder_) {
      const ControllerDebug dbg = i < debug.size() ? debug[i] : ControllerDebug();
      std::ostringstream row;
      row.precision(6);
      row << (now - t0_) << ',' << droneNumber(names_[i]) << ',' << toString(swarm) << ','
          << (i < flights.size() ? toString(flights[i]) : "") << ','
          << s.position.x() << ',' << s.position.y() << ',' << s.position.z() << ','
          << s.velocity.x() << ',' << s.velocity.y() << ',' << s.velocity.z() << ','
          << s.roll << ',' << s.pitch << ',' << s.yaw << ','
          << ref.position.x() << ',' << ref.position.y() << ',' << ref.position.z() << ','
          << ref.velocity.x() << ',' << ref.velocity.y() << ',' << ref.velocity.z() << ',' << ref.yaw << ','
          << dbg.roll_deg << ',' << dbg.pitch_deg << ',' << dbg.yaw_deg << ',' << dbg.yaw_rate_deg_s << '\n';
      recorder_->write(i, row.str(), now);
    }
  }
  if (recorder_) recorder_->flushIfDue(now);

  // RMS / max summary in the terminal
  if (debug_.tracking_log_period > 0.0 && now - last_report_ >= debug_.tracking_log_period) {
    last_report_ = now;
    std::vector<std::string> lines;
    for (size_t i = 0; i < pos_stats_.size(); ++i) {
      if (pos_stats_[i].count == 0) continue;
      char buf[200];
      std::snprintf(buf, sizeof(buf),
                    "[TRACK] %s pos err rms %.3f max %.3f m | vel err rms %.2f max %.2f m/s | n=%ld",
                    names_[i].c_str(), pos_stats_[i].rms(), pos_stats_[i].max, vel_stats_[i].rms(),
                    vel_stats_[i].max, pos_stats_[i].count);
      lines.push_back(buf);
      pos_stats_[i].reset();
      vel_stats_[i].reset();
    }
    log(lines);
  }
}

// prints the mission's text: a line with ERROR as an error, WARN as a warning, anything else as info
void Publisher::log(const std::vector<std::string>& lines) {
  for (const std::string& block : lines) {
    std::istringstream stream(block);
    std::string line;
    while (std::getline(stream, line)) {
      if (line.empty()) continue;
      if (line.find("ERROR") != std::string::npos) {
        RCLCPP_ERROR(node_.get_logger(), "%s", line.c_str());
      } else if (line.find("WARN") != std::string::npos) {
        RCLCPP_WARN(node_.get_logger(), "%s", line.c_str());
      } else {
        RCLCPP_INFO(node_.get_logger(), "%s", line.c_str());
      }
    }
  }
}

}  // namespace magis_swarm_control
