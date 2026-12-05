#include "magis_swarm_control/ros/subscriber.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <iostream>
#include <sstream>

#include "magis_swarm_control/utils/math_utils.hpp"

namespace magis_swarm_control {

namespace {

// upper case copy of a text
std::string upper(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return std::toupper(c); });
  return s;
}

// lower case copy of a text
std::string lower(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return std::tolower(c); });
  return s;
}

// reads a whole number from text, false if the text is not a number
bool toInt(const std::string& s, int& v) {
  try {
    std::size_t n = 0;
    v = std::stoi(s, &n);
    return n == s.size();
  } catch (...) {
    return false;
  }
}

// reads a decimal number from text, false if the text is not a number
bool toDouble(const std::string& s, double& v) {
  try {
    std::size_t n = 0;
    v = std::stod(s, &n);
    return n == s.size();
  } catch (...) {
    return false;
  }
}

}  // namespace

// turns one typed line (ARM, TAKEOFF [h], FORMATION n circle [radius]|line [gap] [angle], WAVE, STOP, LAND, KILL [id], STATUS, GOTO) into an OperatorCommand
// sets error and returns false if the line is wrong; only reads text, changes no state
bool parseCommand(const std::string& line, double now, OperatorCommand& out, std::string& error) {
  std::istringstream in(line);
  std::vector<std::string> w;
  for (std::string t; in >> t;) w.push_back(t);
  if (w.empty()) {
    error = "empty line";
    return false;
  }
  OperatorCommand cmd;
  cmd.stamp = now;
  const std::string word = upper(w[0]);
  const std::size_t nargs = w.size() - 1;
  auto usage = [&](const char* text) {
    error = std::string("usage: ") + text;
    return false;
  };

  if (word == "ARM" || word == "STOP" || word == "LAND" || word == "STATUS") {
    if (nargs != 0) return usage((word + " (no arguments)").c_str());
    cmd.type = word == "ARM"      ? OperatorCommandType::ARM
               : word == "STOP"   ? OperatorCommandType::STOP
               : word == "LAND"   ? OperatorCommandType::LAND
                                  : OperatorCommandType::STATUS;
  } else if (word == "WAVE") {   // WAVE [k] = the formation wave; WAVE bob|circle [values] = one drone alone
    cmd.type = OperatorCommandType::WAVE;
    const char* text = "WAVE [k [v]]   or   WAVE spin [v] [laps]   or   WAVE bob [height_m] [s_per_cycle] [cycles]   or   WAVE circle [radius_m] [s_per_lap] [laps]";
    if (nargs > 4) return usage(text);
    double k = 0.0;
    if (nargs >= 1 && toDouble(w[1], k)) {   // WAVE k [v]: the formation wave; circular: omega_z = k (N/2) omega, ring speed factor v; line: phase step k x, period / v
      if (nargs > 2) return usage(text);
      if (!(k > 0.0) || !std::isfinite(k)) {
        error = "WAVE k must be a number > 0 (circle: omega_z = k (N/2) omega, line: k x the phase step), got '" + w[1] + "'";
        return false;
      }
      cmd.z_k = k;
      cmd.k_given = true;
      if (nargs == 2) {
        double v = 0.0;
        if (!toDouble(w[2], v) || !(v > 0.0) || !std::isfinite(v)) {
          error = "WAVE k v: the speed factor v must be a number > 0 (circle: 1 = the fastest the drones follow, line: period / v), got '" + w[2] + "'";
          return false;
        }
        cmd.speed = v;
        cmd.speed_given = true;
      }
    } else if (nargs >= 1 && lower(w[1]) == "spin") {   // WAVE spin [v] [laps]: the circle formation turns, heights fixed
      if (nargs > 3) return usage(text);
      cmd.spin = true;
      if (nargs >= 2) {
        double v = 0.0;
        if (!toDouble(w[2], v) || !(v > 0.0) || !std::isfinite(v)) {
          error = "WAVE spin v: the speed factor v must be a number > 0 (1 = wave.ring_omega), got '" + w[2] + "'";
          return false;
        }
        cmd.speed = v;
        cmd.speed_given = true;
      }
      if (nargs == 3 && (!toInt(w[3], cmd.spin_laps) || cmd.spin_laps < 1)) {
        error = "WAVE spin v laps: the number of laps must be a whole number >= 1, got '" + w[3] + "'";
        return false;
      }
    } else if (nargs >= 1) {
      cmd.shape = lower(w[1]);
      if (cmd.shape != "bob" && cmd.shape != "circle" && cmd.shape != "linear") return usage(text);
      if (cmd.shape == "linear" && nargs > 1) return usage(text);
      for (std::size_t i = 2; i < w.size(); ++i) {
        double v = 0.0;
        int n = 0;
        const bool count = i == 4;   // the third value is a number of cycles / laps
        if (count ? (!toInt(w[i], n) || n < 1) : (!toDouble(w[i], v) || v <= 0.0)) {
          error = std::string("WAVE ") + cmd.shape + ": " + (count ? "the number of cycles / laps must be a whole number >= 1" : "values must be numbers > 0") +
                  ", got '" + w[i] + "'";
          return false;
        }
        cmd.values.push_back(count ? n : v);
      }
    }
  } else if (word == "TAKEOFF") {
    cmd.type = OperatorCommandType::TAKEOFF;
    if (nargs > 1) return usage("TAKEOFF [height_m]");
    if (nargs == 1) {
      double h = 0.0;
      if (!toDouble(w[1], h) || h <= 0.0) {
        error = "TAKEOFF height must be a number > 0 (metres), got '" + w[1] + "'";
        return false;
      }
      cmd.height = h;
    }
  } else if (word == "FORMATION") {
    cmd.type = OperatorCommandType::FORMATION;
    if (nargs < 2 || nargs > 4) return usage("FORMATION <n> circle [radius_m]  |  FORMATION <n> line [gap_m] [angle_deg]");
    int n = 0;
    if (!toInt(w[1], n) || n < 1) {
      error = "FORMATION n must be an integer >= 1, got '" + w[1] + "'";
      return false;
    }
    const std::string shape = lower(w[2]);
    if (shape != "circle" && shape != "line") {
      error = "unknown shape '" + w[2] + "' (circle | line)";
      return false;
    }
    if (nargs == 4 && shape != "line") {
      error = "FORMATION circle takes only a radius (an angle is for a line: FORMATION <n> line [gap_m] [angle_deg])";
      return false;
    }
    if (nargs >= 3) {   // FORMATION <n> circle <radius> | line <gap>: replaces the one formation.spacing gives
      double r = 0.0;
      const char* what = shape == "circle" ? "circle radius" : "line gap";
      // a line with an angle may take gap 0 = formation.spacing
      const bool zero_ok = shape == "line" && nargs == 4;
      if (!toDouble(w[3], r) || r < 0.0 || (r == 0.0 && !zero_ok)) {
        error = std::string("FORMATION ") + what + " must be a number > 0 (metres)" + (zero_ok ? " or 0 (= formation.spacing)" : "") +
                ", got '" + w[3] + "'";
        return false;
      }
      cmd.radius = r;   // circle: ring radius, line: neighbour gap (centre to centre)
    }
    if (nargs == 4) {   // FORMATION <n> line <gap> <angle>: direction of the line from +x, counter-clockwise, degrees
      double a = 0.0;
      if (!toDouble(w[4], a) || !std::isfinite(a)) {
        error = "FORMATION line angle must be a number (degrees from +x, counter-clockwise), got '" + w[4] + "'";
        return false;
      }
      cmd.angle_deg = a;
    }
    cmd.num_drones = n;
    cmd.shape = shape;
  } else if (word == "GOTO") {   // test command: one drone in HOVER flies to a point, or to where another drone is
    cmd.type = OperatorCommandType::GOTO;
    auto number = [](std::string t) {   // "2" or "drone2"
      if (t.size() > 5 && (t.rfind("drone", 0) == 0 || t.rfind("DRONE", 0) == 0)) t = t.substr(5);
      return t;
    };
    int a = 0, b = 0;
    if (nargs == 3 || nargs == 4) {
      double x = 0, y = 0, z = 0;
      if (nargs != 4 || !toInt(number(w[1]), a) || !toDouble(w[2], x) || !toDouble(w[3], y) || !toDouble(w[4], z))
        return usage("GOTO <drone> <x> <y> <z>   or   GOTO <drone a> <drone b>");
      cmd.target = a;
      cmd.point = Vec3(x, y, z);
      cmd.has_point = true;
    } else {
      if (nargs != 2 || !toInt(number(w[1]), a) || !toInt(number(w[2]), b)) return usage("GOTO <drone> <x> <y> <z>   or   GOTO <drone a> <drone b>");
      cmd.target = a;
      cmd.num_drones = b;
    }
  } else if (word == "KILL") {
    cmd.type = OperatorCommandType::KILL;
    if (nargs > 1) return usage("KILL [drone_number]");
    cmd.target = -1;
    if (nargs == 1) {
      int id = 0;
      if (!toInt(w[1], id)) {
        error = "KILL drone number must be an integer, got '" + w[1] + "'";
        return false;
      }
      cmd.target = id;
    }
  } else {
    error = "unknown command '" + w[0] + "' (ARM, TAKEOFF [h], FORMATION n circle [radius]|line [gap] [angle], WAVE [k [v]|spin|bob|circle], STOP, LAND, KILL [id], STATUS, GOTO <drone> <x> <y> <z> | GOTO <a> <b>)";
    return false;
  }
  out = cmd;
  return true;
}

// creates the odom, FCU state and take-off hand-off subscriptions of every drone and the /swarm/command one
// reads the scripted steps and starts the console thread
Subscriber::Subscriber(rclcpp::Node& node, const SwarmControlParams& params,
                       const std::vector<DroneTopics>& topics)
    : node_(node), t_lost_(params.safety.t_lost) {
  const int n = static_cast<int>(topics.size());
  cache_.resize(n);
  for (int i = 0; i < n; ++i) {
    cache_[i].id = i;
    cache_[i].name = topics[i].name;
    const int number = params.swarm.swarm_ids[i] + params.swarm.id_offset;
    drone_numbers_.push_back(number);
  }

  const auto qos = rclcpp::QoS(10);
  for (int i = 0; i < n; ++i) {
    odom_subs_.push_back(node_.create_subscription<nav_msgs::msg::Odometry>(
        topics[i].odom, qos, [this, i](nav_msgs::msg::Odometry::SharedPtr m) { onOdom(i, m); }));
    state_subs_.push_back(node_.create_subscription<magisros_msgs::msg::State>(
        topics[i].fcu_state, qos, [this, i](magisros_msgs::msg::State::SharedPtr m) { onFcuState(i, m); }));
    handoff_subs_.push_back(node_.create_subscription<geometry_msgs::msg::Twist>(
        topics[i].takeoff_handoff, qos, [this, i](geometry_msgs::msg::Twist::SharedPtr) { onHandoff(i); }));
  }
  command_sub_ = node_.create_subscription<std_msgs::msg::String>(
      "/swarm/command", qos, [this](std_msgs::msg::String::SharedPtr m) { onCommandTopic(m); });

  script_arm_wait_ = params.mission.script_arm_wait;
  if (params.mission.script_enabled) {   // steps run in the written order, each when the previous one is finished
    for (const auto& text : params.mission.script) {
      OperatorCommand probe;
      std::string error;
      if (!parseCommand(text, 0.0, probe, error)) {
        RCLCPP_ERROR(node_.get_logger(), "script step '%s' skipped: %s", text.c_str(), error.c_str());
        continue;
      }
      script_.push_back({text, probe.type});
    }
  }

  console_ = std::thread([this] { consoleLoop(); });
}

// stops the console thread (it is detached because it may be blocked waiting for the keyboard)
Subscriber::~Subscriber() {
  stop_ = true;
  // The console thread may be blocked in getline: it cannot be woken portably, so detach it. It only
  // touches this object after getline returns and checks stop_ first.
  if (console_.joinable()) console_.detach();
}

// current time of the node clock, s
double Subscriber::nowSeconds() const { return node_.get_clock()->now().seconds(); }

// callback: stores one drone's position, velocity and angles with the time they arrived (our clock); only copies data
void Subscriber::onOdom(int index, const nav_msgs::msg::Odometry::SharedPtr msg) {
  const double now = nowSeconds();
  const auto& p = msg->pose.pose.position;
  const auto& q = msg->pose.pose.orientation;
  const auto& v = msg->twist.twist.linear;
  std::lock_guard<std::mutex> lock(mutex_);
  DroneState& d = cache_[index];
  d.stamp = now;
  d.position = Vec3(p.x, p.y, p.z);
  d.velocity = Vec3(v.x, v.y, v.z);
  d.yaw = yawFromQuat(q.x, q.y, q.z, q.w);
  rollPitchFromQuat(q.x, q.y, q.z, q.w, d.roll, d.pitch);
}

// callback: stores one drone's firmware status (connected, armed, ok_to_arm, crash, battery, signal loss, mode)
void Subscriber::onFcuState(int index, const magisros_msgs::msg::State::SharedPtr msg) {
  const double now = nowSeconds();
  std::lock_guard<std::mutex> lock(mutex_);
  FcuStatus& f = cache_[index].fcu;
  f.connected = msg->connected;
  f.armed = msg->armed;
  f.ok_to_arm = msg->ok_to_arm;
  f.calibrating = msg->calibrating;
  f.mag_calibration_required = msg->mag_calibration_required;
  f.low_battery = msg->low_battery;
  f.crash = msg->crash;
  f.signal_loss = msg->signal_loss;
  f.mode = msg->mode;
  f.active_boxes.assign(msg->active_boxes.begin(), msg->active_boxes.end());
  f.stamp = now;
}

// callback: magisros finished its take-off climb and handed the drone over; the flag is seen by exactly one tick
void Subscriber::onHandoff(int index) {
  std::lock_guard<std::mutex> lock(mutex_);
  cache_[index].takeoff_handoff = true;
}

// callback: a text line arrived on /swarm/command
void Subscriber::onCommandTopic(const std_msgs::msg::String::SharedPtr msg) { submitLine(msg->data, "/swarm/command"); }

// runs on its own thread: reads lines typed in the terminal (works with ros2 run, not with ros2 launch)
void Subscriber::consoleLoop() {
  std::string line;
  while (!stop_ && std::getline(std::cin, line)) {
    if (stop_) break;
    if (line.find_first_not_of(" \t\r\n") == std::string::npos) continue;
    submitLine(line, "console");
  }
}

// parses one line and puts the command in the queue; a bad line is only printed as an error
void Subscriber::submitLine(const std::string& line, const char* source) {
  OperatorCommand cmd;
  std::string error;
  if (!parseCommand(line, nowSeconds(), cmd, error)) {
    RCLCPP_ERROR(node_.get_logger(), "[%s] bad command '%s': %s", source, line.c_str(), error.c_str());
    return;
  }
  if (cmd.type == OperatorCommandType::KILL && cmd.target >= 0) {
    const auto it = std::find(drone_numbers_.begin(), drone_numbers_.end(), cmd.target);
    if (it == drone_numbers_.end()) {
      RCLCPP_ERROR(node_.get_logger(), "[%s] bad command '%s': no drone number %d", source, line.c_str(), cmd.target);
      return;
    }
    cmd.target = static_cast<int>(it - drone_numbers_.begin());
  }
  if (cmd.type == OperatorCommandType::GOTO) {   // drone numbers -> indices
    auto index = [&](int number) {
      const auto it = std::find(drone_numbers_.begin(), drone_numbers_.end(), number);
      return it == drone_numbers_.end() ? -1 : static_cast<int>(it - drone_numbers_.begin());
    };
    const int a = index(cmd.target), b = cmd.has_point ? 0 : index(cmd.num_drones);
    if (a < 0 || b < 0) {
      RCLCPP_ERROR(node_.get_logger(), "[%s] bad command '%s': no such drone number", source, line.c_str());
      return;
    }
    cmd.target = a;
    if (!cmd.has_point) cmd.num_drones = b;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  commands_.push_back(cmd);
}

// one consistent copy of all drones for this tick
// works out odom_fresh from the age of the odom and clears the one-shot hand-off flag
SwarmSnapshot Subscriber::snapshot(double now) {
  SwarmSnapshot snap;
  snap.now = now;
  std::lock_guard<std::mutex> lock(mutex_);
  snap.drones = cache_;
  for (std::size_t i = 0; i < cache_.size(); ++i) {
    snap.drones[i].odom_fresh = cache_[i].stamp >= 0.0 && now - cache_[i].stamp <= t_lost_;
    cache_[i].takeoff_handoff = false;  // an event: reported once
  }
  return snap;
}

// the swarm state a scripted command needs; false = it can run any time (STOP, KILL, STATUS)
static bool scriptGate(OperatorCommandType type, SwarmState& needed) {
  switch (type) {
    case OperatorCommandType::ARM: needed = SwarmState::PREFLIGHT; return true;
    case OperatorCommandType::TAKEOFF: needed = SwarmState::ARMED; return true;
    case OperatorCommandType::FORMATION:
    case OperatorCommandType::WAVE:
    case OperatorCommandType::LAND: needed = SwarmState::HOVER; return true;
    default: return false;
  }
}

// releases the next scripted step once the swarm is in the state it needs (= the previous step has finished),
// then hands all queued commands to the mission and empties the queue
std::vector<OperatorCommand> Subscriber::takeCommands(double now, SwarmState state) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (script_check_) {   // the mission handled the step in the same tick, so the state must have moved on
    script_check_ = false;
    if (state == script_from_) {
      RCLCPP_ERROR(node_.get_logger(), "script stopped: '%s' was refused (swarm still in %s), see the lines above",
                   script_[script_next_ - 1].line.c_str(), toString(state));
      script_next_ = script_.size();
    }
  }
  if (script_next_ < script_.size()) {
    const ScriptedStep& step = script_[script_next_];
    SwarmState needed = SwarmState::HOVER;
    const bool gated = scriptGate(step.type, needed);
    if (script_t0_ < 0.0) script_t0_ = now;
    const bool arm_waiting = step.type == OperatorCommandType::ARM && now - script_t0_ < script_arm_wait_;
    if ((!gated || state == needed) && !arm_waiting) {
      OperatorCommand cmd;
      std::string error;
      if (parseCommand(step.line, now, cmd, error)) {
        bool send = true;
        if (cmd.type == OperatorCommandType::KILL && cmd.target >= 0) {
          const auto it = std::find(drone_numbers_.begin(), drone_numbers_.end(), cmd.target);
          cmd.target = it == drone_numbers_.end() ? -2 : static_cast<int>(it - drone_numbers_.begin());
          send = cmd.target != -2;
        }
        if (send) commands_.push_back(cmd);
      }
      script_check_ = gated;
      script_from_ = state;
      ++script_next_;
    }
  }
  std::vector<OperatorCommand> out;
  out.swap(commands_);
  return out;
}

}  // namespace magis_swarm_control
