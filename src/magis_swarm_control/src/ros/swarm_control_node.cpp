#include "magis_swarm_control/ros/swarm_control_node.hpp"

#include <chrono>
#include <stdexcept>

namespace magis_swarm_control {

// builds every module once (params, subscriber, publisher, safety, separation, high level, mission, one low level per drone) and starts the 50 Hz timer
// throws if a parameter is missing or invalid, so the node refuses to start
SwarmControlNode::SwarmControlNode() : rclcpp::Node("swarm_control_node") {
  params_ = loadAll(*this);   // throws (node refuses to start) on a missing or invalid key
  topics_ = resolveTopics(params_.swarm);
  subscriber_ = std::make_unique<Subscriber>(*this, params_, topics_);
  publisher_ = std::make_unique<Publisher>(*this, params_, topics_);
  safety_ = std::make_unique<SafetyMonitor>(params_);
  separation_ = std::make_unique<SeparationChecker>(params_.safety, params_.high_level.planner);
  high_level_ = std::make_unique<HighLevelController>(params_, *separation_);
  mission_ = std::make_unique<MissionDecision>(params_, *high_level_, *separation_);
  for (int i = 0; i < params_.swarm.num_drones; ++i) low_level_.emplace_back(params_.low_level);
  prev_controller_.assign(params_.swarm.num_drones, ControllerState::IDLE);

  const auto period = std::chrono::duration<double>(1.0 / params_.mission.control_rate);
  timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(period),
                             [this] { controlTick(); });
  RCLCPP_INFO(get_logger(), "swarm_control_node started: %d drones, %.0f Hz", params_.swarm.num_drones,
              params_.mission.control_rate);
}

// the whole control loop, called every 1/control_rate s and never blocking
// order matters: snapshot, replies, commands -> safety -> mission -> high level -> low level -> sticks and service calls out -> log
void SwarmControlNode::controlTick() {
  const double now = this->now().seconds();
  if (get_parameter("use_sim_time").as_bool() && now <= 0.0) return;   // wait for the first /clock message
  double dt = last_tick_ < 0.0 ? 1.0 / params_.mission.control_rate : now - last_tick_;
  if (dt <= 0.0 || dt > 0.5) dt = 1.0 / params_.mission.control_rate;   // clock reset or a long stall
  last_tick_ = now;

  // 1-3: one consistent copy of the world, service replies, operator commands
  const SwarmSnapshot snap = subscriber_->snapshot(now);
  const std::vector<ActionResult> results = publisher_->takeResults();
  const std::vector<OperatorCommand> commands = subscriber_->takeCommands(now, mission_->state());
  for (const auto& r : results) {   // the low level learns whether set_mode ANGLE was accepted
    if (r.action == DroneAction::SET_MODE_ANGLE && r.drone >= 0 && r.drone < static_cast<int>(low_level_.size()))
      low_level_[r.drone].onSetModeResult(r.success, now);
  }
  // 4: safety monitor: fault events (only on change), applied by the mission before any command
  const std::vector<FaultEvent> faults = safety_->check(snap, mission_->records(), now);
  // 5: mission decisions (calls the high level: setHold)
  MissionOutput out = mission_->step(snap, faults, results, commands, now);
  const auto& records = mission_->records();
  // 6: one reference per drone
  const std::vector<DesiredState> desired = high_level_->step(snap, records, now);

  // 7: low level for ACTIVE drones, one release when a drone goes back to IDLE
  const size_t n = snap.drones.size();
  std::vector<AttitudeThrustCommand> sticks(n);
  std::vector<bool> active(n, false);
  std::vector<ControllerDebug> debug(n);
  std::vector<ControllerState> controller(n, ControllerState::IDLE);
  std::vector<FlightState> flights(n, FlightState::DISCONNECTED);
  for (size_t i = 0; i < n && i < records.size(); ++i) {
    controller[i] = records[i].controller;
    flights[i] = records[i].flight;
    const bool is_active = controller[i] == ControllerState::ACTIVE;
    if (is_active && prev_controller_[i] == ControllerState::IDLE) low_level_[i].activate(snap.drones[i], now);
    if (is_active) {
      LowLevelController::Output o = low_level_[i].update(snap.drones[i], desired[i], now, dt);
      sticks[i] = o.command;
      debug[i] = o.debug;
      for (const auto& m : o.messages) out.log_lines.push_back(m);
      active[i] = true;
      if (o.request_set_mode_angle) out.actions.push_back({static_cast<DroneId>(i), DroneAction::SET_MODE_ANGLE, 0.0});
      if (o.request_set_mode_althold) out.actions.push_back({static_cast<DroneId>(i), DroneAction::SET_MODE_ALTHOLD, 0.0});
    } else if (prev_controller_[i] == ControllerState::ACTIVE) {
      low_level_[i].deactivate();
      sticks[i].release = true;   // one all-zero rpty: magisros takes the sticks back
    }
    prev_controller_[i] = controller[i];
  }

  // 8-9: sticks, service calls, tracking / flight log, terminal lines
  publisher_->publishSticks(sticks, active);
  publisher_->send(out.actions, now);
  publisher_->record(snap, desired, debug, controller, mission_->state(), flights, now);
  publisher_->log(out.log_lines);
}

}  // namespace magis_swarm_control
