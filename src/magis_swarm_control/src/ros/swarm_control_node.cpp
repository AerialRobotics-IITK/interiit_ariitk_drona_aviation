#include "magis_swarm_control/ros/swarm_control_node.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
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
  cone_ = std::make_unique<CameraCone>(params_.safety.cone, params_.swarm.arena);
  prev_cone_limited_.assign(static_cast<size_t>(params_.swarm.num_drones), false);
  collision_ = std::make_unique<CollisionFilter>(params_.safety.collision, 0.5 * params_.high_level.planner.drone_diameter,
                                              1.0 / params_.mission.control_rate);
  for (int i = 0; i < params_.swarm.num_drones; ++i) low_level_.emplace_back(params_.low_level);
  prev_controller_.assign(params_.swarm.num_drones, ControllerState::IDLE);
  prev_blocked_.assign(params_.swarm.num_drones, false);

  const auto period = std::chrono::duration<double>(1.0 / params_.mission.control_rate);
  timer_ = create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(period),
                             [this] { controlTick(); });
  RCLCPP_INFO(get_logger(), "swarm_control_node started: %d drones, %.0f Hz", params_.swarm.num_drones,
              params_.mission.control_rate);
  {
    const SafetyParams& s = params_.safety;
    auto on = [](bool b) { return b ? "on" : "OFF"; };
    RCLCPP_INFO(get_logger(),
                "safety measures: ODOM_LOST %s | LINK_LOST %s | GEOFENCE %s | CRASH %s | FCU_DISARMED %s | LOW_BATTERY %s | SIGNAL_LOSS %s | "
                "freeze TOO_CLOSE %s, OFF_PATH %s, LAGGING %s | camera cone %s | collision filter %s",
                on(s.odom_lost_enabled), on(s.link_lost_enabled), on(s.geofence_enabled), on(s.crash_enabled),
                on(s.fcu_disarmed_enabled), on(s.low_battery_enabled), on(s.signal_loss_enabled), on(s.too_close_enabled),
                on(s.off_path_enabled), on(s.lagging_enabled), on(s.cone.enabled), on(s.collision.enabled));
  }
  if (params_.safety.cone.enabled)
    RCLCPP_INFO(get_logger(), "camera cone: radius %.2f m at z = %.2f m, vertex (radius 0) at (%.2f, %.2f, %.2f) m; drones are stopped %.0f cm inside it",
                params_.safety.cone.base_radius, params_.safety.cone.base_z, cone_->apex().x(), cone_->apex().y(), cone_->apex().z(),
                100.0 * params_.safety.cone.stop_margin);
  if (params_.safety.collision.enabled) {
    const CollisionFilterParams& c = params_.safety.collision;
    RCLCPP_INFO(get_logger(),
                "collision filter: one drone per pair brakes along the joining line to a stop at a %.1f cm surface gap (target %.1f cm + margin %.1f cm), "
                "a_brake %.1f m/s^2, jerk %.1f m/s^3; from 0.25 m/s it starts at a %.1f cm gap, from 1.0 m/s at %.1f cm",
                100.0 * collision_->stopGap(), 100.0 * c.target_gap, 100.0 * c.stop_margin, c.a_brake, c.max_jerk,
                100.0 * (collision_->stopGap() + collision_->stopDistance(0.25)), 100.0 * (collision_->stopGap() + collision_->stopDistance(1.0)));
  }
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

  // 7a: the velocity every ACTIVE drone would be asked to fly, then the collision filter looks at all pairs together
  std::vector<CollisionAgent> agents(n);
  for (size_t i = 0; i < n && i < records.size(); ++i) {
    const bool is_active = records[i].controller == ControllerState::ACTIVE;
    if (is_active && prev_controller_[i] == ControllerState::IDLE) low_level_[i].activate(snap.drones[i], now);
    agents[i].valid = snap.drones[i].stamp >= 0.0;
    agents[i].stale = !snap.drones[i].odom_fresh;
    agents[i].position = snap.drones[i].position;
    agents[i].measured = snap.drones[i].velocity;
    agents[i].has_measured = snap.drones[i].odom_fresh;
    agents[i].controlled = is_active;
    agents[i].velocity = is_active ? low_level_[i].nominalVelocity(snap.drones[i], desired[i], now) : snap.drones[i].velocity;
  }
  const std::vector<CollisionResult> filtered = collision_->apply(agents);
  const bool use_filter = params_.safety.collision.enabled;
  // the camera cone: the outward speed of every ACTIVE drone is limited so it can always stop inside the cone
  std::vector<Vec3> vel_out(n);
  for (size_t i = 0; i < n; ++i) {
    vel_out[i] = filtered[i].velocity;
    if (!params_.safety.cone.enabled || i >= records.size() || records[i].controller != ControllerState::ACTIVE || !agents[i].valid) continue;
    bool limited = false;
    double depth = 0.0;
    vel_out[i] = cone_->limit(snap.drones[i].position, vel_out[i], &limited, &depth);
    if (limited && !prev_cone_limited_[i]) {   // log only when the limit starts
      char buf[320];
      std::snprintf(buf, sizeof(buf),
                    "[SAFETY] camera cone limiting drone%d: its outward speed through the cone surface is cut so it can stop %.0f cm inside "
                    "(now %.1f cm inside, cone radius %.2f m at z = %.2f m, drone at radius %.2f m)",
                    params_.swarm.swarm_ids[i] + params_.swarm.id_offset, 100.0 * params_.safety.cone.stop_margin, 100.0 * depth,
                    cone_->radiusAt(snap.drones[i].position.z()), snap.drones[i].position.z(),
                    std::hypot(snap.drones[i].position.x() - cone_->apex().x(), snap.drones[i].position.y() - cone_->apex().y()));
      out.log_lines.push_back(buf);
    }
    prev_cone_limited_[i] = limited;
  }
  const bool use_override = use_filter || params_.safety.cone.enabled;
  std::vector<bool> blocked(n, false);
  double blocked_distance = 0.0;
  for (size_t i = 0; i < n; ++i) {
    blocked[i] = use_filter && filtered[i].blocked;
    if (blocked[i] && !prev_blocked_[i]) {   // log only when the braking starts
      char buf[512];
      std::snprintf(buf, sizeof(buf),
                    "[SAFETY] collision filter braking drone%d: its closing speed toward drone%d (surface gap %.1f cm) is brought to zero along the "
                    "line joining them (horizontal and/or vertical), planned stop at %.1f cm; only drone%d is braked; a move group holding it is frozen",
                    params_.swarm.swarm_ids[i] + params_.swarm.id_offset,
                    params_.swarm.swarm_ids[std::max(0, filtered[i].nearest)] + params_.swarm.id_offset, 100.0 * filtered[i].nearest_gap,
                    100.0 * collision_->stopGap(), params_.swarm.swarm_ids[i] + params_.swarm.id_offset);
      out.log_lines.push_back(buf);
    }
    if (blocked[i]) blocked_distance = filtered[i].nearest_gap + 2.0 * (0.5 * params_.high_level.planner.drone_diameter);
    prev_blocked_[i] = blocked[i];
  }
  high_level_->setCollisionBlocked(blocked, blocked_distance);   // used by the next tick's move group

  // 7b: the low level of every ACTIVE drone, with the filtered velocity setpoint
  for (size_t i = 0; i < n && i < records.size(); ++i) {
    controller[i] = records[i].controller;
    flights[i] = records[i].flight;
    const bool is_active = controller[i] == ControllerState::ACTIVE;
    if (is_active) {
      const Vec3* override_velocity = use_override ? &vel_out[i] : nullptr;
      LowLevelController::Output o = low_level_[i].update(snap.drones[i], desired[i], now, dt, override_velocity);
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
