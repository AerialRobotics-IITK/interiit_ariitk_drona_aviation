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
  pyramid_ = std::make_unique<GeofencePyramid>(params_.safety.pyramid);
  prev_pyramid_limited_.assign(static_cast<size_t>(params_.swarm.num_drones), false);
  prev_wall_active_.assign(static_cast<size_t>(params_.swarm.num_drones), false);
  prev_wall_reached_.assign(static_cast<size_t>(params_.swarm.num_drones), false);
  last_pyramid_log_.assign(static_cast<size_t>(params_.swarm.num_drones), -1e9);
  collision_ = std::make_unique<CollisionFilter>(params_.safety.collision, 0.5 * params_.high_level.planner.drone_diameter,
                                              1.0 / params_.mission.control_rate);
  for (int i = 0; i < params_.swarm.num_drones; ++i) low_level_.emplace_back(params_.low_level);
  prev_controller_.assign(params_.swarm.num_drones, ControllerState::IDLE);
  prev_blocked_.assign(params_.swarm.num_drones, false);
  blocked_since_.assign(params_.swarm.num_drones, -1.0);
  limit_since_.assign(params_.swarm.num_drones, std::array<double, kLimits>{-1, -1, -1, -1, -1, -1, -1});
  limit_reported_ = limit_since_;
  limit_last_report_.assign(params_.swarm.num_drones, -1e9);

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
                "freeze TOO_CLOSE %s, OFF_PATH %s, LAGGING %s | geofence pyramid %s | collision filter %s",
                on(s.odom_lost_enabled), on(s.link_lost_enabled), on(s.geofence_enabled), on(s.crash_enabled),
                on(s.fcu_disarmed_enabled), on(s.low_battery_enabled), on(s.signal_loss_enabled), on(s.too_close_enabled),
                on(s.off_path_enabled), on(s.lagging_enabled), on(s.pyramid.enabled), on(s.collision.enabled));
  }
  if (params_.safety.pyramid.enabled)
    RCLCPP_INFO(get_logger(), "geofence pyramid: vertex (%.2f, %.2f, %.2f) m, base corners (%.2f, %.2f) and (%.2f, %.2f) at z = %.2f m; drones are stopped %.0f cm inside it",
                pyramid_->vertex().x(), pyramid_->vertex().y(), pyramid_->vertex().z(), pyramid_->corner(0).x(), pyramid_->corner(0).y(),
                pyramid_->corner(2).x(), pyramid_->corner(2).y(), pyramid_->corner(0).z(), 100.0 * params_.safety.pyramid.stop_margin);
  if (params_.safety.collision.enabled) {
    const CollisionFilterParams& c = params_.safety.collision;
    RCLCPP_INFO(get_logger(),
                "collision filter: one drone per pair brakes along the joining line to a stop at a %.1f cm surface gap (target %.1f cm + margin %.1f cm), "
                "a_brake %.1f m/s^2, jerk %.1f m/s^3; from 0.25 m/s it starts at a %.1f cm gap, from 1.0 m/s at %.1f cm",
                100.0 * collision_->stopGap(), 100.0 * c.target_gap, 100.0 * c.stop_margin, c.a_brake, c.max_jerk,
                100.0 * (collision_->stopGap() + collision_->stopDistance(0.25)), 100.0 * (collision_->stopGap() + collision_->stopDistance(1.0)));
  }
}

// prints "[LIMIT] droneK: ..." when a drone's low level reaches one of its maximums, and when it comes off it.
// A start is printed at most once every tracking_log_period per drone; an end only for a start that was printed.
void SwarmControlNode::reportLimits(size_t i, unsigned limits, double now, MissionOutput& out) {
  const LowLevelParams& p = params_.low_level;
  char text[8][64];
  std::snprintf(text[0], 64, "speed at max %.1f m/s", p.max_vel_xy);
  std::snprintf(text[1], 64, "climb speed at max %.1f m/s", p.max_vel_z);
  std::snprintf(text[2], 64, "acceleration at max %.1f m/s2", p.max_accel_xy);
  std::snprintf(text[3], 64, "acceleration change at max %.0f m/s3", p.max_accel_slew);
  std::snprintf(text[4], 64, "tilt at max %.0f deg", p.max_tilt_deg);
  std::snprintf(text[5], 64, "turn rate at max %.1f rad/s", p.max_yaw_rate);
  std::snprintf(text[6], 64, "throttle stick at its end");
  static const char* const ends[kLimits] = {"speed", "climb speed", "acceleration", "acceleration change", "tilt", "turn rate", "throttle stick"};
  const int id = params_.swarm.swarm_ids[i] + params_.swarm.id_offset;
  for (int b = 0; b < kLimits; ++b) {
    const bool at = (limits >> b) & 1u;
    double& since = limit_since_[i][b];
    double& reported = limit_reported_[i][b];
    char buf[160];
    if (at && since < 0.0) {
      since = now;
      if (now - limit_last_report_[i] >= params_.debug.tracking_log_period) {
        std::snprintf(buf, sizeof(buf), "[LIMIT] drone%d: %s", id, text[b]);
        out.log_lines.push_back(buf);
        reported = since;
        limit_last_report_[i] = now;
      }
    } else if (!at && since >= 0.0) {
      if (reported == since) {
        std::snprintf(buf, sizeof(buf), "[LIMIT] drone%d: %s below max again (%.1f s)", id, ends[b], now - since);
        out.log_lines.push_back(buf);
      }
      since = -1.0;
      reported = -1.0;
    }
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
  // geofence lines: the rest lines are 10 cm outside the arena until the first hover, inside it from then on (until the swarm lands);
  // the GEOFENCE fault line moves with them
  {
    const SwarmState ms = mission_->state();
    if (ms == SwarmState::HOVER) fence_tight_ = true;
    else if (ms == SwarmState::INIT || ms == SwarmState::PREFLIGHT || ms == SwarmState::ARMING || ms == SwarmState::ARMED ||
             ms == SwarmState::TAKING_OFF || ms == SwarmState::LANDED)
      fence_tight_ = false;
    high_level_->setFenceTight(fence_tight_);
    safety_->setFenceOffset(params_.safety.geo_limit.enabled ? high_level_->faultOffset() : 0.0);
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
  // the boundary: the geofence pyramid limits the velocity set point here (its outward speed through a face is cut so the drone can
  // always stop). The arena walls are NOT cut here: the high level makes the geofence profile (desired[i].boundary) and the low level
  // enforces it together with its acceleration feed-forward (velocity_loop.cpp). Both are reported below.
  std::vector<Vec3> vel_out(n);
  for (size_t i = 0; i < n; ++i) {
    vel_out[i] = filtered[i].velocity;
    const bool pyramid_on = params_.safety.pyramid.enabled;
    if (i < records.size() && records[i].controller == ControllerState::ACTIVE && agents[i].valid && pyramid_on) {
      const Vec3 p = snap.drones[i].position;
      bool pyramid_hit = false;
      double pyramid_depth = 0.0;
      for (int sweep = 0; sweep < 3; ++sweep) {
        bool lim = false;
        const Vec3 v = pyramid_->limit(p, vel_out[i], &lim, &pyramid_depth);
        if (!lim) break;
        pyramid_hit = true;
        vel_out[i] = v;
      }
      if (pyramid_hit && !prev_pyramid_limited_[i] && now - last_pyramid_log_[i] > 5.0) {   // log only when the limit starts
        last_pyramid_log_[i] = now;
        char buf[420];
        std::snprintf(buf, sizeof(buf),
                      "[SAFETY] boundary limit on drone%d: its outward speed is cut by the geofence pyramid (stop %d cm inside, now %d cm inside), so it can stop inside (the faults are at 0 cm)",
                      params_.swarm.swarm_ids[i] + params_.swarm.id_offset, static_cast<int>(100.0 * params_.safety.pyramid.stop_margin),
                      static_cast<int>(100.0 * pyramid_depth));
        out.log_lines.push_back(buf);
      }
      prev_pyramid_limited_[i] = pyramid_hit;
    }
    // geofence profile of the high level: log its start / end, and tell the mission the first tick a drone is at the stop line
    const BoundaryLimit& bl = desired[i].boundary;
    const int id = params_.swarm.swarm_ids[i] + params_.swarm.id_offset;
    // the ON / OFF lines have hysteresis (ON beyond 1 cm, OFF 5 mm inside the rest line): a drone resting on R with mocap noise must not flicker
    const bool wall_active = bl.active && (prev_wall_active_[i] || -bl.depth > 0.01) && (!prev_wall_active_[i] || bl.depth < 0.005);
    if (wall_active && !prev_wall_active_[i]) {
      char buf[260];
      std::snprintf(buf, sizeof(buf), "[SAFETY] geofence profile ON drone%d: %.0f cm beyond the rest line, braking at %.2f m/s2 to stop %.0f cm further out",
                    id, -100.0 * bl.depth, params_.safety.geo_limit.a_brake, 100.0 * params_.safety.geo_limit.stop_distance);
      out.log_lines.push_back(buf);
    } else if (!wall_active && prev_wall_active_[i]) {
      char buf[120];
      std::snprintf(buf, sizeof(buf), "[SAFETY] geofence profile OFF drone%d: back inside the rest line", id);
      out.log_lines.push_back(buf);
    }
    if (bl.reached && !prev_wall_reached_[i]) mission_->reportBoundaryReached(static_cast<DroneId>(i));
    prev_wall_active_[i] = wall_active;
    prev_wall_reached_[i] = bl.reached;
  }
  const bool use_override = use_filter || params_.safety.pyramid.enabled;
  std::vector<bool> blocked(n, false);
  double blocked_distance = 0.0;
  for (size_t i = 0; i < n; ++i) {
    blocked[i] = use_filter && filtered[i].blocked;
    if (blocked[i] && !prev_blocked_[i]) {   // log only when the braking starts
      char buf[512];
      std::snprintf(buf, sizeof(buf),
                    "[SAFETY] barrier ON drone%d: too close to drone%d (gap %.1f cm), braking to stop at %.1f cm",
                    params_.swarm.swarm_ids[i] + params_.swarm.id_offset,
                    params_.swarm.swarm_ids[std::max(0, filtered[i].nearest)] + params_.swarm.id_offset, 100.0 * filtered[i].nearest_gap,
                    100.0 * collision_->stopGap());
      out.log_lines.push_back(buf);
    }
    if (!blocked[i] && prev_blocked_[i]) {   // and when it lets go
      char buf[128];
      std::snprintf(buf, sizeof(buf), "[SAFETY] barrier OFF drone%d: clear of its neighbours", params_.swarm.swarm_ids[i] + params_.swarm.id_offset);
      out.log_lines.push_back(buf);
    }
    if (blocked[i]) blocked_distance = filtered[i].nearest_gap + 2.0 * (0.5 * params_.high_level.planner.drone_diameter);
    prev_blocked_[i] = blocked[i];
  }
  // retreat: in HOVER a drone the filter keeps braking is stuck against its neighbour (a setpoint inside it); move its hold point back
  const CollisionFilterParams& cf = params_.safety.collision;
  for (size_t i = 0; i < n; ++i) {
    if (!blocked[i] || mission_->state() != SwarmState::HOVER) {
      blocked_since_[i] = -1.0;
      continue;
    }
    if (blocked_since_[i] < 0.0) blocked_since_[i] = now;
    const int j = filtered[i].nearest;
    if (!cf.retreat_enabled || j < 0 || now - blocked_since_[i] < cf.retreat_after) continue;
    const Vec3 pi = snap.drones[i].position, pj = snap.drones[j].position;
    Vec3 target = pi;
    const Vec3 r = pi - pj;
    const double hd = std::hypot(r.x(), r.y());
    if (hd >= std::abs(r.z())) {   // horizontal line: back along it to retreat_distance centre to centre
      const double ux = hd > 1e-6 ? r.x() / hd : 1.0, uy = hd > 1e-6 ? r.y() / hd : 0.0;
      const double dz = r.z();
      const double hneed = std::sqrt(std::max(0.0, cf.retreat_distance * cf.retreat_distance - dz * dz));
      target.x() = pj.x() + ux * hneed;
      target.y() = pj.y() + uy * hneed;
    } else {                       // vertical line
      const double up = r.z() >= 0.0 ? 1.0 : -1.0;
      target.z() = pj.z() + up * cf.retreat_distance;
    }
    const Vec3& lo = params_.swarm.arena.min;
    const Vec3& hi = params_.swarm.arena.max;
    for (int k = 0; k < 3; ++k) target[k] = std::min(std::max(target[k], lo[k]), hi[k]);
    high_level_->setHold(static_cast<DroneId>(i), target);
    char buf[400];
    std::snprintf(buf, sizeof(buf),
                  "[SAFETY] collision retreat: drone%d held %.1f s against drone%d (%.2f m apart), hold point moves to (%.2f, %.2f, %.2f)",
                  params_.swarm.swarm_ids[i] + params_.swarm.id_offset, now - blocked_since_[i],
                  params_.swarm.swarm_ids[j] + params_.swarm.id_offset, r.norm(), target.x(), target.y(), target.z());
    out.log_lines.push_back(buf);
    blocked_since_[i] = -1.0;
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
      reportLimits(i, o.debug.limits, now, out);
      for (const auto& m : o.messages) out.log_lines.push_back(m);
      active[i] = true;
      if (o.request_set_mode_angle) out.actions.push_back({static_cast<DroneId>(i), DroneAction::SET_MODE_ANGLE, 0.0});
      if (o.request_set_mode_althold) out.actions.push_back({static_cast<DroneId>(i), DroneAction::SET_MODE_ALTHOLD, 0.0});
    } else if (prev_controller_[i] == ControllerState::ACTIVE) {
      reportLimits(i, 0u, now, out);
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
