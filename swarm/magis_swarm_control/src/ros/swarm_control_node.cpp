#include "magis_swarm_control/ros/swarm_control_node.hpp"
#include "magis_swarm_control/safety/retreat.hpp"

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
  view_ = std::make_unique<CameraView>(params_.safety.view);
  for (int i = 0; i < params_.swarm.num_drones; ++i) view_guard_.emplace_back(*view_, params_.safety.view);
  prev_view_limited_.assign(static_cast<size_t>(params_.swarm.num_drones), false);
  last_view_log_.assign(static_cast<size_t>(params_.swarm.num_drones), -1e9);
  collision_ = std::make_unique<CollisionFilter>(params_.safety.collision, 0.5 * params_.high_level.planner.drone_diameter,
                                              1.0 / params_.mission.control_rate);
  for (int i = 0; i < params_.swarm.num_drones; ++i) low_level_.emplace_back(params_.low_level);
  prev_controller_.assign(params_.swarm.num_drones, ControllerState::IDLE);
  prev_blocked_.assign(params_.swarm.num_drones, false);
  prev_pushed_.assign(params_.swarm.num_drones, false);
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
                "safety measures: ODOM_LOST %s | LINK_LOST %s | CRASH %s | FCU_DISARMED %s | LOW_BATTERY %s | SIGNAL_LOSS %s | "
                "freeze TOO_CLOSE %s, OFF_PATH %s, LAGGING %s | collision filter %s",
                on(s.odom_lost_enabled), on(s.link_lost_enabled), on(s.crash_enabled),
                on(s.fcu_disarmed_enabled), on(s.low_battery_enabled), on(s.signal_loss_enabled), on(s.too_close_enabled),
                on(s.off_path_enabled), on(s.lagging_enabled), on(s.collision.enabled));
    RCLCPP_INFO(get_logger(),
                "collision push %s (both drones of a pair closer than %.0f cm surface gap pushed apart, %.2f m/s at contact) | close_abort %s "
                "(formation / wave participant closer than %.0f cm for %.1f s within %.1f s: aborted, %s) | wave off path %s (%.0f cm for %.1f s) | "
                "wave end re-form %s (> %.0f cm from the start point) | after an abort: hold point follows a drone moved > %.0f cm, "
                "velocity integrator cleared %s",
                on(s.collision.push_enabled), 100.0 * s.collision.push_gap, s.collision.push_speed, on(s.close_abort_enabled),
                100.0 * s.close_abort_gap, s.close_abort_persist, s.close_abort_window,
                s.close_abort_restart ? ("restarted when stable, at most " + std::to_string(s.close_abort_max_restarts) + " times").c_str()
                                      : "no restart",
                on(s.close_abort_enabled && s.wave_off_path_enabled), 100.0 * s.wave_off_path_distance, s.wave_off_path_time,
                on(s.close_abort_enabled && s.wave_end_reform_enabled), 100.0 * s.wave_end_reform_offset,
                100.0 * s.close_abort_hold_follow, on(s.close_abort_enabled && s.close_abort_clear_integrator));
    const TakeoffStaggerParams& t = s.stagger;
    RCLCPP_INFO(get_logger(),
                "take-off stagger %s: pairs closer than %.0f cm (XY) take off in different waves (the fewest), later waves fly climb -> "
                "sideways at %.2f m -> climb, %.0f cm from every drone, never under one (%.0f cm), seen by the camera %s; next wave lifts off "
                "when the one before is %.2f m up (0 = hovers); arena box %s",
                on(t.enabled), 100.0 * t.min_gap_xy, t.side_height, 100.0 * t.min_gap_xy, 100.0 * t.downwash_radius,
                t.occlusion_check ? "(shadows checked)" : "(shadows NOT checked)", t.release_height,
                params_.swarm.arena.enabled ? "on" : "OFF (the camera view is the geofence)");
  }
  {
    const CameraViewParams& v = params_.safety.view;
    if (view_->valid()) {
      const auto c = view_->cornersAt(1.0);
      RCLCPP_INFO(get_logger(),
                  "camera view force field ON: usable view at z = 1.0 m is x %.2f..%.2f, y %.2f..%.2f m (picture shrunk by %.0f px); field %.0f cm wide "
                  "(%.2f m/s push at the edge), hard wall %.0f cm inside the edge; outside it for %.1f s -> return to the origin (%.2f, %.2f) at %.2f m/s",
                  std::min({c[0].x(), c[1].x(), c[2].x(), c[3].x()}), std::max({c[0].x(), c[1].x(), c[2].x(), c[3].x()}),
                  std::min({c[0].y(), c[1].y(), c[2].y(), c[3].y()}), std::max({c[0].y(), c[1].y(), c[2].y(), c[3].y()}), v.margin_px,
                  100.0 * v.field_width, v.push_speed, 100.0 * v.stop_margin, v.outside_return_after, v.origin[0], v.origin[1], v.return_speed);
      if (v.box_enabled)
        RCLCPP_INFO(get_logger(), "allowed area ON (also limits the view above): drone centre inside x +-%.2f, y +-%.2f m at z 0, narrowing %.2f m per m of height "
                                  "(z = 1.0 m: x +-%.2f, y +-%.2f); push from %.2f m inside it, wall %.2f m inside",
                    v.box_half_x, v.box_half_y, v.box_taper, v.box_half_x - v.box_taper, v.box_half_y - v.box_taper, v.field_width, v.stop_margin);
      if (view_->ceilingOn()) {
        RCLCPP_INFO(get_logger(), "camera view ceiling ON: z %.2f m (camera at %.2f m); downward push from %.2f m, hard wall at %.2f m; above it for "
                                  "%.1f s -> ABOVE_CEILING, controlled landing (%s)",
                    view_->ceilingZ(), view_->centre().z(), view_->ceilingZ() - v.field_width, view_->ceilingZ() - v.stop_margin,
                    params_.safety.above_ceiling_persist, params_.safety.above_ceiling_enabled ? "on" : "OFF in safety.yaml");
        if (params_.high_level.planner.z_max > view_->ceilingZ() - v.field_width)
          RCLCPP_WARN(get_logger(), "planner.z_max %.2f m is above where the ceiling's force field starts (%.2f m): a target up there is pushed down "
                                    "and never reached",
                      params_.high_level.planner.z_max, view_->ceilingZ() - v.field_width);
      }
    } else if (v.enabled) {
      RCLCPP_WARN(get_logger(), "camera view force field OFF: enabled in config/safety.yaml, but no camera pose was loaded (swarm_control.launch.py cameras_file:=...), "
                                "so the edge of the camera's picture is not known: drones are NOT held inside the view");
    }
  }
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
  // 4: safety monitor: fault events (only on change), applied by the mission before any command
  const std::vector<FaultEvent> faults = safety_->check(snap, mission_->records(), now);
  // 5: mission decisions (calls the high level: setHold)
  MissionOutput out = mission_->step(snap, faults, results, commands, now);
  for (DroneId id : out.clear_xy_integrator)
    if (id >= 0 && id < static_cast<DroneId>(low_level_.size())) low_level_[id].clearHorizontalIntegrator();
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
  std::vector<Vec3> vel_out(n);
  for (size_t i = 0; i < n; ++i) {
    vel_out[i] = filtered[i].velocity;
    const bool view_on = view_->valid();
    const bool eligible = i < records.size() && records[i].controller == ControllerState::ACTIVE && agents[i].valid;
    if (!eligible) {   // not flown by the controller: the view's clocks start again when it is
      view_guard_[i].reset();
      prev_view_limited_[i] = false;
    }
    if (!view_on || !eligible) continue;
    const Vec3 p = snap.drones[i].position;
    bool view_hit = false;
    double view_depth = 0.0;
    if (view_on) {
      // the camera view (CameraViewGuard, unit tested): the BACKWARD FORCE FIELD pushes the velocity setpoint back in; a drone outside the usable
      // view for outside_return_after flies back to the origin; the hard wall below (in the sweeps) always stops the drone inside the edge
      const CameraViewParams& vp = params_.safety.view;
      const int id = params_.swarm.swarm_ids[i] + params_.swarm.id_offset;
      const CameraViewGuard::Result r = view_guard_[i].apply(now, p, snap.drones[i].odom_fresh, vel_out[i]);
      vel_out[i] = r.velocity;
      char buf[400];
      if (r.event == CameraViewGuard::Event::RETURN_STARTED) {
        std::snprintf(buf, sizeof(buf),
                      "[SAFETY] camera view: drone%d has been %.2f m outside the usable view for %.1f s (at %.2f, %.2f, %.2f): RETURN TO ORIGIN (%.2f, %.2f), the mission "
                      "for this drone is overridden until it is back",
                      id, -r.depth, r.outside_for, p.x(), p.y(), p.z(), vp.origin[0], vp.origin[1]);
        out.log_lines.push_back(buf);
      } else if (r.event == CameraViewGuard::Event::RETURN_DONE || r.event == CameraViewGuard::Event::RETURN_TIMEOUT) {
        std::snprintf(buf, sizeof(buf), "[SAFETY] camera view: drone%d %s (%.2f m from the origin, %.2f m inside the view): the mission has it back", id,
                      r.event == CameraViewGuard::Event::RETURN_DONE ? "is back at the origin" : "return TIMED OUT after 30 s", r.distance_to_origin, r.depth);
        out.log_lines.push_back(buf);
      }
    }
    for (int sweep = 0; sweep < 3; ++sweep) {
      bool changed = false;
      if (view_on) {
        bool lim = false;
        const Vec3 v = view_->limit(p, vel_out[i], &lim, &view_depth);
        if (lim) { changed = view_hit = true; vel_out[i] = v; }
      }
      if (!changed) break;
    }
    if (view_hit && !prev_view_limited_[i] && now - last_view_log_[i] > 2.0) {   // log only when the wall of the view starts to act
      last_view_log_[i] = now;
      char buf[300];
      std::snprintf(buf, sizeof(buf), "[SAFETY] camera view: drone%d is at the edge of the usable view (%.0f cm inside): its outward speed is cut, the force field pushes it back in",
                    params_.swarm.swarm_ids[i] + params_.swarm.id_offset, 100.0 * view_depth);
      out.log_lines.push_back(buf);
    }
    prev_view_limited_[i] = view_hit;
  }
  const bool use_override = use_filter || view_->valid();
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
    const bool pushed = use_filter && filtered[i].pushed && i < prev_pushed_.size();
    if (i < prev_pushed_.size() && pushed != prev_pushed_[i]) {   // log only when the push starts and ends
      char buf[256];
      if (pushed)
        std::snprintf(buf, sizeof(buf), "[SAFETY] push ON drone%d: drone%d is %.1f cm away (surface gap), pushed away at %.2f m/s",
                      params_.swarm.swarm_ids[i] + params_.swarm.id_offset,
                      params_.swarm.swarm_ids[std::max(0, filtered[i].push_from)] + params_.swarm.id_offset, 100.0 * filtered[i].push_gap,
                      filtered[i].push.norm());
      else
        std::snprintf(buf, sizeof(buf), "[SAFETY] push OFF drone%d: clear of its neighbours", params_.swarm.swarm_ids[i] + params_.swarm.id_offset);
      out.log_lines.push_back(buf);
      prev_pushed_[i] = pushed;
    }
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
    // the retreat target (safety/retreat.hpp): only when closer than retreat_distance, at the drone's own reference height, only ever
    // away from the neighbour, inside the planner height range and the clear camera view
    Vec3 reference = pi;
    high_level_->lastReference(static_cast<DroneId>(i), &reference);
    RetreatLimits lim;
    lim.distance = cf.retreat_distance;
    lim.z_min = params_.high_level.planner.z_min;
    lim.z_max = params_.high_level.planner.z_max;
    lim.view_inside = params_.safety.view.field_width;
    Vec3 target = pi;
    if (!retreatTarget(pi, reference, pj, lim, *view_, &target)) {
      blocked_since_[i] = -1.0;   // braked at range: not stuck, start counting again
      continue;
    }
    const Vec3 r = pi - pj;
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
      // yaw lock: no turn while taking off and still below yaw_lock_start_height above the start spot (near the floor a turn
      // adds to the spin-up kick; 1 Dec 2026 a take-off with drones put down at 137-143 deg timed out)
      DesiredState d = desired[i];
      d.yaw_hold = records[i].flight == FlightState::TAKING_OFF &&
                   snap.drones[i].position.z() - records[i].start_position.z() < params_.low_level.yaw_lock_start_height;
      LowLevelController::Output o = low_level_[i].update(snap.drones[i], d, now, dt, override_velocity);
      sticks[i] = o.command;
      debug[i] = o.debug;
      if (view_->valid()) debug[i].view_depth = view_->depth(snap.drones[i].position);   // shown in the drone pane (tracking topic)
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
