#include "magis_swarm_control/ros/swarm_control_node.hpp"
#include "magis_swarm_control/safety/retreat.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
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
  guard_ = std::make_unique<SeparationGuard>(params_.safety.guard, 1.0 / params_.mission.control_rate);
  prev_guard_brake_.assign(params_.swarm.num_drones, false);
  guard_brake_since_.assign(params_.swarm.num_drones, -1.0);
  guard_brake_min_.assign(params_.swarm.num_drones, 0.0);
  guard_brake_for_.assign(params_.swarm.num_drones, -1);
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
                "safety measures: ODOM_LOST %s | LINK_LOST %s | CRASH %s | FCU_DISARMED %s | LOW_BATTERY %s | SIGNAL_LOSS %s | "
                "freeze TOO_CLOSE %s, OFF_PATH %s, LAGGING %s | collision filter %s | separation guard %s",
                on(s.odom_lost_enabled), on(s.link_lost_enabled), on(s.crash_enabled),
                on(s.fcu_disarmed_enabled), on(s.low_battery_enabled), on(s.signal_loss_enabled), on(s.too_close_enabled),
                on(s.off_path_enabled), on(s.lagging_enabled), on(s.collision.enabled), on(s.guard.enabled));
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
  {
    const SeparationGuardParams& g = params_.safety.guard;
    if (g.enabled)
      RCLCPP_INFO(get_logger(),
                  "separation guard ON: pairs whose heights are within %.0f cm (kept until %.0f cm), XY centre to centre: a drone closing in "
                  "faster than %.2f m/s is braked to stop by %.0f cm (S-curve, %.1f m/s2, %.1f below %.0f cm, up to %.1f); the brake starts at "
                  "%.0f cm for a slow drone, earlier for a fast one: %.0f cm at 0.25 m/s, %.0f cm at 0.40, %.0f cm head-on 0.25 + 0.25; its "
                  "task ends (GOTO cancelled), it coasts to rest and holds; then both move apart to %.0f cm; the swarm holds and resumes; "
                  "emergency landing below %.0f cm still closing faster than %.2f m/s (last resort, %s)",
                  100.0 * g.same_layer_dz, 100.0 * g.release_dz, g.on_speed, 100.0 * g.stop_xy, g.a_gentle, g.a_firm, 100.0 * g.firm_xy,
                  g.a_max, 100.0 * g.min_xy, 100.0 * guard_->brakeStart(0.25, 0.0), 100.0 * guard_->brakeStart(0.40, 0.0),
                  100.0 * guard_->brakeStart(0.25, 0.25), 100.0 * g.separate_to_xy, 100.0 * g.emergency_xy, g.emergency_speed,
                  g.emergency_enabled ? "on" : "OFF");
    else
      RCLCPP_WARN(get_logger(), "separation guard OFF (safety.yaml separation_guard.enabled false): drones are NOT kept %.0f cm apart",
                  100.0 * g.min_xy);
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
    // separation guard COAST: after a brake the drone's task has ended (GOTO cancelled: inside the zone its target is wrong). It keeps
    // only the speed it already has toward the other drone (measured), which the brake ramps to 0; no sideways speed, no pull back to
    // where the brake began. Its height is still held. Held where it comes to rest (mission guardHoldPending).
    int other = -1;
    if (is_active && params_.safety.guard.enabled && mission_->guardCoasting(static_cast<DroneId>(i), &other)) {
      double toward = 0.0;
      Vec3 u = Vec3::Zero();
      if (other >= 0 && static_cast<size_t>(other) < snap.drones.size()) {
        const Vec3 to = snap.drones[other].position - snap.drones[i].position;
        const double len = std::hypot(to.x(), to.y());
        if (len > 1e-3) {
          u = Vec3(to.x() / len, to.y() / len, 0.0);
          toward = std::max(0.0, snap.drones[i].velocity.x() * u.x() + snap.drones[i].velocity.y() * u.y());
        }
      }
      agents[i].velocity = Vec3(toward * u.x(), toward * u.y(), agents[i].velocity.z());
    }
  }
  const std::vector<CollisionResult> filtered = collision_->apply(agents);
  const bool use_filter = params_.safety.collision.enabled;
  // the XY separation guard (safety.separation_guard) on top of the filtered setpoints
  std::vector<CollisionAgent> guarded = agents;
  for (size_t i = 0; i < n; ++i)
    if (agents[i].controlled) guarded[i].velocity = filtered[i].velocity;
  std::vector<GuardDrone> guard = guard_->apply(guarded);
  const bool use_guard = params_.safety.guard.enabled;
  std::vector<Vec3> vel_out(n);
  for (size_t i = 0; i < n; ++i) {
    vel_out[i] = guard[i].velocity;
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
  const bool use_override = use_filter || use_guard || view_->valid();
  std::vector<bool> blocked(n, false), filter_blocked(n, false);
  double blocked_distance = 0.0;
  const int id_off = params_.swarm.id_offset;
  auto nameOf = [&](int k) { return params_.swarm.swarm_ids[static_cast<size_t>(k)] + id_off; };
  // guard brake: one line when it starts and one when it ends (the mission holds the swarm and stops a GOTO on the next tick)
  for (size_t i = 0; i < n; ++i) {
    const bool b = use_guard && guard[i].braking;
    if (b && !prev_guard_brake_[i]) {
      guard_brake_since_[i] = now;
      guard_brake_min_[i] = guard[i].nearest_xy;
      guard_brake_for_[i] = guard[i].nearest;
      char buf[256];
      std::snprintf(buf, sizeof(buf), "[GUARD] drone%d braking for drone%d: %.1f cm apart (XY centre to centre, brake line %.0f cm)", nameOf(i),
                    nameOf(std::max(0, guard[i].nearest)), 100.0 * guard[i].nearest_xy, 100.0 * params_.safety.guard.min_xy);
      out.log_lines.push_back(buf);
    }
    if (b) guard_brake_min_[i] = std::min(guard_brake_min_[i], guard[i].nearest_xy);
    if (!b && prev_guard_brake_[i]) {
      char buf[200];
      std::snprintf(buf, sizeof(buf), "[GUARD] drone%d stopped (braked %.1f s, closest %.1f cm to drone%d)", nameOf(i), now - guard_brake_since_[i],
                    100.0 * guard_brake_min_[i], nameOf(std::max(0, guard_brake_for_[i])));
      out.log_lines.push_back(buf);
      guard_brake_since_[i] = -1.0;
    }
    prev_guard_brake_[i] = b;
  }
  // guard SEPARATE: two drones at rest inside min_xy for separate.after (both at rest all that time) move straight apart to separate.to_xy on a minimum-jerk move
  // (zero speed at both ends: they arrive at rest just outside the brake line). Only where the hold point is the drone's reference: swarm
  // HOVER, or while the guard holds a formation / wave (never during the take-off, whose drones keep their planned points). A drone that
  // is landing, released, stale, moving or already on a move is not moved (the other one moves alone).
  if (use_guard) {
    const SeparationGuardParams& gp = params_.safety.guard;
    const bool may_move = mission_->state() == SwarmState::HOVER || mission_->guardPaused();
    std::map<std::pair<int, int>, double> still;
    for (const GuardPair& pr : guard_->closePairs()) {
      if (pr.xy >= gp.min_xy || !may_move || guard[pr.a].braking || guard[pr.b].braking) continue;
      // both at rest (XY: the althold hover bobs in z); a drone this node does not fly counts as at rest
      auto resting = [&](int k) {
        return static_cast<size_t>(k) >= records.size() || records[k].controller != ControllerState::ACTIVE ||
               std::hypot(snap.drones[k].velocity.x(), snap.drones[k].velocity.y()) < gp.rest_speed;
      };
      if (!resting(pr.a) || !resting(pr.b)) continue;   // the timer starts again once both are at rest
      const auto key = std::make_pair(pr.a, pr.b);
      auto it = push_since_.find(key);
      const double since = it == push_since_.end() ? now : it->second;
      still[key] = since;
      if (now - since < gp.separate_after) continue;
      auto steerable = [&](int k) {
        return static_cast<size_t>(k) < records.size() && records[k].controller == ControllerState::ACTIVE && records[k].fault == FaultState::NONE &&
               records[k].flight != FlightState::LANDING && records[k].flight != FlightState::TAKING_OFF && snap.drones[k].odom_fresh &&
               !high_level_->gotoActive(static_cast<DroneId>(k)) &&
               std::hypot(snap.drones[k].velocity.x(), snap.drones[k].velocity.y()) < gp.rest_speed;   // XY: the althold hover bobs in z
      };
      if (high_level_->gotoActive(pr.a) || high_level_->gotoActive(pr.b)) continue;   // a move apart (or GOTO) is still running
      const Vec3 pa = snap.drones[pr.a].position, pb = snap.drones[pr.b].position;
      Vec3 ra = pa, rb = pb;   // the hold point of a drone this node flies, else where it is
      if (records[pr.a].controller == ControllerState::ACTIVE) high_level_->lastReference(pr.a, &ra);
      if (records[pr.b].controller == ControllerState::ACTIVE) high_level_->lastReference(pr.b, &rb);
      Vec3 ta, tb;
      const bool sa = steerable(pr.a), sb = steerable(pr.b);
      if (!guard_->pushTargets(pa, ra, sa, pb, rb, sb, *view_, params_.safety.view.field_width, params_.high_level.planner.z_min,
                               params_.high_level.planner.z_max, &ta, &tb))
        continue;
      std::string note_a, note_b;
      if (sa) high_level_->startMove(pr.a, ta, snap, gp.separate_speed, gp.separate_accel, true, note_a);
      if (sb) high_level_->startMove(pr.b, tb, snap, gp.separate_speed, gp.separate_accel, true, note_b);
      char buf[400];
      std::snprintf(buf, sizeof(buf), "[GUARD] moving apart drone%d and drone%d: %.1f cm -> %.0f cm (XY centre to centre, arriving at rest)%s",
                    nameOf(pr.a), nameOf(pr.b), 100.0 * pr.xy, 100.0 * SeparationGuard::xy(sa ? ta : pa, sb ? tb : pb),
                    sa && sb ? "" : sa ? " (only the first moves)" : " (only the second moves)");
      out.log_lines.push_back(buf);
      still[key] = now;   // tried again only after separate.after
    }
    push_since_.swap(still);
  }
  for (size_t i = 0; i < n; ++i) {
    filter_blocked[i] = use_filter && filtered[i].blocked;
    blocked[i] = filter_blocked[i] || (use_guard && guard[i].braking);
    if (use_guard && guard[i].braking) blocked_distance = guard[i].nearest_xy;
  }
  for (size_t i = 0; i < n; ++i) {
    if (filter_blocked[i] && !prev_blocked_[i]) {   // log only when the braking starts
      char buf[512];
      std::snprintf(buf, sizeof(buf),
                    "[SAFETY] barrier ON drone%d: too close to drone%d (gap %.1f cm), braking to stop at %.1f cm",
                    params_.swarm.swarm_ids[i] + params_.swarm.id_offset,
                    params_.swarm.swarm_ids[std::max(0, filtered[i].nearest)] + params_.swarm.id_offset, 100.0 * filtered[i].nearest_gap,
                    100.0 * collision_->stopGap());
      out.log_lines.push_back(buf);
    }
    if (!filter_blocked[i] && prev_blocked_[i]) {   // and when it lets go
      char buf[128];
      std::snprintf(buf, sizeof(buf), "[SAFETY] barrier OFF drone%d: clear of its neighbours", params_.swarm.swarm_ids[i] + params_.swarm.id_offset);
      out.log_lines.push_back(buf);
    }
    if (filter_blocked[i]) blocked_distance = filtered[i].nearest_gap + 2.0 * (0.5 * params_.high_level.planner.drone_diameter);
    prev_blocked_[i] = filter_blocked[i];
  }
  // retreat: in HOVER a drone the filter keeps braking is stuck against its neighbour (a setpoint inside it); move its hold point back
  const CollisionFilterParams& cf = params_.safety.collision;
  for (size_t i = 0; i < n; ++i) {
    if (!filter_blocked[i] || mission_->state() != SwarmState::HOVER) {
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
  mission_->setGuardStatus(use_guard ? guard : std::vector<GuardDrone>(n));   // the mission's next step pauses a formation / holds a wave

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
      // separation guard: the guard caps the velocity setpoint, but the low level also adds the reference's acceleration feed-forward
      // (a GOTO still speeding up toward the other drone pushed it on for 0.5 s past the brake line, Gazebo 3 Dec 2026). While the
      // guard brakes or limits this drone, the part of that feed-forward toward the other drone is dropped (sideways part kept).
      // Only the reference handed to the low level changes; the low-level controller itself is untouched.
      if (use_guard && (guard[i].braking || guard[i].limited) && guard[i].nearest >= 0 && static_cast<size_t>(guard[i].nearest) < n) {
        const Vec3 to = snap.drones[guard[i].nearest].position - snap.drones[i].position;
        const double len = std::hypot(to.x(), to.y());
        if (len > 1e-3) {
          const Vec3 u(to.x() / len, to.y() / len, 0.0);
          const double toward = d.ref.acceleration.dot(u);
          if (toward > 0.0) d.ref.acceleration -= toward * u;
        }
      }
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
