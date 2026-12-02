#include "magis_swarm_control/utils/utils.hpp"

#include <cmath>

namespace magis_swarm_control {

namespace {

using Problems = std::vector<std::string>;

// adds a problem if the value is not above 0
void positive(Problems& out, const char* name, double v) {
  if (!(v > 0.0)) out.push_back(std::string(name) + " must be > 0");
}

// adds a problem if the value is below 0
void nonNegative(Problems& out, const char* name, double v) {
  if (!(v >= 0.0)) out.push_back(std::string(name) + " must be >= 0");
}

// adds the problems of one group to the list, each with a prefix
void append(Problems& out, const char* prefix, const Problems& more) {
  for (const auto& m : more) out.push_back(std::string(prefix) + m);
}

}  // namespace

// checks the swarm group: at least 1 drone, one id per drone, topic format, arena min below max
std::vector<std::string> validate(const SwarmParams& p) {
  Problems o;
  if (p.num_drones < 1) o.push_back("num_drones must be >= 1");
  if (static_cast<int>(p.swarm_ids.size()) != p.num_drones)
    o.push_back("swarm_ids has " + std::to_string(p.swarm_ids.size()) + " entries but num_drones is " +
                std::to_string(p.num_drones));
  if (p.namespace_format.find("%d") == std::string::npos)
    o.push_back("namespace_format must contain %d");
  for (int i = 0; i < 3; ++i)
    if (p.arena.enabled && !(p.arena.min[i] < p.arena.max[i])) o.push_back("arena min must be < max on every axis");
  return o;
}

// checks the mission group: rates, timeouts and tolerances positive, holds not negative
std::vector<std::string> validate(const MissionParams& p) {
  Problems o;
  positive(o, "control_rate", p.control_rate);
  positive(o, "takeoff_height", p.takeoff_height);
  positive(o, "takeoff_min_height", p.takeoff_min_height);
  if (p.takeoff_retry_max < 0) o.push_back("takeoff_retry_max must be 0 or more");
  positive(o, "takeoff_retry_period", p.takeoff_retry_period);
  if (p.takeoff_height < p.takeoff_min_height) o.push_back("takeoff_height must be at least takeoff_min_height");
  positive(o, "takeoff_timeout", p.takeoff_timeout);
  positive(o, "arm_timeout", p.arm_timeout);
  positive(o, "initial_settle_pos_tol", p.initial_settle_pos_tol);
  positive(o, "initial_settle_drift_tol", p.initial_settle_drift_tol);
  nonNegative(o, "script_arm_wait", p.script_arm_wait);
  nonNegative(o, "hover_hold_time", p.hover_hold_time);
  positive(o, "settle_tol", p.settle_tol);
  positive(o, "settle_peak_tol", p.settle_peak_tol);
  nonNegative(o, "takeoff_max_view_pull", p.takeoff_max_view_pull);
  if (p.settle_peak_tol < p.settle_tol) o.push_back("settle_peak_tol must be at least settle_tol");
  nonNegative(o, "command_hold", p.command_hold);
  if (p.max_replans < 0) o.push_back("max_replans must be >= 0");
  nonNegative(o, "precheck_retry", p.precheck_retry);
  positive(o, "land_timeout", p.land_timeout);
  positive(o, "land_speed", p.land_speed);
  if (p.land_speed > 0.5) o.push_back("land_speed must be <= 0.5 m/s (a slow descent)");
  positive(o, "land_disarm_height", p.land_disarm_height);
  if (p.land_disarm_height > 0.3) o.push_back("land_disarm_height must be <= 0.3 m (higher = a hard drop)");
  positive(o, "land_max_lead", p.land_max_lead);
  return o;
}

// checks formation, planner and transition values (allowed words, positive sizes, sensible limits)
std::vector<std::string> validate(const HighLevelParams& p) {
  Problems o;
  const auto& f = p.formation;
  if (f.shape != "circle" && f.shape != "line") o.push_back("formation.shape must be circle or line");
  if (f.line_axis != "x_axis" && f.line_axis != "y_axis") o.push_back("formation.line_axis must be x_axis or y_axis");
  positive(o, "formation.spacing", f.spacing);
  const auto& l = p.planner;
  positive(o, "planner.drone_diameter", l.drone_diameter);
  nonNegative(o, "planner.min_gap", l.min_gap);
  positive(o, "planner.ds", l.ds);
  if (!(l.z_min < l.z_max)) o.push_back("planner.z_min must be < z_max");
  if (l.K_max < 1) o.push_back("planner.K_max must be >= 1");
  nonNegative(o, "planner.alpha", l.alpha);
  if (l.W_max < 1) o.push_back("planner.W_max must be >= 1");
  nonNegative(o, "planner.release_margin", l.release_margin);
  if (l.park_spots.size() < 2 || l.park_spots.size() % 2 != 0)
    o.push_back("planner.park_spots must hold x, y pairs (an even number of values, at least 2)");
  if (std::fabs(l.park_layer_dz) < l.dz_safe + 2.0 * l.e_z + 2.0 * l.ds)
    o.push_back("planner.park_layer_dz must be at least dz_safe + 2 e_z + 2 ds away from the formation height");
  const auto& t = p.transition;
  positive(o, "transition.speed", t.speed);
  positive(o, "transition.accel", t.accel);
  positive(o, "transition.freeze_ramp", t.freeze_ramp);
  positive(o, "go_to.speed", p.go_to.speed);
  positive(o, "go_to.accel", p.go_to.accel);
  positive(o, "takeoff.speed_z", p.takeoff.speed_z);
  positive(o, "takeoff.speed_xy", p.takeoff.speed_xy);
  positive(o, "takeoff.accel_z", p.takeoff.accel_z);
  positive(o, "takeoff.accel_xy", p.takeoff.accel_xy);
  positive(o, "takeoff.floor_height", p.takeoff.floor_height);
  return o;
}

// checks the wave values (positive amplitude, period, times and tolerances)
std::vector<std::string> validate(const WaveParams& p) {
  Problems o;
  nonNegative(o, "wave.amplitude", p.amplitude);
  positive(o, "wave.period", p.period);
  if (p.cycles < 1) o.push_back("wave.cycles must be >= 1");
  positive(o, "wave.ramp_time", p.ramp_time);
  positive(o, "wave.line_tol", p.line_tol);
  if (p.laps < 1) o.push_back("wave.laps must be >= 1");
  positive(o, "wave.ring_omega", p.ring_omega);
  if (p.ring_laps < 1) o.push_back("wave.ring_laps must be >= 1");
  nonNegative(o, "wave.ring_amplitude", p.ring_amplitude);
  positive(o, "wave.z_track_speed", p.z_track_speed);
  positive(o, "wave.ring_max_radius", p.ring_max_radius);
  nonNegative(o, "wave.ring_max_amplitude", p.ring_max_amplitude);
  if (p.ring_amplitude > p.ring_max_amplitude) o.push_back("wave.ring_amplitude is above wave.ring_max_amplitude");
  positive(o, "wave.max_speed_xy", p.max_speed_xy);
  positive(o, "wave.max_speed_z", p.max_speed_z);
  if (p.circle_mode == CircleMode::CONTINUOUS && p.ring_omega > 0.0 && p.ring_laps >= 1 &&
      6.283185307179586 * p.ring_laps / p.ring_omega < p.ramp_time)
    o.push_back("wave.ring_laps / ring_omega: the ring turns for less than ramp_time (more laps or a smaller ring_omega)");
  positive(o, "wave.circle_tol", p.circle_tol);
  positive(o, "wave.max_speed", p.max_speed);
  positive(o, "wave.solo.radius", p.solo_radius);
  positive(o, "wave.solo.lap_time", p.solo_lap_time);
  if (p.solo_laps < 1) o.push_back("wave.solo.laps must be >= 1");
  positive(o, "wave.solo.min_radius", p.solo_min_radius);
  positive(o, "wave.solo.min_period", p.solo_min_period);
  return o;
}

// checks the safety values (positive timeouts and distances)
std::vector<std::string> validate(const SafetyParams& p) {
  Problems o;
  positive(o, "t_lost", p.t_lost);
  positive(o, "fcu_timeout", p.fcu_timeout);
  positive(o, "d_stop", p.d_stop);
  positive(o, "dz_layer", p.dz_layer);
  positive(o, "tol_path", p.tol_path);
  positive(o, "max_lead", p.max_lead);
  positive(o, "t_freeze_max", p.t_freeze_max);
  nonNegative(o, "fault_persist_time", p.fault_persist_time);
  nonNegative(o, "fault_return_max_xy", p.fault_return_max_xy);
  {
    const SeparationGuardParams& g = p.guard;
    positive(o, "separation_guard.min_xy", g.min_xy);
    positive(o, "separation_guard.same_layer_dz", g.same_layer_dz);
    if (g.release_dz < g.same_layer_dz) o.push_back("separation_guard.release_dz must be at least same_layer_dz");
    if (!(g.emergency_xy < g.firm_xy && g.firm_xy <= g.min_xy)) o.push_back("separation_guard: emergency.land_xy < firm_xy <= min_xy is required");
    if (g.separate_to_xy <= g.min_xy) o.push_back("separation_guard.separate.to_xy must be above min_xy (the drones must end outside the brake line)");
    if (g.clear_xy < g.min_xy) o.push_back("separation_guard.clear_xy must be at least min_xy");
    positive(o, "separation_guard.brake.a_gentle", g.a_gentle);
    positive(o, "separation_guard.brake.a_firm", g.a_firm);
    if (!(g.a_max >= g.a_firm && g.a_firm >= g.a_gentle)) o.push_back("separation_guard: brake.a_gentle <= a_firm <= a_max is required");
    if (!(g.emergency_xy < g.stop_xy && g.stop_xy < g.firm_xy)) o.push_back("separation_guard: emergency.land_xy < brake.stop_xy < firm_xy is required");
    positive(o, "separation_guard.brake.max_jerk", g.max_jerk);
    nonNegative(o, "separation_guard.brake.lag", g.lag);
    nonNegative(o, "separation_guard.brake.on_speed", g.on_speed);
    nonNegative(o, "separation_guard.brake.speed_filter", g.speed_filter);
    nonNegative(o, "separation_guard.brake.stale_speed", g.stale_speed);
    positive(o, "separation_guard.separate.speed", g.separate_speed);
    positive(o, "separation_guard.separate.accel", g.separate_accel);
    nonNegative(o, "separation_guard.separate.after", g.separate_after);
    positive(o, "separation_guard.resume.rest_speed", g.rest_speed);
    nonNegative(o, "separation_guard.resume.settle_time", g.settle_time);
    positive(o, "separation_guard.resume.pause_timeout", g.pause_timeout);
    if (!(g.emergency_xy < g.pause_xy && g.pause_xy <= g.min_xy))
      o.push_back("separation_guard: emergency.land_xy < resume.pause_xy <= min_xy is required");
    if (g.wave_restarts < 0 || g.goto_resumes < 0) o.push_back("separation_guard.resume.wave_restarts / goto_resumes must be 0 or more");
    positive(o, "separation_guard.emergency.land_xy", g.emergency_xy);
    nonNegative(o, "separation_guard.emergency.closing_speed", g.emergency_speed);
    nonNegative(o, "separation_guard.emergency.persist_time", g.emergency_persist);
  }
  const CameraViewParams& v = p.view;
  nonNegative(o, "camera_view.margin_px", v.margin_px);
  nonNegative(o, "camera_view.field_width", v.field_width);
  nonNegative(o, "camera_view.push_speed", v.push_speed);
  nonNegative(o, "camera_view.stop_margin", v.stop_margin);
  positive(o, "camera_view.a_brake", v.a_brake);
  nonNegative(o, "camera_view.lag", v.lag);
  positive(o, "camera_view.outside_return_after", v.outside_return_after);
  positive(o, "camera_view.return_speed", v.return_speed);
  positive(o, "camera_view.return_tolerance", v.return_tolerance);
  if (v.origin.size() != 2) o.push_back("camera_view.origin must be 2 numbers (x y)");
  if (v.R_wc.size() != 9) o.push_back("camera_view.R_wc must be 9 numbers (row-major rotation)");
  if (v.enabled && v.pose_loaded && v.field_width < v.stop_margin) o.push_back("camera_view.field_width must be at least camera_view.stop_margin");
  const TakeoffStaggerParams& ts = p.stagger;
  positive(o, "takeoff_stagger.min_gap_xy", ts.min_gap_xy);
  if (ts.exact_max_drones < 1 || ts.exact_max_drones > 20) o.push_back("takeoff_stagger.exact_max_drones must be 1 .. 20");
  positive(o, "takeoff_stagger.side_height", ts.side_height);
  positive(o, "takeoff_stagger.side_height_min", ts.side_height_min);
  if (ts.side_height_min > ts.side_height) o.push_back("takeoff_stagger.side_height_min must not be above side_height");
  nonNegative(o, "takeoff_stagger.vertical_clearance", ts.vertical_clearance);
  nonNegative(o, "takeoff_stagger.release_height", ts.release_height);
  positive(o, "takeoff_stagger.release_retry_period", ts.release_retry_period);
  positive(o, "takeoff_stagger.release_xy_tol", ts.release_xy_tol);
  positive(o, "takeoff_stagger.plan_time_budget", ts.plan_time_budget);
  if (ts.release_height > 0.0 && ts.release_height <= ts.side_height)
    o.push_back("takeoff_stagger.release_height must be above side_height (or 0 = wait for hover): the next wave climbs to side_height "
                "next to the drones that are still climbing");
  nonNegative(o, "takeoff_stagger.downwash_radius", ts.downwash_radius);
  nonNegative(o, "takeoff_stagger.downwash_slack", ts.downwash_slack);
  nonNegative(o, "takeoff_stagger.occlusion_radius", ts.occlusion_radius);
  nonNegative(o, "takeoff_stagger.occlusion_margin", ts.occlusion_margin);
  if (ts.ray_step_deg <= 0.0 || ts.ray_step_deg > 45.0) o.push_back("takeoff_stagger.ray_step_deg must be in (0, 45]");
  positive(o, "takeoff_stagger.search_step", ts.search_step);
  positive(o, "takeoff_stagger.search_max_radius", ts.search_max_radius);
  nonNegative(o, "takeoff_stagger.make_room_max_move", ts.make_room_max_move);
  const CollisionFilterParams& c = p.collision;
  nonNegative(o, "collision_filter.target_gap", c.target_gap);
  nonNegative(o, "collision_filter.stop_margin", c.stop_margin);
  nonNegative(o, "collision_filter.z_stop_margin", c.z_stop_margin);
  nonNegative(o, "collision_filter.z_tau", c.z_tau);
  nonNegative(o, "collision_filter.z_t_delay", c.z_t_delay);
  positive(o, "collision_filter.a_brake", c.a_brake);
  positive(o, "collision_filter.max_jerk", c.max_jerk);
  nonNegative(o, "collision_filter.tau", c.tau);
  nonNegative(o, "collision_filter.t_delay", c.t_delay);
  if (c.approach_fraction <= 0.0 || c.approach_fraction > 1.0) o.push_back("collision_filter.approach_fraction must be in (0, 1]");
  nonNegative(o, "collision_filter.neighbour_accel", c.neighbour_accel);
  nonNegative(o, "collision_filter.stale_speed", c.stale_speed);
  if (c.passes < 1) o.push_back("collision_filter.passes must be >= 1");
  positive(o, "collision_filter.retreat_after", c.retreat_after);
  positive(o, "collision_filter.retreat_distance", c.retreat_distance);
  nonNegative(o, "collision_filter.block_min_change", c.block_min_change);
  return o;
}

// checks the low level values (gains, limits, tilt map table)
std::vector<std::string> validate(const LowLevelParams& p) {
  Problems o;
  positive(o, "max_vel_xy", p.max_vel_xy);
  positive(o, "max_vel_z", p.max_vel_z);
  positive(o, "max_accel_xy", p.max_accel_xy);
  positive(o, "max_accel_slew", p.max_accel_slew);
  positive(o, "floor_hold.a0", p.floor_a0);
  positive(o, "floor_hold.r0", p.floor_r0);
  nonNegative(o, "floor_hold.damping", p.floor_damping);
  positive(o, "max_tilt_deg", p.max_tilt_deg);
  positive(o, "vel_d_lpf_hz", p.vel_d_lpf_hz);
  positive(o, "accel_lpf_hz", p.accel_lpf_hz);
  positive(o, "max_yaw_rate", p.max_yaw_rate);
  if (!(p.yaw_lock_heading_deg >= -180.0 && p.yaw_lock_heading_deg <= 180.0)) o.push_back("yaw_lock_heading_deg must be in -180..180");
  nonNegative(o, "yaw_lock_start_height", p.yaw_lock_start_height);
  positive(o, "stick_per_rad_s", p.stick_per_rad_s);
  positive(o, "stick_per_mps_z", p.stick_per_mps_z);
  positive(o, "stick_per_deg", p.stick_per_deg);
  nonNegative(o, "throttle_deadband", p.throttle_deadband);
  nonNegative(o, "z_pulse_period", p.z_pulse_period);
  positive(o, "setpoint_timeout", p.setpoint_timeout);
  positive(o, "odom_timeout", p.odom_timeout);
  positive(o, "stick_per_mps2_z", p.stick_per_mps2_z);
  positive(o, "z_stick_slew", p.z_stick_slew);
  if (!(p.z_stick_min < p.z_stick_max)) o.push_back("z_stick_min must be < z_stick_max");
  if (p.z_stick_min < 1000.0 || p.z_stick_max > 2000.0) o.push_back("z_stick_min/max must lie in 1000..2000");
  if (p.tilt_map_deg.size() != p.tilt_map_us.size())
    o.push_back("tilt_map_deg and tilt_map_us must have the same length");
  else if (p.tilt_map_deg.size() < 2)
    o.push_back("tilt_map_deg / tilt_map_us need at least 2 points");
  else
    for (std::size_t i = 1; i < p.tilt_map_deg.size(); ++i)
      if (!(p.tilt_map_deg[i] > p.tilt_map_deg[i - 1]) || !(p.tilt_map_us[i] >= p.tilt_map_us[i - 1])) {
        o.push_back("tilt_map_deg must increase and tilt_map_us must not decrease");
        break;
      }
  return o;
}

// checks the debug values (rates and periods)
std::vector<std::string> validate(const DebugParams& p) {
  Problems o;
  positive(o, "tracking_publish_rate", p.tracking_publish_rate);
  nonNegative(o, "tracking_log_period", p.tracking_log_period);
  if (p.flight_log_enabled && p.flight_log_dir.empty())
    o.push_back("flight_log_dir must not be empty when flight_log_enabled is true");
  return o;
}

// checks every group and the checks between groups (z_max below the ceiling, formation and parking height inside z_min..z_max, formation spacing large enough)
std::vector<std::string> validate(const SwarmControlParams& p) {
  Problems o;
  append(o, "swarm: ", validate(p.swarm));
  append(o, "mission: ", validate(p.mission));
  append(o, "high_level: ", validate(p.high_level));
  append(o, "wave: ", validate(p.wave));
  append(o, "safety: ", validate(p.safety));
  append(o, "low_level: ", validate(p.low_level));
  append(o, "debug: ", validate(p.debug));
  const TakeoffStaggerParams& ts = p.safety.stagger;
  if (ts.enabled && p.mission.takeoff_min_height < ts.side_height_min + ts.vertical_clearance - 1e-9)
    o.push_back("mission.takeoff_min_height must be at least takeoff_stagger side_height_min + vertical_clearance (the sideways move of a "
                "later take-off wave keeps vertical_clearance under the hovering drones)");
  if (p.high_level.planner.z_max > p.swarm.arena.max.z())
    o.push_back("planner.z_max is above the arena ceiling");
  const PlannerParams& pl = p.high_level.planner;
  const double formation_z = p.high_level.formation.centre.z();
  if (formation_z < pl.z_min || formation_z > pl.z_max)
    o.push_back("formation.centre z is outside planner.z_min .. z_max");
  const double parking_z = formation_z + pl.park_layer_dz;
  if (parking_z < pl.z_min || parking_z > pl.z_max)
    o.push_back("the parking layer (formation.centre z + planner.park_layer_dz) is outside planner.z_min .. z_max");
  if (p.high_level.formation.spacing < pl.drone_diameter + pl.min_gap + pl.ds)
    o.push_back("formation.spacing must be at least planner.drone_diameter + min_gap + ds, or the planner refuses every plan");
  return o;
}

// name for the log
const char* toString(WaveKind v) { return v == WaveKind::LINEAR ? "linear" : "circular"; }

// name for the log
const char* toString(FaultResponse v) { return v == FaultResponse::LAND_DRONE ? "land_drone" : "swarm_hover"; }
const char* toString(LandMode v) { return v == LandMode::CONTROLLED ? "controlled" : "firmware"; }

// name for the log
const char* toString(ZModeSetting v) { return v == ZModeSetting::ALTHOLD ? "althold" : "direct"; }

// name of the cause of a fault or freeze, for the log
const char* toString(FaultCode v) {
  switch (v) {
    case FaultCode::NONE: return "NONE";
    case FaultCode::ODOM_LOST: return "ODOM_LOST";
    case FaultCode::LOW_BATTERY: return "LOW_BATTERY";
    case FaultCode::CRASH: return "CRASH";
    case FaultCode::SIGNAL_LOSS: return "SIGNAL_LOSS";
    case FaultCode::FCU_DISARMED: return "FCU_DISARMED";
    case FaultCode::KILL_SWITCH: return "KILL_SWITCH";
    case FaultCode::LINK_LOST: return "LINK_LOST";
    case FaultCode::ABOVE_CEILING: return "ABOVE_CEILING";
    case FaultCode::TOO_CLOSE: return "TOO_CLOSE";
    case FaultCode::OFF_PATH: return "OFF_PATH";
    case FaultCode::LAGGING: return "LAGGING";
  }
  return "?";
}

// name of the plan level for the log
const char* toString(PlanLevel v) {
  switch (v) {
    case PlanLevel::L1_STRAIGHT: return "L1_STRAIGHT";
    case PlanLevel::L2_LAYERS: return "L2_LAYERS";
    case PlanLevel::L3_PARKING: return "L3_PARKING";
    case PlanLevel::L4_REFUSED: return "L4_REFUSED";
  }
  return "?";
}

// name of the plan phase for the log
const char* toString(PhaseKind v) {
  switch (v) {
    case PhaseKind::DIRECT: return "DIRECT";
    case PhaseKind::PARK: return "PARK";
    case PhaseKind::CLIMB: return "CLIMB";
    case PhaseKind::CROSS: return "CROSS";
    case PhaseKind::SETTLE: return "SETTLE";
  }
  return "?";
}

// name of the wave phase for the log
const char* toString(WavePhase v) {
  switch (v) {
    case WavePhase::IDLE: return "IDLE";
    case WavePhase::RUNNING: return "RUNNING";
    case WavePhase::STOPPING: return "STOPPING";
    case WavePhase::DONE: return "DONE";
  }
  return "?";
}

}  // namespace magis_swarm_control
