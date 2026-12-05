#include "magis_swarm_control/ros/params.hpp"

#include <cstdint>
#include <cstdio>
#include <map>
#include <stdexcept>
#include <utility>

namespace magis_swarm_control {
namespace {

using rclcpp::ParameterType;
using rclcpp::ParameterValue;

// reads every key straight from the merged yaml (no defaults anywhere)
// a missing key or a wrong type is collected as a problem and all of them are reported together in finish()
// Looks every key up in the parameter overrides (the merged YAML), collects the problems, and declares
// the keys on the node once everything was found.
class Loader {
 public:
  explicit Loader(rclcpp::Node& node)
      : node_(node), overrides_(node.get_node_parameters_interface()->get_parameter_overrides()) {}

  // get(): one version per type, each looks the key up and copies it into the parameter struct
  void get(const std::string& key, double& out) {
    const ParameterValue* v = find(key);
    if (!v) return;
    if (v->get_type() == ParameterType::PARAMETER_DOUBLE) out = v->get<double>();
    else if (v->get_type() == ParameterType::PARAMETER_INTEGER) out = static_cast<double>(v->get<int64_t>());
    else wrongType(key, "double");
  }
  void get(const std::string& key, int& out) {
    const ParameterValue* v = find(key);
    if (!v) return;
    if (v->get_type() == ParameterType::PARAMETER_INTEGER) out = static_cast<int>(v->get<int64_t>());
    else wrongType(key, "integer");
  }
  void get(const std::string& key, bool& out) {
    const ParameterValue* v = find(key);
    if (!v) return;
    if (v->get_type() == ParameterType::PARAMETER_BOOL) out = v->get<bool>();
    else wrongType(key, "bool");
  }
  void get(const std::string& key, std::string& out) {
    const ParameterValue* v = find(key);
    if (!v) return;
    if (v->get_type() == ParameterType::PARAMETER_STRING) out = v->get<std::string>();
    else wrongType(key, "string");
  }
  void get(const std::string& key, std::vector<double>& out) {
    const ParameterValue* v = find(key);
    if (!v) return;
    if (v->get_type() == ParameterType::PARAMETER_DOUBLE_ARRAY) {
      out = v->get<std::vector<double>>();
    } else if (v->get_type() == ParameterType::PARAMETER_INTEGER_ARRAY) {
      out.clear();
      for (int64_t i : v->get<std::vector<int64_t>>()) out.push_back(static_cast<double>(i));
    } else {
      wrongType(key, "double array");
    }
  }
  void get(const std::string& key, std::vector<int>& out) {
    const ParameterValue* v = find(key);
    if (!v) return;
    if (v->get_type() == ParameterType::PARAMETER_INTEGER_ARRAY) {
      out.clear();
      for (int64_t i : v->get<std::vector<int64_t>>()) out.push_back(static_cast<int>(i));
    } else {
      wrongType(key, "integer array");
    }
  }
  void get(const std::string& key, std::vector<std::string>& out) {
    const ParameterValue* v = find(key);
    if (!v) return;
    if (v->get_type() == ParameterType::PARAMETER_STRING_ARRAY) out = v->get<std::vector<std::string>>();
    else wrongType(key, "string array");
  }
  // a Vec3 is read from a list of exactly 3 numbers
  void get(const std::string& key, Vec3& out) {
    std::vector<double> values;
    const size_t before = problems_.size();
    get(key, values);
    if (problems_.size() != before) return;
    if (values.size() != 3) {
      problems_.push_back(key + ": expected 3 numbers, got " + std::to_string(values.size()));
      return;
    }
    out = Vec3(values[0], values[1], values[2]);
  }
  // string setting that must be one of a few words (e.g. fault_response); the error message lists the allowed words
  // string-valued enum: allowed spellings given as (text, value) pairs
  template <typename E>
  void getEnum(const std::string& key, E& out, const std::vector<std::pair<std::string, E>>& allowed) {
    std::string text;
    const size_t before = problems_.size();
    get(key, text);
    if (problems_.size() != before) return;
    for (const auto& item : allowed) {
      if (item.first == text) {
        out = item.second;
        return;
      }
    }
    std::string list;
    for (const auto& item : allowed) list += (list.empty() ? "" : " | ") + item.first;
    problems_.push_back(key + ": '" + text + "' is not one of " + list);
  }

  // throws with every missing or wrong key listed, otherwise declares all keys on the node
  // Throws if anything was missing / wrong; otherwise declares every key on the node.
  void finish() {
    if (!problems_.empty()) throw std::runtime_error(join(problems_, "missing parameter: "));
    for (const std::string& key : found_) node_.declare_parameter(key, overrides_.at(key));
  }

  // joins the problem lines into one message, each line starting with the prefix
  static std::string join(const std::vector<std::string>& lines, const std::string& prefix) {
    std::string text;
    for (const std::string& line : lines) text += (text.empty() ? "" : "\n") + prefix + line;
    return text;
  }

 private:
  // looks a key up in the yaml values; a missing key is recorded as a problem
  const ParameterValue* find(const std::string& key) {
    auto it = overrides_.find(key);
    if (it == overrides_.end()) {
      problems_.push_back(key);
      return nullptr;
    }
    found_.push_back(key);
    return &it->second;
  }
  // records that a key has the wrong type
  void wrongType(const std::string& key, const char* expected) {
    problems_.push_back(key + ": expected " + expected);
  }

  rclcpp::Node& node_;
  const std::map<std::string, ParameterValue>& overrides_;
  std::vector<std::string> found_;
  std::vector<std::string> problems_;
};

// swarm.* keys: number of drones, ids, topic name format, arena box
void load(Loader& l, SwarmParams& p) {
  l.get("swarm.num_drones", p.num_drones);
  l.get("swarm.swarm_ids", p.swarm_ids);
  l.get("swarm.id_offset", p.id_offset);
  l.get("swarm.namespace_format", p.namespace_format);
  l.get("swarm.arena_enabled", p.arena.enabled);
  l.get("swarm.arena_min", p.arena.min);
  l.get("swarm.arena_max", p.arena.max);
  if (!p.arena.enabled) {   // arena switched off: the box is opened so wide that no check (ARM, TAKEOFF, FORMATION, WAVE, GOTO) ever acts
    p.arena.min = Vec3(-1e6, -1e6, -1e6);
    p.arena.max = Vec3(1e6, 1e6, 1e6);
  }
}

// mission.* keys: rate, take-off height, timeouts, settle tolerances, holds, scripted steps
void load(Loader& l, MissionParams& p) {
  l.get("mission.control_rate", p.control_rate);
  l.get("mission.takeoff_height", p.takeoff_height);
  l.get("mission.takeoff_min_height", p.takeoff_min_height);
  l.get("mission.takeoff_retry_max", p.takeoff_retry_max);
  l.get("mission.takeoff_retry_period", p.takeoff_retry_period);
  l.get("mission.takeoff_together", p.takeoff_together);
  l.get("mission.takeoff_timeout", p.takeoff_timeout);
  l.get("mission.arm_timeout", p.arm_timeout);
  l.get("mission.initial_settle_pos_tol", p.initial_settle_pos_tol);
  l.get("mission.initial_settle_drift_tol", p.initial_settle_drift_tol);
  l.get("mission.hover_hold_time", p.hover_hold_time);
  l.get("mission.settle_tol", p.settle_tol);
  l.get("mission.settle_peak_tol", p.settle_peak_tol);
  l.get("mission.settle_timeout", p.settle_timeout);
  l.get("mission.takeoff_max_view_pull", p.takeoff_max_view_pull);
  l.get("mission.command_hold", p.command_hold);
  l.get("mission.max_replans", p.max_replans);
  l.get("mission.precheck_retry", p.precheck_retry);
  l.get("mission.land_timeout", p.land_timeout);
  l.getEnum<LandMode>("mission.land_mode", p.land_mode,
                      {{"controlled", LandMode::CONTROLLED},
                       {"firmware", LandMode::FIRMWARE}});
  l.get("mission.land_speed", p.land_speed);
  l.get("mission.land_disarm_height", p.land_disarm_height);
  l.get("mission.land_max_lead", p.land_max_lead);
  l.get("mission.land_stall_time", p.land_stall_time);
  l.get("mission.land_stall_drop", p.land_stall_drop);
  l.get("mission.land_stall_height", p.land_stall_height);
  l.get("mission.script_enabled", p.script_enabled);
  l.get("mission.script_arm_wait", p.script_arm_wait);
  l.get("mission.script", p.script);
}

// debug.* keys: tracking topic, error print period, flight log
void load(Loader& l, DebugParams& p) {
  l.get("debug.publish_tracking", p.publish_tracking);
  l.get("debug.tracking_publish_rate", p.tracking_publish_rate);
  l.get("debug.tracking_log_period", p.tracking_log_period);
  l.get("debug.flight_log_enabled", p.flight_log_enabled);
  l.get("debug.flight_log_dir", p.flight_log_dir);
}

// formation.*, planner.* and transition.* keys
void load(Loader& l, HighLevelParams& p) {
  l.get("formation.shape", p.formation.shape);
  l.get("formation.line_axis", p.formation.line_axis);
  l.get("formation.centre", p.formation.centre);
  l.get("formation.theta", p.formation.theta);
  l.get("formation.spacing", p.formation.spacing);
  l.get("formation.yaw", p.formation.yaw);

  PlannerParams& q = p.planner;
  l.get("planner.drone_diameter", q.drone_diameter);
  l.get("planner.min_gap", q.min_gap);
  l.get("planner.e_z", q.e_z);
  l.get("planner.dz_safe", q.dz_safe);
  l.get("planner.z_min", q.z_min);
  l.get("planner.z_max", q.z_max);
  l.get("planner.K_max", q.K_max);
  l.get("planner.alpha", q.alpha);
  l.get("planner.W_max", q.W_max);
  l.get("planner.overlap_enabled", q.overlap_enabled);
  l.get("planner.release_margin", q.release_margin);
  l.get("planner.ds", q.ds);
  l.get("planner.park_spots", q.park_spots);
  l.get("planner.park_layer_dz", q.park_layer_dz);
  l.get("planner.spread_enabled", q.spread_enabled);
  l.get("planner.spread_slack", q.spread_slack);
  l.get("planner.spread_max_move", q.spread_max_move);
  l.get("planner.spread_settle_time", q.spread_settle_time);
  l.get("planner.spread_timeout", q.spread_timeout);

  l.get("transition.speed", p.transition.speed);
  l.get("transition.accel", p.transition.accel);
  l.get("transition.freeze_ramp", p.transition.freeze_ramp);

  l.get("go_to.speed", p.go_to.speed);
  l.get("go_to.accel", p.go_to.accel);

  l.get("takeoff.speed_z", p.takeoff.speed_z);
  l.get("takeoff.speed_xy", p.takeoff.speed_xy);
  l.get("takeoff.accel_z", p.takeoff.accel_z);
  l.get("takeoff.accel_xy", p.takeoff.accel_xy);
  l.get("takeoff.floor_height", p.takeoff.floor_height);
}

// wave.* keys: amplitude, period, phase step, cycles, ramp, laps, tolerances, max speed
void load(Loader& l, WaveParams& p) {
  l.get("wave.amplitude", p.amplitude);
  l.get("wave.period", p.period);
  l.get("wave.phase_step", p.phase_step);
  l.get("wave.cycles", p.cycles);
  l.get("wave.ramp_time", p.ramp_time);
  l.get("wave.line_tol", p.line_tol);
  l.get("wave.laps", p.laps);
  l.get("wave.circle_tol", p.circle_tol);
  l.getEnum<CircleMode>("wave.circle_mode", p.circle_mode,
                        {{"rotate_once", CircleMode::ROTATE_ONCE}, {"continuous", CircleMode::CONTINUOUS}});
  l.get("wave.ring_omega", p.ring_omega);
  l.get("wave.ring_laps", p.ring_laps);
  l.get("wave.ring_default_k", p.ring_default_k);
  l.get("wave.ring_default_speed", p.ring_default_speed);
  l.get("wave.spin_default_speed", p.spin_default_speed);
  l.get("wave.spin_default_laps", p.spin_default_laps);
  l.get("wave.ring_amplitude", p.ring_amplitude);
  l.get("wave.z_track_speed", p.z_track_speed);
  l.get("wave.z_phase_step", p.z_phase_step);
  l.get("wave.ring_max_radius", p.ring_max_radius);
  l.get("wave.ring_max_amplitude", p.ring_max_amplitude);
  l.get("wave.max_speed_xy", p.max_speed_xy);
  l.get("wave.max_speed_z", p.max_speed_z);
  l.get("wave.max_speed", p.max_speed);
  l.get("wave.solo.radius", p.solo_radius);
  l.get("wave.solo.lap_time", p.solo_lap_time);
  l.get("wave.solo.laps", p.solo_laps);
  l.get("wave.solo.min_radius", p.solo_min_radius);
  l.get("wave.solo.min_period", p.solo_min_period);
  // one time for both parts of the circular wave: the ring turns during the whole wave (ramp up, cycles, ramp down)
  p.lap_time = 2.0 * p.ramp_time + p.cycles * p.period;
}

// safety.* keys: fault timeouts, freeze distances, fault response
void load(Loader& l, SafetyParams& p) {
  l.get("safety.odometry_lost.enabled", p.odom_lost_enabled);
  l.get("safety.odometry_lost.timeout", p.t_lost);
  l.get("safety.link_lost.enabled", p.link_lost_enabled);
  l.get("safety.link_lost.timeout", p.fcu_timeout);
  l.get("safety.crash.enabled", p.crash_enabled);
  l.get("safety.fcu_disarmed.enabled", p.fcu_disarmed_enabled);
  l.get("safety.low_battery.enabled", p.low_battery_enabled);
  l.get("safety.signal_loss.enabled", p.signal_loss_enabled);
  l.get("safety.above_ceiling.enabled", p.above_ceiling_enabled);
  l.get("safety.above_ceiling.persist_time", p.above_ceiling_persist);
  l.get("safety.out_of_view.enabled", p.out_of_view_enabled);
  l.get("safety.out_of_view.distance", p.out_of_view_distance);
  l.get("safety.out_of_view.persist_time", p.out_of_view_persist);
  l.get("safety.proximity_land.enabled", p.proximity_land_enabled);
  l.get("safety.proximity_land.distance", p.proximity_land_distance);
  l.get("safety.proximity_land.persist_time", p.proximity_land_persist_time);
  l.get("safety.close_abort.enabled", p.close_abort_enabled);
  l.get("safety.close_abort.gap", p.close_abort_gap);
  l.get("safety.close_abort.dz", p.close_abort_dz);
  l.get("safety.close_abort.persist_time", p.close_abort_persist);
  l.get("safety.close_abort.window", p.close_abort_window);
  l.get("safety.close_abort.wave_off_path.enabled", p.wave_off_path_enabled);
  l.get("safety.close_abort.wave_off_path.distance", p.wave_off_path_distance);
  l.get("safety.close_abort.wave_off_path.time", p.wave_off_path_time);
  l.get("safety.close_abort.wave_end_reform.enabled", p.wave_end_reform_enabled);
  l.get("safety.close_abort.wave_end_reform.max_offset", p.wave_end_reform_offset);
  l.get("safety.close_abort.restart", p.close_abort_restart);
  l.get("safety.close_abort.restart_after_fault", p.close_abort_restart_after_fault);
  l.get("safety.close_abort.max_restarts", p.close_abort_max_restarts);
  l.get("safety.close_abort.stable_time", p.close_abort_stable_time);
  l.get("safety.close_abort.stable_speed", p.close_abort_stable_speed);
  l.get("safety.close_abort.clear_gap", p.close_abort_clear_gap);
  l.get("safety.close_abort.restart_timeout", p.close_abort_restart_timeout);
  l.get("safety.close_abort.hold_follow", p.close_abort_hold_follow);
  l.get("safety.close_abort.clear_integrator", p.close_abort_clear_integrator);
  l.get("safety.freeze.too_close.enabled", p.too_close_enabled);
  l.get("safety.freeze.too_close.d_stop", p.d_stop);
  l.get("safety.freeze.too_close.dz_layer", p.dz_layer);
  l.get("safety.freeze.off_path.enabled", p.off_path_enabled);
  l.get("safety.freeze.off_path.tol_path", p.tol_path);
  l.get("safety.freeze.lagging.enabled", p.lagging_enabled);
  l.get("safety.freeze.lagging.max_lead", p.max_lead);
  l.get("safety.freeze.t_freeze_max", p.t_freeze_max);
  l.get("safety.fault_handling.fault_persist_time", p.fault_persist_time);
  l.get("safety.fault_handling.fault_return_max_xy", p.fault_return_max_xy);
  l.get("safety.fault_handling.recovery.speed", p.recover_speed);
  l.get("safety.fault_handling.recovery.accel", p.recover_accel);
  l.get("safety.fault_handling.recovery.min_time", p.recover_min_time);
  l.get("safety.fault_handling.recovery.max_vel_xy", p.recover_max_vel_xy);
  l.get("safety.fault_handling.recovery.max_tilt_deg", p.recover_max_tilt_deg);
  l.getEnum<FaultResponse>("safety.fault_handling.fault_response", p.fault_response,
                           {{"land_drone", FaultResponse::LAND_DRONE},
                            {"swarm_hover", FaultResponse::SWARM_HOVER}});
  CollisionFilterParams& c = p.collision;
  CameraViewParams& cv = p.view;
  l.get("safety.camera_view.enabled", cv.enabled);
  l.get("safety.camera_view.pose_loaded", cv.pose_loaded);   // written by the launch file (cameras_file:=...)
  l.get("safety.camera_view.position", cv.position);
  l.get("safety.camera_view.R_wc", cv.R_wc);
  l.get("safety.camera_view.fx", cv.fx);
  l.get("safety.camera_view.fy", cv.fy);
  l.get("safety.camera_view.cx", cv.cx);
  l.get("safety.camera_view.cy", cv.cy);
  l.get("safety.camera_view.width", cv.width);
  l.get("safety.camera_view.height", cv.height);
  l.get("safety.camera_view.margin_px", cv.margin_px);
  l.get("safety.camera_view.field_width", cv.field_width);
  l.get("safety.camera_view.push_speed", cv.push_speed);
  l.get("safety.camera_view.stop_margin", cv.stop_margin);
  l.get("safety.camera_view.a_brake", cv.a_brake);
  l.get("safety.camera_view.lag", cv.lag);
  l.get("safety.camera_view.outside_return_after", cv.outside_return_after);
  l.get("safety.camera_view.origin", cv.origin);
  l.get("safety.camera_view.return_speed", cv.return_speed);
  l.get("safety.camera_view.return_tolerance", cv.return_tolerance);
  l.get("safety.camera_view.box.enabled", cv.box_enabled);
  l.get("safety.camera_view.box.half_x", cv.box_half_x);
  l.get("safety.camera_view.box.half_y", cv.box_half_y);
  l.get("safety.camera_view.box.taper", cv.box_taper);
  l.get("safety.camera_view.ceiling.enabled", cv.ceiling_enabled);
  l.get("safety.camera_view.ceiling.z", cv.ceiling_z);
  l.get("safety.camera_view.ceiling.min_below_camera", cv.ceiling_min_below_camera);
  TakeoffStaggerParams& ts = p.stagger;
  l.get("safety.takeoff_stagger.enabled", ts.enabled);
  l.get("safety.takeoff_stagger.min_gap_xy", ts.min_gap_xy);
  l.get("safety.takeoff_stagger.exact_max_drones", ts.exact_max_drones);
  l.get("safety.takeoff_stagger.outer_first", ts.outer_first);
  l.get("safety.takeoff_stagger.release_height", ts.release_height);
  l.get("safety.takeoff_stagger.release_retry_period", ts.release_retry_period);
  l.getEnum("safety.takeoff_stagger.mode", ts.shift_early, {{"shift_early", true}, {"shift_late", false}});
  l.get("safety.takeoff_stagger.release_xy_tol", ts.release_xy_tol);
  l.get("safety.takeoff_stagger.plan_time_budget", ts.plan_time_budget);
  l.get("safety.takeoff_stagger.side_height", ts.side_height);
  l.get("safety.takeoff_stagger.side_height_min", ts.side_height_min);
  l.get("safety.takeoff_stagger.vertical_clearance", ts.vertical_clearance);
  l.get("safety.takeoff_stagger.downwash_radius", ts.downwash_radius);
  l.get("safety.takeoff_stagger.downwash_slack", ts.downwash_slack);
  l.get("safety.takeoff_stagger.occlusion_check", ts.occlusion_check);
  l.get("safety.takeoff_stagger.occlusion_radius", ts.occlusion_radius);
  l.get("safety.takeoff_stagger.occlusion_margin", ts.occlusion_margin);
  l.get("safety.takeoff_stagger.ray_step_deg", ts.ray_step_deg);
  l.get("safety.takeoff_stagger.search_step", ts.search_step);
  l.get("safety.takeoff_stagger.search_max_radius", ts.search_max_radius);
  l.get("safety.takeoff_stagger.two_leg_enabled", ts.two_leg_enabled);
  l.get("safety.takeoff_stagger.make_room_enabled", ts.make_room_enabled);
  l.get("safety.takeoff_stagger.make_room_max_move", ts.make_room_max_move);
  l.get("safety.collision_filter.enabled", c.enabled);
  l.get("safety.collision_filter.target_gap", c.target_gap);
  l.get("safety.collision_filter.stop_margin", c.stop_margin);
  l.get("safety.collision_filter.z_stop_margin", c.z_stop_margin);
  l.get("safety.collision_filter.z_tau", c.z_tau);
  l.get("safety.collision_filter.z_t_delay", c.z_t_delay);
  l.get("safety.collision_filter.a_brake", c.a_brake);
  l.get("safety.collision_filter.max_jerk", c.max_jerk);
  l.get("safety.collision_filter.tau", c.tau);
  l.get("safety.collision_filter.t_delay", c.t_delay);
  l.get("safety.collision_filter.approach_fraction", c.approach_fraction);
  l.get("safety.collision_filter.neighbour_accel", c.neighbour_accel);
  l.get("safety.collision_filter.stale_speed", c.stale_speed);
  l.get("safety.collision_filter.passes", c.passes);
  l.get("safety.collision_filter.retreat_enabled", c.retreat_enabled);
  l.get("safety.collision_filter.retreat_after", c.retreat_after);
  l.get("safety.collision_filter.retreat_distance", c.retreat_distance);
  l.get("safety.collision_filter.block_min_change", c.block_min_change);
  l.get("safety.collision_filter.push_enabled", c.push_enabled);
  l.get("safety.collision_filter.push_gap", c.push_gap);
  l.get("safety.collision_filter.push_speed", c.push_speed);
  l.get("safety.collision_filter.push_dz", c.push_dz);
}

// low_level.* keys: all gains, limits, tilt map and throttle settings
void load(Loader& l, LowLevelParams& p) {
  l.get("low_level.pos_kp_xy", p.pos_kp_xy);
  l.get("low_level.pos_kp_z", p.pos_kp_z);
  l.get("low_level.pos_kd_z", p.pos_kd_z);
  l.get("low_level.max_vel_xy", p.max_vel_xy);
  l.get("low_level.max_vel_z", p.max_vel_z);
  l.get("low_level.vel_kp_xy", p.vel_kp_xy);
  l.get("low_level.vel_ki_xy", p.vel_ki_xy);
  l.get("low_level.vel_kd_xy", p.vel_kd_xy);
  l.get("low_level.vel_d_lpf_hz", p.vel_d_lpf_hz);
  l.get("low_level.vel_i_max", p.vel_i_max);
  l.get("low_level.max_accel_xy", p.max_accel_xy);
  l.get("low_level.max_accel_slew", p.max_accel_slew);
  l.get("low_level.floor_hold.a0", p.floor_a0);
  l.get("low_level.floor_hold.r0", p.floor_r0);
  l.get("low_level.floor_hold.damping", p.floor_damping);
  l.get("low_level.drag_ff_xy", p.drag_ff_xy);
  l.get("low_level.accel_ff_gain", p.accel_ff_gain);
  l.get("low_level.z_lead_time", p.z_lead_time);
  l.get("low_level.pos_ki_z", p.pos_ki_z);
  l.get("low_level.pos_i_max_z", p.pos_i_max_z);
  l.get("low_level.pos_i_window_z", p.pos_i_window_z);
  l.get("low_level.max_tilt_deg", p.max_tilt_deg);
  l.get("low_level.stick_per_deg", p.stick_per_deg);
  l.get("low_level.tilt_map_deg", p.tilt_map_deg);
  l.get("low_level.tilt_map_us", p.tilt_map_us);
  l.get("low_level.yaw_lock", p.yaw_lock);
  l.get("low_level.yaw_lock_heading_deg", p.yaw_lock_heading_deg);
  l.get("low_level.yaw_lock_start_height", p.yaw_lock_start_height);
  l.get("low_level.yaw_kp", p.yaw_kp);
  l.get("low_level.max_yaw_rate", p.max_yaw_rate);
  l.get("low_level.stick_per_rad_s", p.stick_per_rad_s);
  l.get("low_level.stick_per_mps_z", p.stick_per_mps_z);
  l.get("low_level.throttle_deadband", p.throttle_deadband);
  l.get("low_level.z_hold_deadband", p.z_hold_deadband);
  l.get("low_level.z_pulse_period", p.z_pulse_period);
  l.getEnum<ZModeSetting>("low_level.z_mode", p.z_mode,
                          {{"althold", ZModeSetting::ALTHOLD}, {"direct", ZModeSetting::DIRECT}});
  l.get("low_level.hover_stick", p.hover_stick);
  l.get("low_level.stick_zero_thrust", p.stick_zero_thrust);
  l.get("low_level.stick_per_mps2_z", p.stick_per_mps2_z);
  l.get("low_level.vel_kp_z", p.vel_kp_z);
  l.get("low_level.vel_ki_z", p.vel_ki_z);
  l.get("low_level.vel_i_max_z", p.vel_i_max_z);
  l.get("low_level.max_accel_z", p.max_accel_z);
  l.get("low_level.z_stick_min", p.z_stick_min);
  l.get("low_level.z_stick_max", p.z_stick_max);
  l.get("low_level.z_stick_slew", p.z_stick_slew);
  l.get("low_level.setpoint_timeout", p.setpoint_timeout);
  l.get("low_level.odom_timeout", p.odom_timeout);
  l.get("low_level.z_direct_min_alt", p.z_direct_min_alt);
  l.get("low_level.z_direct_delay", p.z_direct_delay);
  l.get("low_level.z_direct_retry", p.z_direct_retry);
  l.get("low_level.accel_lpf_hz", p.accel_lpf_hz);
}

// puts a drone number into a name format like /drone%d
std::string withId(const std::string& format, int id) {
  char buffer[256];
  std::snprintf(buffer, sizeof(buffer), format.c_str(), id);
  return buffer;
}

}  // namespace

// loads all five yaml groups and throws listing every missing key, then runs validate() and throws listing every invalid value
SwarmControlParams loadAll(rclcpp::Node& node) {
  SwarmControlParams params;  // every field is filled from the YAML below; nothing has a default
  Loader loader(node);
  load(loader, params.swarm);
  load(loader, params.mission);
  load(loader, params.debug);
  load(loader, params.high_level);
  load(loader, params.wave);
  load(loader, params.safety);
  load(loader, params.low_level);
  loader.finish();  // throws listing every missing / wrongly typed key

  const std::vector<std::string> invalid = validate(params);
  if (!invalid.empty()) throw std::runtime_error(Loader::join(invalid, "invalid parameter: "));
  return params;
}

// name of the drone at this index, e.g. drone1 (swarm id + id_offset)
std::string formatDroneName(const SwarmParams& swarm, int index) {
  return "drone" + std::to_string(swarm.swarm_ids.at(static_cast<size_t>(index)) + swarm.id_offset);
}

// builds the topic and service names of every drone: odom, magisros state, take-off hand-off, rpty, arm, take_off, land, set_mode, tracking
std::vector<DroneTopics> resolveTopics(const SwarmParams& swarm) {
  std::vector<DroneTopics> topics;
  for (int i = 0; i < static_cast<int>(swarm.swarm_ids.size()); ++i) {
    const int id = swarm.swarm_ids[static_cast<size_t>(i)] + swarm.id_offset;
    const std::string ns = withId(swarm.namespace_format, id);
    DroneTopics t;
    t.name = formatDroneName(swarm, i);
    t.odom = ns + "/odom";
    t.fcu_state = ns + "/magisros/state";
    t.takeoff_handoff = ns + "/cmd_pos";
    t.rpty = ns + "/rpty";
    t.srv_arm = ns + "/arm";
    t.srv_take_off = ns + "/take_off";
    t.srv_land = ns + "/land";
    t.srv_set_mode = ns + "/magisros/set_mode";
    t.tracking = ns + "/controller/tracking";
    topics.push_back(t);
  }
  return topics;
}

}  // namespace magis_swarm_control
