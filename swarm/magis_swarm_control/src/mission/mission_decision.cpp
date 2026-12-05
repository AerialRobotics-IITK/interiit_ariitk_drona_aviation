#include "magis_swarm_control/mission/mission_decision.hpp"
#include "magis_swarm_control/mission/fault_hold.hpp"
#include "magis_swarm_control/safety/start_spread.hpp"
#include "magis_swarm_control/safety/view_fit.hpp"
#include "magis_swarm_control/low_level_controller/thrust.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <sstream>

namespace magis_swarm_control {

namespace {

// formats a number into text with a printf style format, for the log lines
std::string fmt(const char* format, double a) {
  char buf[64];
  std::snprintf(buf, sizeof(buf), format, a);
  return buf;
}

// says WHICH check froze a move group, with the measured value against its limit (separation checker or collision filter)
std::string describeFreeze(const FreezeDecision& f, const SafetyParams& s, const std::vector<std::string>& names) {
  auto name = [&names](DroneId id) { return id >= 0 && id < static_cast<int>(names.size()) ? names[id] : std::string("?"); };
  char buf[200];
  switch (f.reason) {
    case FaultCode::TOO_CLOSE:
      if (f.b >= 0)   // the separation checker: a pair of drones, centre distance in xy and the vertical offset below dz_layer
        std::snprintf(buf, sizeof(buf), "TOO_CLOSE: %s and %s are %.3f m apart in xy (< d_stop %.2f m) and less than dz_layer %.2f m apart in z",
                      name(f.a).c_str(), name(f.b).c_str(), f.value, s.d_stop, s.dz_layer);
      else            // the collision filter is braking this mover: its velocity was cut because a neighbour is inside the filter zone
        std::snprintf(buf, sizeof(buf), "TOO_CLOSE: the collision filter is braking %s (neighbour centre distance %.3f m, inside the filter zone)",
                      name(f.a).c_str(), f.value);
      break;
    case FaultCode::OFF_PATH:
      std::snprintf(buf, sizeof(buf), "OFF_PATH: %s is %.3f m from its planned path (> tol_path %.2f m)", name(f.a).c_str(), f.value, s.tol_path);
      break;
    case FaultCode::LAGGING:
      std::snprintf(buf, sizeof(buf), "LAGGING: %s is %.3f m from its reference position (> max_lead %.2f m)", name(f.a).c_str(), f.value, s.max_lead);
      break;
    default:
      std::snprintf(buf, sizeof(buf), "%s (value %.3f m)", toString(f.reason), f.value);
  }
  return buf;
}

// name of a formation stage for the log
const char* toString(FormationStage s) {
  switch (s) {
    case FormationStage::SPREAD: return "SPREAD";
    case FormationStage::PLANNING: return "PLANNING";
    case FormationStage::PRECHECK: return "PRECHECK";
    case FormationStage::FLY_MOVE_GROUP: return "FLY_MOVE_GROUP";
    case FormationStage::SETTLE: return "SETTLE";
    case FormationStage::HOLD: return "HOLD";
  }
  return "?";
}

// name of a wave stage for the log
const char* toString(WaveStage s) {
  switch (s) {
    case WaveStage::CHECK: return "CHECK";
    case WaveStage::RUNNING: return "RUNNING";
    case WaveStage::HOLD: return "HOLD";
  }
  return "?";
}

// one line listing the commands waiting for HOVER, for the status blocks
std::string queuedText(const std::deque<OperatorCommand>& pending) {
  std::string s;
  for (size_t i = 0; i < pending.size(); ++i) s += (i ? ", " : "") + toString(pending[i]);
  return s;
}

// true if the swarm state is one of the two formation states
bool isFormationState(SwarmState s) {
  return s == SwarmState::FORMATION_MAKING_CIRCLE || s == SwarmState::FORMATION_MAKING_LINEAR;
}

// true if the drone is on the ground and not armed (disconnected, not ready, ready to arm, landed)
bool isGround(FlightState s) {
  return s == FlightState::DISCONNECTED || s == FlightState::NOT_READY || s == FlightState::READY_DISARMED ||
         s == FlightState::LANDED;
}

}  // namespace

// the issues collected while this state ran, as one line ('none' if there are none)
std::string MissionDecision::StateReport::text() const {
  if (issues.empty()) return "none";
  std::string out;
  for (size_t i = 0; i < issues.size(); ++i) out += (i ? "; " : "") + issues[i];
  return out;
}

// one record per drone, named drone<id>
MissionDecision::MissionDecision(const SwarmControlParams& params, HighLevelController& high_level,
                                 const SeparationChecker& separation)
    : params_(params), high_(high_level), separation_(separation), view_(params.safety.view), checker_(params.mission) {
  const int n = params_.swarm.num_drones;
  for (int i = 0; i < n; ++i) {
    const int hardware = i < static_cast<int>(params_.swarm.swarm_ids.size()) ? params_.swarm.swarm_ids[i] : i + 1;
    names_.push_back("drone" + std::to_string(hardware + params_.swarm.id_offset));
    DroneRecord r;
    r.id = i;
    records_.push_back(r);
  }
}

// ------------------------------------------------------------------------------ state machines

// moves one drone to a new state and logs [FSM] drone: old -> new (caller)
void MissionDecision::changeFlight(DroneRecord& drone, FlightState to, const char* caller, double now,
                                   MissionOutput& out) {
  if (drone.flight == to) return;
  out.log_lines.push_back("[FSM] " + names_[drone.id] + ": " + toString(drone.flight) + " -> " + toString(to) +
                          " (" + caller + ")");
  drone.previous = drone.flight;
  drone.flight = to;
  drone.state_since = now;
  drone.condition_since = -1.0;
}

// moves the swarm to a new state: logs the transition, prints the END block of the old state and the START block of the new one, and starts a fresh issue list
void MissionDecision::changeState(SwarmState to, const char* caller, double now, MissionOutput& out) {
  const bool first = !started_;
  if (!first) {
    if (to == state_) return;
    out.log_lines.push_back(std::string("[FSM] ") + toString(state_) + " -> " + toString(to) + " (" + caller + ")");
    // END block of the old state
    std::string end = std::string("[STATE] <<< ") + toString(state_) + " ENDED     t=" + fmt("%.2f", now - t0_) +
                      " s  (" + fmt("%.1f", now - state_since_) + " s)\n";
    end += std::string("        result         : ") + (!report_.ok() ? "ISSUES: " + report_.text()
                                                          : !report_.stopped.empty() ? "STOPPED by operator (" + report_.stopped + ")"
                                                                                     : std::string("OK")) + "\n";
    end += std::string("        next state     : ") + toString(to) + "\n";
    end += "        drones         : " + droneLine();
    if (!pending_.empty()) end += "\n        queued         : " + queuedText(pending_);
    out.log_lines.push_back(end);
    previous_state_ = state_;
    has_previous_ = true;
    previous_ok_ = report_.ok();
    previous_issues_ = report_.text();
    previous_stopped_ = report_.stopped;
    state_ = to;
  }
  started_ = true;
  state_since_ = now;
  report_ = StateReport();

  // START block of the new state
  std::string start;
  if (state_ == SwarmState::LANDED) {
    start = std::string("[STATE] >>> LANDED STARTED (final)   t=") + fmt("%.2f", now - t0_) + " s\n";
  } else {
    start = std::string("[STATE] >>> ") + toString(state_) + " STARTED   t=" + fmt("%.2f", now - t0_) + " s\n";
  }
  if (has_previous_) {
    start += std::string("        previous state : ") + toString(previous_state_) +
             (!previous_ok_ ? "  ended WITH ISSUES: " + previous_issues_
                            : !previous_stopped_.empty() ? "  ended STOPPED by operator (" + previous_stopped_ + ")"
                                                         : std::string("  ended OK")) + "\n";
  } else {
    start += "        previous state : (node start)\n";
  }
  start += "        drones         : " + droneLine() + "\n";
  if (!pending_.empty()) start += "        queued         : " + queuedText(pending_) + "\n";
  start += "        issues         : " + openIssues();
  out.log_lines.push_back(start);
}

// ------------------------------------------------------------------------------ step

// called every tick, the only place decisions are made. order: faults, service replies, drone readiness, fault timers, landing, state logic, queued commands, new commands
MissionOutput MissionDecision::step(const SwarmSnapshot& snap, const std::vector<FaultEvent>& faults,
                                    const std::vector<ActionResult>& results,
                                    const std::vector<OperatorCommand>& commands, double now) {
  MissionOutput out;
  snap_ = snap;
  // printed times count from the first tick; the clock restarts when Gazebo is relaunched (sim time jumps back)
  if (t0_ < 0.0 || now < last_now_) t0_ = now;
  last_now_ = now;
  if (!started_) changeState(SwarmState::INIT, "node start", now, out);

  applyFaults(faults, now, out);   // safety overrides win: fault events are applied before everything else
  applyResults(results, now, out);
  updateDrones(snap, now, out);
  updateFaults(now, out);
  checkProximity(now, out);
  checkCloseAbort(now, out);
  validateExistingFormation(out);
  updateLanding(now, out);
  checkAllDown(now, out);
  updateSwarm(now, out);
  updateCloseRestart(now, out);   // an aborted formation / wave runs again once the swarm is stable (before the queue)
  // commands that waited for HOVER run first, in the order they were typed
  while (state_ == SwarmState::HOVER && !close_restart_pending_ && !pending_.empty()) {
    const OperatorCommand next = pending_.front();
    pending_.pop_front();
    out.log_lines.push_back("running queued command: " + toString(next));
    handleCommand(next, now, out);
  }
  for (const auto& cmd : commands) {
    // a WAVE while a restart waits (a script's next step: the abort put the swarm in HOVER) runs after the restart, not instead of it
    if (close_restart_pending_ && cmd.type == OperatorCommandType::WAVE && !close_restart_cmds_.empty()) {
      if (close_restart_cmds_.back().type == OperatorCommandType::WAVE) close_restart_cmds_.back() = cmd;
      else close_restart_cmds_.push_back(cmd);
      out.log_lines.push_back("[SAFETY] " + close_restart_who_ + ": " + toString(cmd) + " runs after the restart: " + restartText());
      continue;
    }
    if (close_restart_pending_ && cmd.type != OperatorCommandType::STATUS)   // the operator takes over
      cancelCloseRestart("the operator typed " + toString(cmd), out);
    if (cmd.type == OperatorCommandType::FORMATION || cmd.type == OperatorCommandType::WAVE) close_restarts_ = 0;   // its own count
    const bool urgent = cmd.type == OperatorCommandType::STOP || cmd.type == OperatorCommandType::KILL ||
                        cmd.type == OperatorCommandType::STATUS || cmd.type == OperatorCommandType::LAND;
    if (!urgent && (inFormationState() || inWaveState() || !pending_.empty())) queueCommand(cmd, out);
    else handleCommand(cmd, now, out);
  }
  checkAllDown(now, out);
  return out;
}

// handles the replies of arm, take_off and land: arm accepted -> READY_ARMED, a failure -> abort or error
// replies of other actions are ignored here
void MissionDecision::applyResults(const std::vector<ActionResult>& results, double now, MissionOutput& out) {
  for (const auto& r : results) {
    if (r.drone < 0 || r.drone >= static_cast<int>(records_.size())) continue;
    DroneRecord& d = records_[r.drone];
    if (r.action == DroneAction::LAND && !r.success) {
      const std::string why = "land failed on " + names_[r.drone] + (r.message.empty() ? "" : ": " + r.message);
      out.log_lines.push_back("ERROR " + why + " (KILL disarms it)");
      report_.add(why);
      continue;
    }
    if (r.action == DroneAction::TAKE_OFF && state_ == SwarmState::TAKING_OFF) {
      if (d.flight != FlightState::TAKING_OFF || r.success) continue;
      // refused only because the odometry was stale at that moment (a short camera dropout): ask again a few times
      const bool stale_odom = r.message.find("odom") != std::string::npos;
      if (stale_odom && r.drone < static_cast<int>(takeoff_retries_.size()) && takeoff_retries_[r.drone] < params_.mission.takeoff_retry_max) {
        ++takeoff_retries_[r.drone];
        takeoff_retry_at_[r.drone] = now + params_.mission.takeoff_retry_period;
        out.log_lines.push_back("WARN take_off refused on " + names_[r.drone] + " (" + r.message + "): asked again in " +
                                fmt("%.1f", params_.mission.takeoff_retry_period) + " s (try " + std::to_string(takeoff_retries_[r.drone]) +
                                " of " + std::to_string(params_.mission.takeoff_retry_max) + ", takeoff_retry_max)");
        continue;
      }
      const std::string why = "take_off failed on " + names_[r.drone] + (r.message.empty() ? "" : ": " + r.message);
      out.log_lines.push_back("ERROR " + why);
      report_.add(why);
      d.controller = ControllerState::IDLE;
      changeFlight(d, FlightState::READY_ARMED, "take_off failed", now, out);
      continue;
    }
    if (r.action != DroneAction::ARM || state_ != SwarmState::ARMING) continue;
    if (r.success) {
      if (d.flight == FlightState::READY_DISARMED) changeFlight(d, FlightState::READY_ARMED, "arm accepted", now, out);
    } else if (!arm_failed_) {
      arm_failed_ = true;
      arm_failure_ = "arm failed on " + names_[r.drone] + (r.message.empty() ? "" : ": " + r.message);
    }
  }
}

// true if the point is inside the arena box (the lower z limit is not checked, drones start on the floor)
bool MissionDecision::insideArena(const Vec3& p) const {
  const auto& a = params_.swarm.arena;
  // on the ground z is ~0, so the lower z limit is not applied here
  return p.x() >= a.min.x() && p.x() <= a.max.x() && p.y() >= a.min.y() && p.y() <= a.max.y() &&
         p.z() <= a.max.z();
}

// true if the drone is connected, ok_to_arm, has fresh odom and is inside the arena
bool MissionDecision::readyToArm(const DroneState& d) const {
  return d.fcu.connected && d.fcu.ok_to_arm && d.odom_fresh && insideArena(d.position);
}

// moves drones on the ground between DISCONNECTED, NOT_READY and READY_DISARMED, one step per tick; skipped while arming
void MissionDecision::updateDrones(const SwarmSnapshot& snap, double now, MissionOutput& out) {
  for (size_t i = 0; i < records_.size() && i < snap.drones.size(); ++i) {
    DroneRecord& r = records_[i];
    const DroneState& d = snap.drones[i];
    if (!isGround(r.flight)) continue;
    // while arming, the FCU drops ok_to_arm by itself: keep the drone states until the arm replies are in
    if (state_ == SwarmState::ARMING) continue;
    // one transition per tick
    switch (r.flight) {
      case FlightState::DISCONNECTED:
        if (d.fcu.connected) changeFlight(r, FlightState::NOT_READY, "connected", now, out);
        break;
      case FlightState::NOT_READY:
        if (!d.fcu.connected) changeFlight(r, FlightState::DISCONNECTED, "link lost", now, out);
        else if (readyToArm(d)) changeFlight(r, FlightState::READY_DISARMED, "ok_to_arm, in arena, odom fresh", now, out);
        break;
      case FlightState::READY_DISARMED:
        if (!d.fcu.connected) changeFlight(r, FlightState::DISCONNECTED, "link lost", now, out);
        else if (!readyToArm(d)) changeFlight(r, FlightState::NOT_READY, "no longer ready", now, out);
        break;
      // landed (a normal LAND, or an in-flight KILL): once it is confirmed disarmed on the ground, it re-enters
      // the same DISCONNECTED/NOT_READY/READY_DISARMED cycle as at start-up, so the swarm can be armed again
      // without restarting the controller
      case FlightState::LANDED:
        if (!d.fcu.connected) changeFlight(r, FlightState::DISCONNECTED, "link lost", now, out);
        else if (readyToArm(d)) changeFlight(r, FlightState::READY_DISARMED, "landed, ready to arm again", now, out);
        else changeFlight(r, FlightState::NOT_READY, "landed, not yet ready to arm", now, out);
        break;
      default:
        break;
    }
  }
}

// the logic of the current swarm state: INIT -> PREFLIGHT, ARMING -> ARMED, and the update of take-off, formation and wave
void MissionDecision::updateSwarm(double now, MissionOutput& out) {
  switch (state_) {
    // INIT: goes to PREFLIGHT once no drone is DISCONNECTED
    case SwarmState::INIT: {
      bool all = !records_.empty();
      for (const auto& r : records_) all = all && r.flight != FlightState::DISCONNECTED;
      if (all) changeState(SwarmState::PREFLIGHT, "every drone connected", now, out);
      break;
    }
    // ARMING: all drones armed -> ARMED; an arm failure or arm_timeout -> back to PREFLIGHT
    case SwarmState::ARMING: {
      bool all_armed = true, timed_out = false;
      for (const auto& r : records_) {
        if (r.flight != FlightState::READY_ARMED) {
          all_armed = false;
          if (r.arm_requested_at >= 0.0 && now - r.arm_requested_at > params_.mission.arm_timeout) timed_out = true;
        }
      }
      if (arm_failed_) abortArming(arm_failure_, now, out);
      else if (all_armed) changeState(SwarmState::ARMED, "all drones armed", now, out);
      else if (timed_out) abortArming("arm_timeout (" + fmt("%.1f", params_.mission.arm_timeout) + " s)", now, out);
      break;
    }
    case SwarmState::TAKING_OFF:
      updateTakeoff(now, out);
      break;
    case SwarmState::FORMATION_MAKING_CIRCLE:
    case SwarmState::FORMATION_MAKING_LINEAR:
      updateFormation(now, out);
      break;
    case SwarmState::WAVE:
      updateWave(now, out);
      break;
    // LANDED: same threshold as INIT -> PREFLIGHT (every drone reconnected); ARM itself still checks every
    // drone is READY_DISARMED, same as any other PREFLIGHT
    case SwarmState::LANDED: {
      bool all = !records_.empty();
      for (const auto& r : records_) all = all && r.flight != FlightState::DISCONNECTED;
      if (all) changeState(SwarmState::PREFLIGHT, "every drone landed and reconnected", now, out);
      break;
    }
    default:
      break;
  }
}

// TAKEOFF command: refused unless ARMED, h inside the arena, no open fault, every drone below h
// sends take_off to every drone with the climb h - z0 and goes to TAKING_OFF
void MissionDecision::startTakeoff(const OperatorCommand& cmd, double now, MissionOutput& out) {
  if (state_ != SwarmState::ARMED) {
    warn(std::string("TAKEOFF refused: swarm is in ") + toString(state_) + ", TAKEOFF needs ARMED", out);
    return;
  }
  const double h = cmd.height > 0.0 ? cmd.height : params_.mission.takeoff_height;
  if (h < params_.mission.takeoff_min_height) {
    warn("TAKEOFF refused: h " + fmt("%.2f", h) + " m is below takeoff_min_height " + fmt("%.2f", params_.mission.takeoff_min_height) +
             " m (mission.yaml)",
         out);
    return;
  }
  if (view_.ceilingOn() && h > view_.ceilingZ() - params_.safety.view.field_width) {
    warn("TAKEOFF refused: h " + fmt("%.2f", h) + " m is inside the force field of the camera view ceiling (" + fmt("%.2f", view_.ceilingZ()) +
             " m, field " + fmt("%.2f", params_.safety.view.field_width) + " m): at most " +
             fmt("%.2f", view_.ceilingZ() - params_.safety.view.field_width) + " m (safety.yaml camera_view.ceiling)",
         out);
    return;
  }
  const auto& a = params_.swarm.arena;
  if (h < a.min.z() || h > a.max.z()) {
    warn("TAKEOFF refused: h " + fmt("%.2f", h) + " m outside z range [" + fmt("%.2f", a.min.z()) +
             ", " + fmt("%.2f", a.max.z()) + "] m",
         out);
    return;
  }
  bool ok = true;
  for (const auto& r : records_) {
    if (r.fault != FaultState::NONE) {
      warn("TAKEOFF refused: " + names_[r.id] + " fault " + toString(r.fault) + " (" + toString(r.fault_cause) +
               "), disarm and ARM again",
           out);
      ok = false;
    }
  }
  for (size_t i = 0; i < records_.size() && i < snap_.drones.size(); ++i) {
    const double lift = h - snap_.drones[i].position.z();
    if (lift <= 0.0) {
      warn("TAKEOFF refused: " + names_[i] + " at z " + fmt("%.2f", snap_.drones[i].position.z()) +
               " m, not below h " + fmt("%.2f", h) + " m",
           out);
      ok = false;
    }
  }
  // a drone standing far outside the clear camera view: its hold point would be pulled in by more than takeoff_max_view_pull,
  // a sideways dash just off the floor. 1 Dec 2026: drone4 took off from (-0.70, -1.42) (pulled 85 cm, facing -145 deg) and the
  // flight controller flagged a crash 1.1 s later. Also catches a pose that flipped at the edge of the picture.
  for (size_t i = 0; i < records_.size() && i < snap_.drones.size(); ++i) {
    const Vec3& p = snap_.drones[i].position;
    const Vec3 above(p.x(), p.y(), h);
    const double pull = (pullIntoView(view_, above, params_.safety.view.field_width) - above).norm();
    if (pull > params_.mission.takeoff_max_view_pull) {
      warn("TAKEOFF refused: " + names_[i] + " at (" + fmt("%.2f", p.x()) + ", " + fmt("%.2f", p.y()) + ") is " + fmt("%.0f", 100.0 * pull) +
               " cm outside the clear camera view at h (limit " + fmt("%.0f", 100.0 * params_.mission.takeoff_max_view_pull) +
               " cm): put it down further inside",
           out);
      ok = false;
    }
  }
  if (!ok) return;
  if (!params_.mission.takeoff_together)
    out.log_lines.push_back("WARN takeoff_together is false, but only take-off together is implemented: taking off together");
  takeoff_height_ = h;
  clearExistingFormation("TAKEOFF started", out);
  changeState(SwarmState::TAKING_OFF, "TAKEOFF command", now, out);
  takeoff_close_pairs_.clear();
  for (auto& r : records_) {
    r.start_position = snap_.drones[r.id].position;   // (x0, y0, z0)
    r.takeoff_target = Vec3(r.start_position.x(), r.start_position.y(), h);   // pulled into the camera view at the hand-off
    r.controller = ControllerState::IDLE;
  }
  planTakeoffGroups(out);
  launchTakeoffGroup(0, now, out);
}

// the waves of the take-off stagger (safety.takeoff_stagger): no two drones closer than min_gap_xy (XY) in one wave, the fewest waves,
// the most drones early. One wave of everybody when it is off or nobody is close. Never refuses.
void MissionDecision::planTakeoffGroups(MissionOutput& out) {
  const TakeoffStaggerParams& p = params_.safety.stagger;
  takeoff_groups_.clear();
  takeoff_group_ = 0;
  stagger_path_.assign(records_.size(), {});
  stagger_hold_.assign(records_.size(), 0);
  room_movers_.clear();
  room_tried_ = false;
  release_noted_group_ = -1;
  release_next_try_ = -1.0;
  shift_plan_ = false;
  shift_side_above_.assign(records_.size(), 0.0);
  takeoff_retries_.assign(records_.size(), 0);
  takeoff_retry_at_.assign(records_.size(), -1.0);
  shift_wait_since_ = -1.0;
  shift_wait_logged_ = false;
  const size_t n = std::min(records_.size(), snap_.drones.size());
  std::vector<Vec3> spots;
  for (size_t i = 0; i < n; ++i) spots.push_back(snap_.drones[i].position);
  const Vec3 cam = view_.valid() ? view_.centre() : Vec3::Zero();
  const StaggerWaves w = planTakeoffWaves(spots, p, view_.valid() ? &cam : nullptr);
  for (const auto& wave : w.waves) {
    takeoff_groups_.emplace_back();
    for (int i : wave) takeoff_groups_.back().push_back(records_[i].id);
  }
  if (takeoff_groups_.size() < 2) return;
  std::string text = "[TAKEOFF] take-off stagger: " + std::to_string(w.close_pairs.size()) + " pair(s) closer than " +
                     fmt("%.0f", 100.0 * p.min_gap_xy) + " cm (XY) on the floor:";
  for (const auto& c : w.close_pairs)
    text += " " + names_[records_[c.first].id] + "/" + names_[records_[c.second].id] + " " +
            fmt("%.0f", 100.0 * (spots[c.first] - spots[c.second]).head<2>().norm()) + " cm";
  if (p.enabled && p.shift_early) {
    // SHIFT EARLY: the whole take-off is planned now, once, before any motor spins (safety/takeoff_stagger.hpp, part 4)
    StaggerScene base;
    base.view = &view_;
    base.field_width = params_.safety.view.field_width;
    base.arena = params_.swarm.arena;
    base.h = takeoff_height_;
    const auto t0 = std::chrono::steady_clock::now();
    const ShiftPlan plan = planShiftEarly(spots, w.waves, base, p);
    const double ms = 1000.0 * std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    if (plan.ok) {
      shift_plan_ = true;
      takeoff_groups_.clear();
      for (const auto& wave : plan.waves) {
        takeoff_groups_.emplace_back();
        for (int i : wave) {
          const DroneId id = records_[i].id;
          takeoff_groups_.back().push_back(id);
          records_[id].takeoff_target = plan.final_point[i];
          shift_side_above_[id] = plan.waypoints[i].empty() ? 0.0 : plan.side_height[i] - spots[i].z();
          if (plan.waypoints[i].empty()) stagger_hold_[id] = 1;   // the last wave: straight up to this hold point
          else stagger_path_[id] = plan.waypoints[i];             // an early wave: climb, sideways, climb
        }
      }
      text += "\n        mode shift_early: " + std::to_string(takeoff_groups_.size()) + " waves (the fewest" + (w.exact ? "" : ", DSATUR") +
              "), planned NOW for the whole take-off in " + fmt("%.0f", ms) + " ms (" + std::to_string(plan.orders_tried) +
              " wave order(s) tried), total sideways move " + fmt("%.2f", plan.total_move) +
              " m; the early waves slide aside, the LAST wave climbs straight up; the next wave lifts off when every drone already "
              "launched is within " + fmt("%.2f", p.release_xy_tol) + " m of its point:";
      for (size_t g = 0; g < plan.waves.size(); ++g) {
        text += "\n        wave " + std::to_string(g + 1) + (g + 1 == plan.waves.size() ? " (straight up)" : "") + ":";
        for (int i : plan.waves[g])
          text += "\n          " + names_[records_[i].id] + " from (" + fmt("%.2f", spots[i].x()) + ", " + fmt("%.2f", spots[i].y()) +
                  "): " + plan.notes[i];
      }
      out.log_lines.push_back(text);
      return;
    }
    out.log_lines.push_back("WARN [TAKEOFF] shift_early has no plan (" + plan.note + ", " + std::to_string(plan.orders_tried) +
                            " order(s) tried in " + fmt("%.0f", ms) + " ms): falling back to shift_late for this take-off. "
                            "Put the drones further apart or more inside the camera view next time.");
  }
  const std::string when = p.release_height > 0.0
                               ? "when every drone of the wave before it is " + fmt("%.2f", p.release_height) + " m up (it climbs on to h)"
                               : std::string("when the one before it is steady");
  text += "\n        " + std::to_string(takeoff_groups_.size()) + " waves, the fewest possible" + (w.exact ? "" : " (DSATUR)") +
          "; a later wave lifts off " + when + ", on points chosen right then:";
  for (size_t g = 0; g < takeoff_groups_.size(); ++g) {
    text += "\n        wave " + std::to_string(g + 1) + ":";
    for (DroneId id : takeoff_groups_[g]) text += " " + names_[id];
  }
  out.log_lines.push_back(text);
}

// the live world of the take-off stagger: every drone in the air (hold point and measured position) and every drone on the floor,
// except the drones of `wave`
StaggerScene MissionDecision::staggerScene(const std::vector<DroneId>& wave) const {
  StaggerScene s;
  s.view = &view_;
  s.field_width = params_.safety.view.field_width;
  s.arena = params_.swarm.arena;
  s.h = takeoff_height_;
  for (const auto& r : records_) {
    if (r.id >= static_cast<int>(snap_.drones.size())) continue;
    if (std::find(wave.begin(), wave.end(), r.id) != wave.end()) continue;
    const Vec3& at = snap_.drones[r.id].position;
    if (isAirborne(r.flight) && !(r.flight == FlightState::TAKING_OFF && r.controller != ControllerState::ACTIVE)) {
      AirborneDrone a;
      a.measured = at;
      if (r.flight == FlightState::TAKING_OFF)
        a.hold = r.takeoff_target;   // still climbing (early release): where it ends up; `measured` is where it is now (both count)
      else if (!high_.lastReference(r.id, &a.hold))
        a.hold = at;
      s.airborne.push_back(a);
    } else if (snap_.drones[r.id].stamp >= 0.0) {
      s.ground.push_back(at);
    }
  }
  return s;
}

// take_off for the drones of wave `group`. Wave 1: straight up, to hold points that hide no drone left on the floor. A later wave: its
// paths are built now from the live positions; a drone without any path first gets room (a hovering drone moves, the launch waits for
// it, once per wave); a drone that still has none stays on the floor (ERROR), the others fly.
bool MissionDecision::launchTakeoffGroup(size_t group, double now, MissionOutput& out, bool early) {
  const TakeoffStaggerParams& p = params_.safety.stagger;
  const size_t prev_group = takeoff_group_;
  const double prev_started = takeoff_started_;
  takeoff_group_ = group;
  takeoff_started_ = now;
  if (group >= takeoff_groups_.size()) return true;
  const std::vector<DroneId> wave = takeoff_groups_[group];
  std::vector<Vec3> spots;
  for (DroneId id : wave) spots.push_back(snap_.drones[id].position);
  std::vector<char> go(wave.size(), 1);
  const bool staggered = p.enabled && takeoff_groups_.size() > 1 && !shift_plan_;   // shift_early: everything was planned at TAKEOFF
  const std::string wname = "wave " + std::to_string(group + 1) + " of " + std::to_string(takeoff_groups_.size());
  if (staggered) {
    StaggerScene scene = staggerScene(wave);
    scene.floor_z = spots.empty() ? 0.0 : spots.front().z();
    for (const Vec3& sp : spots) scene.floor_z = std::min(scene.floor_z, sp.z());
    if (group == 0) {
      std::vector<std::string> notes;
      const std::vector<Vec3> holds = placeFirstWave(spots, scene, p, &notes);
      for (size_t k = 0; k < wave.size(); ++k) {
        records_[wave[k]].takeoff_target = holds[k];
        stagger_hold_[wave[k]] = 1;
        if (k < notes.size() && !notes[k].empty()) out.log_lines.push_back("[TAKEOFF] " + names_[wave[k]] + " (" + wname + "): " + notes[k]);
      }
    } else {
      std::vector<DroneId> airborne_ids;   // the same order as scene.airborne
      for (const auto& r : records_)
        if (r.id < static_cast<int>(snap_.drones.size()) && std::find(wave.begin(), wave.end(), r.id) == wave.end() &&
            isAirborne(r.flight) && !(r.flight == FlightState::TAKING_OFF && r.controller != ControllerState::ACTIVE))
          airborne_ids.push_back(r.id);
      std::vector<StaggerPath> paths = placeWave(spots, scene, p);
      if (early && std::any_of(paths.begin(), paths.end(), [](const StaggerPath& s) { return !s.ok; })) {
        takeoff_group_ = prev_group;   // not now: the wave waits until the one before it hovers (make room needs hovering drones)
        takeoff_started_ = prev_started;
        return false;
      }
      if (!room_tried_) {   // no path: a hovering drone moves to make room, then this wave is placed again
        room_tried_ = true;
        for (size_t k = 0; k < wave.size(); ++k) {
          if (paths[k].ok) continue;
          const RoomMove m = makeRoom(spots[k], spots, scene, p);
          if (!m.found || m.airborne_index < 0 || m.airborne_index >= static_cast<int>(airborne_ids.size())) continue;
          const DroneId mover = airborne_ids[m.airborne_index];
          std::string note;
          const std::string refusal = high_.startGoto(mover, m.to, snap_, note);
          if (!refusal.empty()) {
            out.log_lines.push_back("WARN [TAKEOFF] " + names_[mover] + " cannot move to make room: " + refusal);
            continue;
          }
          room_movers_.push_back(mover);
          scene.airborne[m.airborne_index].hold = scene.airborne[m.airborne_index].measured = m.to;
          out.log_lines.push_back("[TAKEOFF] " + wname + ": " + names_[wave[k]] + " has no path (" + paths[k].note + "); " + names_[mover] + " " +
                                  m.note + " (" + note + "), the wave lifts off when it has arrived");
        }
        if (!room_movers_.empty()) return true;   // updateTakeoff calls this again when every mover has arrived
      }
      room_tried_ = false;
      for (size_t k = 0; k < wave.size(); ++k) {
        if (paths[k].ok) {
          stagger_path_[wave[k]] = paths[k].waypoints;
          records_[wave[k]].takeoff_target = paths[k].final_point;
          out.log_lines.push_back("[TAKEOFF] " + wname + ": " + names_[wave[k]] + " from (" + fmt("%.2f", spots[k].x()) + ", " +
                                  fmt("%.2f", spots[k].y()) + ") " + paths[k].note);
        } else {
          go[k] = 0;
          out.log_lines.push_back("ERROR [TAKEOFF] " + wname + ": " + names_[wave[k]] + " stays on the floor: " + paths[k].note);
          report_.add(names_[wave[k]] + " stayed on the floor (take-off stagger: no path)");
        }
      }
    }
  }
  for (size_t k = 0; k < wave.size(); ++k) {
    if (!go[k]) continue;
    DroneRecord& r = records_[wave[k]];
    r.start_position = snap_.drones[r.id].position;
    r.controller = ControllerState::IDLE;
    r.condition_since = -1.0;
    ActionRequest req;
    req.drone = r.id;
    req.action = DroneAction::TAKE_OFF;
    req.value = takeoff_height_ - r.start_position.z();   // magisros wants the altitude above the start point
    out.actions.push_back(req);
    const std::string why = group == 0 ? std::string("TAKEOFF command") : "take-off " + wname;
    changeFlight(r, FlightState::TAKING_OFF, why.c_str(), now, out);
  }
  if (group == 0) return true;
  // proximity_land exemption: a drone of this wave and a hovering (or, after an early release, still climbing) drone it stood close
  // to, until they are apart
  for (const DroneRecord& a : records_) {
    const bool up = a.flight == FlightState::HOVER || (a.flight == FlightState::TAKING_OFF && a.controller == ControllerState::ACTIVE);
    if (!up) continue;
    for (size_t k = 0; k < wave.size(); ++k)
      if (go[k] && (snap_.drones[a.id].position - spots[k]).head<2>().norm() < p.min_gap_xy) takeoff_close_pairs_.push_back({a.id, wave[k]});
  }
  return true;
}

// takeoff_stagger.release_height: the next wave lifts off as soon as every drone of the current one is release_height above its spot
// (they climb on to h and stay in TAKING_OFF until they are steady). No path yet without moving a drone (a drone of the wave before
// swings over a spot, its shadow is in the way, ...): tried again every release_retry_period until the wave before hovers; then the
// normal "steady at h" launch (with make room) takes over. True when the next wave was launched.
bool MissionDecision::releaseNextWave(double now, MissionOutput& out) {
  const TakeoffStaggerParams& p = params_.safety.stagger;
  if (shift_plan_) return releaseShiftWave(now, out);
  if (!p.enabled || p.release_height <= 0.0 || !takeoffGroupsPending() || !room_movers_.empty()) return false;
  if (now < release_next_try_) return false;
  std::vector<ReleaseDrone> wave;
  for (DroneId id : takeoff_groups_[takeoff_group_]) {
    if (id >= static_cast<int>(snap_.drones.size())) continue;
    const DroneRecord& r = records_[id];
    ReleaseDrone d;
    d.taking_off = r.flight == FlightState::TAKING_OFF;
    d.faulty = r.fault != FaultState::NONE;
    d.active = r.controller == ControllerState::ACTIVE;
    d.height = snap_.drones[id].position.z() - r.start_position.z();
    wave.push_back(d);
  }
  if (!staggerWaveReleased(wave, p.release_height)) return false;
  const size_t done = takeoff_group_;
  if (!launchTakeoffGroup(done + 1, now, out, true)) {
    release_next_try_ = now + p.release_retry_period;
    if (release_noted_group_ != static_cast<long>(done)) {
      release_noted_group_ = static_cast<long>(done);
      out.log_lines.push_back("[TAKEOFF] wave " + std::to_string(done + 1) + " is " + fmt("%.2f", p.release_height) +
                              " m up, but wave " + std::to_string(done + 2) + " has no path without moving a drone yet: tried again every " +
                              fmt("%.1f", p.release_retry_period) + " s until wave " + std::to_string(done + 1) + " hovers");
    }
    return false;
  }
  release_next_try_ = -1.0;
  out.log_lines.push_back("[TAKEOFF] wave " + std::to_string(done + 1) + " is " + fmt("%.2f", p.release_height) +
                          " m up (release_height), it climbs on to h: wave " + std::to_string(done + 2) + " lifts off now");
  return true;
}

// shift_early: the next wave lifts off when every drone launched so far has finished its sideways move (within release_xy_tol of its
// planned point, at its side height). Nothing is planned here; a drone off its point only makes the next wave wait (logged once
// after 2 s, with who and how far).
bool MissionDecision::releaseShiftWave(double now, MissionOutput& out) {
  const TakeoffStaggerParams& p = params_.safety.stagger;
  if (!takeoffGroupsPending()) return false;
  std::vector<ShiftReleaseDrone> launched;
  std::string worst;
  double worst_err = -1.0;
  for (size_t g = 0; g <= takeoff_group_ && g < takeoff_groups_.size(); ++g)
    for (DroneId id : takeoff_groups_[g]) {
      if (id >= static_cast<int>(snap_.drones.size())) continue;
      const DroneRecord& r = records_[id];
      ShiftReleaseDrone d;
      d.taking_off = r.flight == FlightState::TAKING_OFF;
      d.faulty = r.fault != FaultState::NONE;
      d.active = r.controller == ControllerState::ACTIVE;
      d.xy_error = (snap_.drones[id].position - r.takeoff_target).head<2>().norm();
      d.height = snap_.drones[id].position.z() - r.start_position.z();
      d.side_above = id < static_cast<int>(shift_side_above_.size()) ? shift_side_above_[id] : 0.0;
      // the reference has finished the sideways legs: it is at the final point's x/y and above the side height (the final climb)
      Vec3 ref;
      const bool has_path = id < static_cast<int>(stagger_path_.size()) && !stagger_path_[id].empty();
      d.path_done = !has_path || (high_.lastReference(id, &ref) && (ref - r.takeoff_target).head<2>().norm() < 0.01 &&
                                  ref.z() > stagger_path_[id].front().z() + 0.01);
      launched.push_back(d);
      if (d.taking_off && !d.faulty && d.active && d.xy_error > worst_err) {
        worst_err = d.xy_error;
        worst = names_[id];
      }
    }
  if (!shiftWaveReleased(launched, p.release_xy_tol)) {
    if (shift_wait_since_ < 0.0) shift_wait_since_ = now;
    if (!shift_wait_logged_ && now - shift_wait_since_ > 2.0 && worst_err > p.release_xy_tol) {
      shift_wait_logged_ = true;
      out.log_lines.push_back("[TAKEOFF] wave " + std::to_string(takeoff_group_ + 2) + " waits: " + worst + " is " +
                              fmt("%.2f", worst_err) + " m from its planned point (release_xy_tol " + fmt("%.2f", p.release_xy_tol) + " m)");
    }
    return false;
  }
  shift_wait_since_ = -1.0;
  shift_wait_logged_ = false;
  const size_t done = takeoff_group_;
  launchTakeoffGroup(done + 1, now, out);
  out.log_lines.push_back("[TAKEOFF] every drone of waves 1.." + std::to_string(done + 1) +
                          " is at its planned point: wave " + std::to_string(done + 2) + " of " + std::to_string(takeoff_groups_.size()) +
                          (done + 2 == takeoff_groups_.size() ? " (the last one, straight up)" : "") + " lifts off now");
  return true;
}

// two airborne drones (3-D centre distance) closer than proximity_land.distance: both land at once
void MissionDecision::checkProximity(double now, MissionOutput& out) {
  const auto& s = params_.safety;
  if (!s.proximity_land_enabled) return;
  if (state_ != SwarmState::TAKING_OFF) takeoff_close_pairs_.clear();
  const size_t n = std::min(records_.size(), snap_.drones.size());
  for (size_t i = 0; i < n; ++i) {
    for (size_t j = i + 1; j < n; ++j) {
      DroneRecord& a = records_[i];
      DroneRecord& b = records_[j];
      if (!isAirborne(a.flight) || !isAirborne(b.flight)) continue;
      if (snap_.drones[i].stamp < 0.0 || snap_.drones[j].stamp < 0.0) continue;
      if (!snap_.drones[i].odom_fresh || !snap_.drones[j].odom_fresh) continue;
      const bool a_down = a.flight == FlightState::LANDING, b_down = b.flight == FlightState::LANDING;
      if (a_down && b_down) continue;
      const double d = (snap_.drones[i].position - snap_.drones[j].position).norm();
      bool exempt = false;
      for (size_t k = 0; k < takeoff_close_pairs_.size(); ++k) {
        const auto& p = takeoff_close_pairs_[k];
        if (!((p.first == a.id && p.second == b.id) || (p.first == b.id && p.second == a.id))) continue;
        if (d >= s.proximity_land_distance) takeoff_close_pairs_.erase(takeoff_close_pairs_.begin() + k);   // apart: normal rules from here
        else exempt = true;
        break;
      }
      const auto key = std::make_pair(static_cast<DroneId>(i), static_cast<DroneId>(j));
      if (exempt || d >= s.proximity_land_distance) {
        proximity_since_.erase(key);
        continue;
      }
      auto it = proximity_since_.find(key);
      if (it == proximity_since_.end()) it = proximity_since_.emplace(key, now).first;
      if (now - it->second < s.proximity_land_persist_time) continue;   // a short dip (noise, a swing) does not land two drones
      proximity_since_.erase(key);
      out.log_lines.push_back("ERROR [SAFETY] PROXIMITY: " + names_[i] + " and " + names_[j] + " are " + fmt("%.1f", 100.0 * d) +
                              " cm apart for " + fmt("%.1f", s.proximity_land_persist_time) + " s (limit " +
                              fmt("%.0f", 100.0 * s.proximity_land_distance) + " cm): landing");
      report_.add("PROXIMITY " + names_[i] + "/" + names_[j] + " " + fmt("%.1f", 100.0 * d) + " cm");
      const std::string why_a = "PROXIMITY: " + fmt("%.1f", 100.0 * d) + " cm from " + names_[j];
      const std::string why_b = "PROXIMITY: " + fmt("%.1f", 100.0 * d) + " cm from " + names_[i];
      if (!a_down && a.fault != FaultState::F2_EMERGENCY_STOP) landDrone(a, why_a.c_str(), now, out);
      if (!b_down && b.fault != FaultState::F2_EMERGENCY_STOP) landDrone(b, why_b.c_str(), now, out);
    }
  }
}

// every tick of TAKING_OFF: on the hand-off sets the hold point (x0, y0, h) and makes the controller ACTIVE
// when every drone has stayed within tolerance for hover_hold_time -> HOVER, or takeoff_timeout
void MissionDecision::updateTakeoff(double now, MissionOutput& out) {
  const auto& m = params_.mission;
  for (size_t id = 0; id < takeoff_retry_at_.size() && id < records_.size(); ++id) {   // take_off asked again (takeoff_retry_max)
    if (takeoff_retry_at_[id] < 0.0 || now < takeoff_retry_at_[id]) continue;
    takeoff_retry_at_[id] = -1.0;
    DroneRecord& r = records_[id];
    if (r.flight != FlightState::TAKING_OFF || r.controller == ControllerState::ACTIVE) continue;
    ActionRequest req;
    req.drone = r.id;
    req.action = DroneAction::TAKE_OFF;
    req.value = takeoff_height_ - r.start_position.z();
    out.actions.push_back(req);
  }
  if (!room_movers_.empty()) {   // take-off stagger: hovering drones make room; the next wave lifts off when they have arrived
    for (DroneId id : room_movers_)
      if (high_.gotoActive(id)) return;
    room_movers_.clear();
    launchTakeoffGroup(takeoff_group_, now, out);
    return;
  }
  bool any_flying = false, all_steady = true, any_active = false, any_taking_off = false;
  for (auto& r : records_) {
    if (r.flight != FlightState::TAKING_OFF) continue;
    any_taking_off = true;                                   // also a drone in F1: it is still in the air
    if (r.fault != FaultState::NONE) continue;               // a faulty drone is not waited for
    any_flying = true;
    const DroneState& d = snap_.drones[r.id];
    // magisros lifted off 0.25 m and handed over: from here this node flies the drone to (x0, y0, h)
    if (d.takeoff_handoff && r.controller != ControllerState::ACTIVE && r.id < static_cast<int>(stagger_path_.size()) &&
        !stagger_path_[r.id].empty()) {
      // a later wave of the take-off stagger: the straight lines built for it at the launch (climb, sideways, climb)
      r.controller = ControllerState::ACTIVE;
      const std::string what = high_.startTakeoffPath(r.id, d.position, stagger_path_[r.id]);
      out.log_lines.push_back(names_[r.id] + ": take-off hand-off received, controller ACTIVE, take-off stagger path: " + what);
    } else if (d.takeoff_handoff && r.controller != ControllerState::ACTIVE) {
      // (x0, y0, h), pulled into the clear part of the camera view: a point near the edge is never reached (the force field holds
      // the drone off it) and the take-off would never settle (1 Dec: drone3 started at y 0.77, wall 0.73, 18 cm off all flight).
      // Wave 1 of the take-off stagger: the hold point chosen at the launch (pulled in, hiding no drone left on the floor)
      const Vec3 above(r.start_position.x(), r.start_position.y(), takeoff_height_);
      if (!(r.id < static_cast<int>(stagger_hold_.size()) && stagger_hold_[r.id]))
        r.takeoff_target = pullIntoView(view_, above, params_.safety.view.field_width);
      high_.setHold(r.id, r.takeoff_target);
      r.controller = ControllerState::ACTIVE;
      const Vec3 moved = d.position - r.start_position;   // what the firmware lift-off did (it has no xy position hold)
      out.log_lines.push_back(names_[r.id] + ": take-off hand-off received, controller ACTIVE, hold point (" +
                              fmt("%.2f", r.takeoff_target.x()) + ", " + fmt("%.2f", r.takeoff_target.y()) + ", " +
                              fmt("%.2f", takeoff_height_) + "); during the firmware lift-off it drifted " +
                              fmt("%.1f", 100.0 * moved.head<2>().norm()) + " cm in xy and rose " + fmt("%.1f", 100.0 * moved.z()) + " cm");
      const double shift = (r.takeoff_target - above).norm();
      if (shift > 0.005)
        out.log_lines.push_back("WARN " + names_[r.id] + ": take-off spot (" + fmt("%.2f", above.x()) + ", " + fmt("%.2f", above.y()) +
                                ") is closer than field_width " + fmt("%.2f", params_.safety.view.field_width) +
                                " m to the camera view edge at h: hold point moved " + fmt("%.0f", 100.0 * shift) +
                                " cm inward. Put the drone down further inside next time.");
    }
    if (r.controller != ControllerState::ACTIVE) {
      all_steady = false;
      continue;
    }
    any_active = true;
    const bool steady = std::abs(d.position.z() - takeoff_height_) <= m.initial_settle_pos_tol &&
                        (d.position.head<2>() - r.takeoff_target.head<2>()).norm() <= m.initial_settle_drift_tol;
    if (!steady) {
      r.condition_since = -1.0;
      all_steady = false;
    } else {
      if (r.condition_since < 0.0) r.condition_since = now;
      if (now - r.condition_since < m.hover_hold_time) all_steady = false;
    }
  }
  if (!any_taking_off) {   // every take_off of this group was refused (or its drones have landed)
    if (takeoffGroupsPending()) {
      launchTakeoffGroup(takeoff_group_ + 1, now, out);
      return;
    }
    bool others_up = false;
    for (const auto& r : records_) others_up = others_up || isAirborne(r.flight);
    if (others_up) changeState(SwarmState::HOVER, "take-off finished", now, out);
    else changeState(SwarmState::ARMED, "no drone took off", now, out);
    return;
  }
  if (!any_flying) return;   // every drone in the air is in F1 (odometry lost): keep TAKING_OFF, they recover or land (fault_persist_time)
  if (releaseNextWave(now, out)) return;   // the wave is release_height up: the next one lifts off now, it climbs on
  // a group is done: its drones are in HOVER and the next group (the drones that stood close to them) takes off
  auto group_done = [&](const char* caller) {
    for (auto& r : records_) {
      if (r.flight != FlightState::TAKING_OFF) continue;
      if (r.controller == ControllerState::ACTIVE) changeFlight(r, FlightState::HOVER, caller, now, out);
      else changeFlight(r, FlightState::READY_ARMED, "no hand-off, stays on the ground", now, out);
    }
    launchTakeoffGroup(takeoff_group_ + 1, now, out);
  };
  if (all_steady) {
    if (takeoffGroupsPending()) group_done("take-off group steady at h");
    else finishTakeoff("every drone steady at h", now, out);
  } else if (now - takeoff_started_ > m.takeoff_timeout) {
    const std::string why = "takeoff_timeout (" + fmt("%.1f", m.takeoff_timeout) + " s)";
    out.log_lines.push_back("ERROR take-off failed: " + why);
    report_.add(why);
    if (!any_active) {
      for (auto& r : records_)
        if (r.flight == FlightState::TAKING_OFF) changeFlight(r, FlightState::READY_ARMED, "take-off timeout", now, out);
      if (takeoffGroupsPending()) {
        launchTakeoffGroup(takeoff_group_ + 1, now, out);
      } else {
        bool others_up = false;
        for (const auto& r : records_) others_up = others_up || isAirborne(r.flight);
        if (others_up) changeState(SwarmState::HOVER, "take-off timeout, the earlier groups are airborne", now, out);
        else changeState(SwarmState::ARMED, "take-off timeout, no drone airborne", now, out);
      }
    } else {
      out.log_lines.push_back("WARN take-off timeout: continuing with the drones that handed over; the others stay armed on the ground");
      if (takeoffGroupsPending()) group_done("take-off timeout");
      else finishTakeoff("take-off timeout", now, out);
    }
  }
}

// drones with a hand-off go to HOVER, the others back to READY_ARMED, then the swarm goes to HOVER
void MissionDecision::finishTakeoff(const char* caller, double now, MissionOutput& out) {
  for (auto& r : records_) {
    if (r.flight != FlightState::TAKING_OFF) continue;
    if (r.controller == ControllerState::ACTIVE) changeFlight(r, FlightState::HOVER, caller, now, out);
    else changeFlight(r, FlightState::READY_ARMED, "no hand-off, stays on the ground", now, out);
  }
  changeState(SwarmState::HOVER, caller, now, out);
}

// ARM command accepted: goes to ARMING, clears old KILL faults on the ground and sends arm to every drone
void MissionDecision::startArming(double now, MissionOutput& out) {
  arm_failed_ = false;
  arm_failure_.clear();
  changeState(SwarmState::ARMING, "ARM command", now, out);
  for (auto& r : records_) {
    if (r.fault == FaultState::F2_EMERGENCY_STOP && isGround(r.flight)) {   // a KILL on the ground ends with the next ARM
      out.log_lines.push_back("[FAULT] " + names_[r.id] + ": F2_EMERGENCY_STOP cleared by the ARM command");
      r.fault = FaultState::NONE;
      r.fault_cause = FaultCode::NONE;
      r.fault_since = -1.0;
    }
    r.arm_requested_at = now;
    ActionRequest a;
    a.drone = r.id;
    a.action = DroneAction::ARM;
    out.actions.push_back(a);
  }
}

// arm failed or timed out: disarms every drone and goes back to PREFLIGHT
void MissionDecision::abortArming(const std::string& reason, double now, MissionOutput& out) {
  out.log_lines.push_back("ERROR ARM failed: " + reason + ". Disarming every drone, back to PREFLIGHT");
  report_.add(reason);
  for (auto& r : records_) {
    ActionRequest a;
    a.drone = r.id;
    a.action = DroneAction::DISARM;
    out.actions.push_back(a);
    r.arm_requested_at = -1.0;
    if (r.flight == FlightState::READY_ARMED) changeFlight(r, FlightState::READY_DISARMED, "arm aborted", now, out);
  }
  arm_failed_ = false;
  changeState(SwarmState::PREFLIGHT, "arm failed", now, out);
}

// ------------------------------------------------------------------------------ commands

// logs that the operator stopped something; this is not an issue
void MissionDecision::operatorStop(const std::string& text, MissionOutput& out) {
  out.log_lines.push_back("[STOP] " + text);   // an operator action, not an error: no issue is recorded
  report_.stopped = "STOP command";
}

// logs a WARN line and adds it to the issues of the current state
void MissionDecision::warn(const std::string& text, MissionOutput& out) {
  out.log_lines.push_back("WARN " + text);
  report_.add(text);
}

// decides what an operator command does in the current state (ARM, TAKEOFF, FORMATION, WAVE, STOP, LAND, KILL, STATUS)
void MissionDecision::handleCommand(const OperatorCommand& cmd, double now, MissionOutput& out) {
  switch (cmd.type) {
    case OperatorCommandType::STATUS:
      out.log_lines.push_back(statusTable(now));
      return;
    case OperatorCommandType::ARM: {
      if (state_ != SwarmState::PREFLIGHT) {
        warn(std::string("ARM refused: swarm is in ") + toString(state_) + ", ARM needs PREFLIGHT", out);
        return;
      }
      bool ok = true;
      for (const auto& r : records_) {
        if (r.flight != FlightState::READY_DISARMED) {
          warn("ARM refused: " + names_[r.id] + " is " + toString(r.flight) + ", not READY_DISARMED", out);
          ok = false;
        }
      }
      if (ok) startArming(now, out);
      return;
    }
    case OperatorCommandType::GOTO: {   // test command: the hold point of one drone in HOVER moves (the drone flies there under all the safety limits)
      const int a = cmd.target, b = cmd.has_point ? 0 : cmd.num_drones;
      const int count = static_cast<int>(records_.size());
      if (state_ != SwarmState::HOVER || a < 0 || b < 0 || a >= count || b >= count || (!cmd.has_point && a == b)) {
        warn("GOTO refused: needs HOVER and valid drones", out);
        return;
      }
      if (records_[a].flight != FlightState::HOVER || records_[a].controller != ControllerState::ACTIVE || records_[a].fault != FaultState::NONE) {
        warn("GOTO refused: " + names_[a] + " not hovering", out);
        return;
      }
      const Vec3 asked = cmd.has_point ? cmd.point : snap_.drones[b].position;
      // the target is kept where the drone can fly and be seen: height inside the planner's z_min..z_max, then x/y pulled into the
      // clear camera view at that height. 1 Dec 2026: GOTO 10 10 2 drove drone4 into the view edge, its link and marker were lost there
      // and it came down outside the area the camera sees in flight.
      const auto& pl = params_.high_level.planner;
      Vec3 p = asked;
      p.z() = std::min(std::max(p.z(), pl.z_min), pl.z_max);
      p = pullIntoView(view_, p, params_.safety.view.field_width);
      if ((p - asked).norm() > 0.005)
        out.log_lines.push_back("[GOTO] " + names_[a] + ": target (" + fmt("%.2f", asked.x()) + ", " + fmt("%.2f", asked.y()) + ", " +
                                fmt("%.2f", asked.z()) + ") limited to (" + fmt("%.2f", p.x()) + ", " + fmt("%.2f", p.y()) + ", " +
                                fmt("%.2f", p.z()) + "): height " + fmt("%.2f", pl.z_min) + " to " + fmt("%.2f", pl.z_max) +
                                " m, x/y field_width inside the camera view");
      std::string note;
      const std::string refusal = high_.startGoto(a, p, snap_, note);   // the high level plans the move (minimum jerk)
      if (!refusal.empty()) {
        warn("GOTO refused: " + refusal, out);
        return;
      }
      out.log_lines.push_back("[GOTO] " + names_[a] + " flies to " + (cmd.has_point ? std::string("the point") : "where " + names_[b] + " is") + " (" +
                              fmt("%.2f", p.x()) + ", " + fmt("%.2f", p.y()) + ", " + fmt("%.2f", p.z()) + "): " + note);
      return;
    }
    case OperatorCommandType::TAKEOFF:
      startTakeoff(cmd, now, out);
      return;
    case OperatorCommandType::FORMATION:
      formation_command_ = cmd;
      startFormation(cmd, now, out);
      return;
    case OperatorCommandType::WAVE:
      startWaveCommand(cmd, now, out);
      return;
    case OperatorCommandType::STOP:
      stopCommand(now, out);
      return;
    case OperatorCommandType::LAND:
      landCommand(now, out);
      return;
    case OperatorCommandType::KILL:
      killCommand(cmd, now, out);
      return;
    default:
      warn(std::string(toString(cmd.type)) + " is not available in this build yet", out);
      return;
  }
}

// ------------------------------------------------------------------------------ formation states

// true while the swarm is in one of the formation states
bool MissionDecision::inFormationState() const { return isFormationState(state_); }

// keeps a command until the swarm is back in HOVER
// A queued command is not an issue of the state that is running (it is listed on the 'queued' line of the status blocks), and the
// same command typed again at once (a key pressed three times) is queued only once.
void MissionDecision::queueCommand(const OperatorCommand& cmd, MissionOutput& out) {
  if (!pending_.empty() && sameCommand(pending_.back(), cmd)) {
    out.log_lines.push_back("already queued: " + toString(cmd) + " (once is enough)");
    return;
  }
  pending_.push_back(cmd);
  out.log_lines.push_back("queued: " + toString(cmd) + " (runs once the swarm is back in HOVER)");
}

// the move group the plan cursor points at, nullptr if there is none
const MoveGroup* MissionDecision::currentGroup() const { return groupAt(cursor_.phase, cursor_.group); }

// the move group of the plan at (phase, group), nullptr if there is none
const MoveGroup* MissionDecision::groupAt(int phase, int group) const {
  if (phase < 0 || phase >= static_cast<int>(plan_.phases.size())) return nullptr;
  const auto& groups = plan_.phases[phase].groups;
  if (group < 0 || group >= static_cast<int>(groups.size())) return nullptr;
  return &groups[group];
}

// the next group of the running phase starts while the groups before it still fly, when
//   * the movers in the air plus its movers are at most W_max, nothing is frozen,
//   * every earlier mover it has a conflict with has passed the point beyond which its path is clear (release_margin) - measured, not planned,
//   * the precheck against the real positions is clear.
// Otherwise nothing happens: it then starts the usual way once the earlier groups have settled.
void MissionDecision::tryOverlap(double now, MissionOutput& out) {
  if (!params_.high_level.planner.overlap_enabled || active_.empty()) return;
  const MoveGroup* g = currentGroup();
  if (!g || g->movers.empty()) return;
  for (const ActiveMove& a : active_)
    if (a.phase != cursor_.phase) return;                                   // a phase is finished before the next one starts
  if (high_.frozenSince() >= 0.0) return;
  if (high_.activeMovers() + static_cast<int>(g->movers.size()) > params_.high_level.planner.W_max) return;
  for (const GroupRelease& r : g->releases) {
    const ActiveMove* from = nullptr;
    for (const ActiveMove& a : active_)
      if (a.group == r.group) from = &a;
    if (!from) continue;                                                    // an empty group: nothing to wait for
    if (!std::isfinite(r.arc)) return;                                      // its end is in the conflict zone: only after it has settled
    if (!from->done && high_.travelled(from->key, r.drone) < r.arc) return;
  }
  if (!separation_.precheck(*g, snap_).clear) return;
  std::string who;
  for (size_t i = 0; i < g->movers.size(); ++i) who += (i ? ", " : "") + names_[g->movers[i]];
  out.log_lines.push_back("[OVERLAP] move group " + std::to_string(cursor_.phase) + "." + std::to_string(cursor_.group) + ": " + who +
                          " starts while " + std::to_string(active_.size()) + " earlier group(s) still fly (every conflict point is passed by " +
                          fmt("%.0f", 100.0 * params_.high_level.planner.release_margin) + " cm)");
  const int key = high_.startMoveGroup(*g, snap_);
  active_.push_back({key, cursor_.phase, cursor_.group, false});
  ++cursor_.group;
  (void)now;
}

// the formation slot assigned to this drone (its own position if it has none)
Vec3 MissionDecision::slotOf(DroneId drone) const {
  for (size_t i = 0; i < participants_.size(); ++i) {
    if (participants_[i] != drone) continue;
    if (i < plan_.assignment.drone_to_slot.size()) {
      const int slot = plan_.assignment.drone_to_slot[i];
      if (slot >= 0 && slot < static_cast<int>(plan_.slots.positions.size())) return plan_.slots.positions[slot];
    }
  }
  return drone >= 0 && drone < static_cast<int>(snap_.drones.size()) ? snap_.drones[drone].position : Vec3::Zero();
}

// changes the formation stage and logs [STAGE] old -> new (why)
void MissionDecision::setStage(FormationStage stage, const char* why, double now, MissionOutput& out) {
  out.log_lines.push_back(std::string("[STAGE] ") + toString(state_) + ": " + toString(stage_) + " -> " +
                          toString(stage) + " (" + why + ")");
  stage_ = stage;
  stage_since_ = now;
}

// FORMATION command: refused unless HOVER, shape circle or line, n >= 2 and n healthy hovering drones
// picks the first n, builds the request from the yaml, goes to the formation state, and starts planning
void MissionDecision::startFormation(const OperatorCommand& cmd, double now, MissionOutput& out) {
  if (state_ != SwarmState::HOVER) {
    warn(std::string("FORMATION refused: swarm is in ") + toString(state_) + ", FORMATION needs HOVER", out);
    return;
  }
  if (cmd.shape != "circle" && cmd.shape != "line") {
    warn("FORMATION refused: unknown shape '" + cmd.shape + "' (circle | line)", out);
    return;
  }
  if (cmd.num_drones < 2) {
    warn("FORMATION refused: needs at least 2 drones (got " + std::to_string(cmd.num_drones) + ")", out);
    return;
  }
  std::vector<DroneId> healthy;   // airborne, hovering under this node's control, no fault, odom fresh
  for (const auto& r : records_) {
    const bool fresh = r.id < static_cast<int>(snap_.drones.size()) && snap_.drones[r.id].odom_fresh;
    if (r.flight == FlightState::HOVER && r.controller == ControllerState::ACTIVE && r.fault == FaultState::NONE && fresh)
      healthy.push_back(r.id);
  }
  if (cmd.num_drones > static_cast<int>(healthy.size())) {
    warn("FORMATION refused: " + std::to_string(cmd.num_drones) + " asked, only " +
             std::to_string(healthy.size()) + " hovering",
         out);
    return;
  }
  const auto& f = params_.high_level.formation;
  // FORMATION <n> circle <radius>: the ring of that radius = neighbour spacing 2 r sin(pi / n) (the planner keeps working with
  // the spacing); refused when neighbours would be closer than the planner allows or a slot leaves the arena
  double spacing = f.spacing;
  if (cmd.shape == "circle" && cmd.radius > 0.0) {
    const auto& pl = params_.high_level.planner;
    spacing = 2.0 * cmd.radius * std::sin(M_PI / cmd.num_drones);
    const double need = pl.drone_diameter + pl.min_gap + pl.ds;
    if (spacing < need) {
      warn("FORMATION refused: radius " + fmt("%.2f", cmd.radius) + " m too small for " + std::to_string(cmd.num_drones) + " drones, needs >= " +
               fmt("%.2f", need / (2.0 * std::sin(M_PI / cmd.num_drones))) + " m",
           out);
      return;
    }
    const ArenaBounds& a = params_.swarm.arena;
    if (f.centre.x() - cmd.radius < a.min.x() || f.centre.x() + cmd.radius > a.max.x() || f.centre.y() - cmd.radius < a.min.y() ||
        f.centre.y() + cmd.radius > a.max.y()) {
      warn("FORMATION refused: ring of " + fmt("%.2f", cmd.radius) + " m around (" + fmt("%.2f", f.centre.x()) + ", " +
               fmt("%.2f", f.centre.y()) + ") leaves the arena",
           out);
      return;
    }
    out.log_lines.push_back("[FORMATION] circle of radius " + fmt("%.3f", cmd.radius) + " m (neighbour spacing " + fmt("%.3f", spacing) +
                            " m instead of formation.spacing " + fmt("%.3f", f.spacing) + " m)");
  }
  // FORMATION <n> line [gap] [angle]: neighbours <gap> m apart (centre to centre) instead of formation.spacing, the line pointing
  // <angle> deg from +x (counter-clockwise) instead of line_axis + formation.theta; refused when closer than the planner allows or an
  // end of the line leaves the arena
  double theta = f.theta;
  const bool has_angle = cmd.shape == "line" && !std::isnan(cmd.angle_deg);
  const double base = f.line_axis == "x_axis" ? 0.0 : M_PI / 2.0;   // the planner lays the line along line_axis, then turns it by theta
  if (has_angle) theta = cmd.angle_deg * M_PI / 180.0 - base;
  if (cmd.shape == "line" && (cmd.radius > 0.0 || has_angle)) {
    const auto& pl = params_.high_level.planner;
    if (cmd.radius > 0.0) spacing = cmd.radius;
    const double need = pl.drone_diameter + pl.min_gap + pl.ds;
    if (spacing < need) {
      warn("FORMATION refused: line gap " + fmt("%.2f", spacing) + " m too small, needs >= " + fmt("%.2f", need) + " m (centre to centre)", out);
      return;
    }
    const double half = 0.5 * (cmd.num_drones - 1) * spacing;
    const double dx = half * std::cos(base + theta), dy = half * std::sin(base + theta);
    const ArenaBounds& a = params_.swarm.arena;
    for (double s : {-1.0, 1.0}) {
      const double x = f.centre.x() + s * dx, y = f.centre.y() + s * dy;
      if (x < a.min.x() || x > a.max.x() || y < a.min.y() || y > a.max.y()) {
        warn("FORMATION refused: line of " + std::to_string(cmd.num_drones) + " drones " + fmt("%.2f", spacing) + " m apart (" +
                 fmt("%.2f", 2.0 * half) + " m long) around (" + fmt("%.2f", f.centre.x()) + ", " + fmt("%.2f", f.centre.y()) +
                 ") at " + fmt("%.0f", (base + theta) * 180.0 / M_PI) + " deg leaves the arena",
             out);
        return;
      }
    }
    out.log_lines.push_back("[FORMATION] line with gap " + fmt("%.3f", spacing) + " m (formation.spacing " + fmt("%.3f", f.spacing) +
                            " m), " + fmt("%.2f", 2.0 * half) + " m long, at " + fmt("%.1f", (base + theta) * 180.0 / M_PI) +
                            " deg from +x" + (has_angle ? "" : " (line_axis + formation.theta)"));
  }
  participants_.assign(healthy.begin(), healthy.begin() + cmd.num_drones);

  request_ = FormationRequest();
  request_.shape = cmd.shape;
  request_.num_drones = cmd.num_drones;
  request_.participants = participants_;
  request_.centre = f.centre;
  request_.theta = theta;
  request_.spacing = spacing;
  request_.line_axis = f.line_axis;
  if (!formationSlotsInView(cmd, out)) return;
  markParkSpotsInView(out);

  const bool circle = cmd.shape == "circle";
  const FlightState flight = circle ? FlightState::FORMATION_MAKING_CIRCLE : FlightState::FORMATION_MAKING_LINEAR;
  changeState(circle ? SwarmState::FORMATION_MAKING_CIRCLE : SwarmState::FORMATION_MAKING_LINEAR, "FORMATION command", now, out);
  for (DroneId id : participants_) changeFlight(records_[id], flight, "FORMATION command", now, out);

  plan_ = FormationPlan();
  cursor_ = PlanCursor();
  active_.clear();
  precheck_blocked_since_ = -1.0;
  freeze_reported_ = false;
  checker_.reset();
  stage_ = FormationStage::PLANNING;
  stage_since_ = now;
  if (startSpread(now, out)) return;   // SPREAD first: planning follows once the starts are clear
  if (spread_refused_) return;         // the formation was refused (no way to separate the starts)
  out.log_lines.push_back(std::string("[STAGE] ") + toString(state_) + ": PLANNING (" + std::to_string(cmd.num_drones) +
                          " drones, shape " + cmd.shape + ")");
  high_.requestPlan(request_, snap_);
}

// Parking spots (planner.park_spots, level 3 of the planner) that lie outside the clear camera view at the parking height are
// switched off for this request: the view's force field holds a drone off such a spot and its move group never settles
// (2 Dec 2026: L3 parked drone1 at y = 1.0 m, the view ended at y = 0.7 m, SETTLE waited for ever).
void MissionDecision::markParkSpotsInView(MissionOutput& out) {
  const PlannerParams& pl = params_.high_level.planner;
  request_.park_spot_usable.assign(pl.park_spots.size() / 2, 1);
  if (!view_.valid()) return;
  const double park_z = request_.centre.z() + pl.park_layer_dz;
  std::string dropped;
  for (size_t k = 0; k + 1 < pl.park_spots.size(); k += 2) {
    const Vec3 spot(pl.park_spots[k], pl.park_spots[k + 1], park_z);
    if (clearOfViewEdge(view_, spot, params_.safety.view.field_width)) continue;
    request_.park_spot_usable[k / 2] = 0;
    dropped += (dropped.empty() ? "" : ", ") + std::string("(") + fmt("%.2f", spot.x()) + ", " + fmt("%.2f", spot.y()) + ")";
  }
  if (!dropped.empty())
    out.log_lines.push_back("[FORMATION] parking spots outside the clear camera view at z = " + fmt("%.2f", park_z) +
                            " m, not used: " + dropped);
}

// The slots of request_ must lie field_width inside the camera's usable view at the formation height: closer, the force field holds the
// drone off its slot, SETTLE never passes and the formation never ends (1 Dec 2026: the y-axis line put a slot at y +0.75 with the view
// edge at 0.83 and the hard wall at 0.73). Refused before anything flies, with the line angles / circle radii that would fit.
bool MissionDecision::formationSlotsInView(const OperatorCommand& cmd, MissionOutput& out) {
  if (!view_.valid()) return true;   // no camera pose (mocap, or the view check switched off): nothing to check
  const double inside = params_.safety.view.field_width;
  const FormationSlots slots = makeShape(request_.shape, request_);
  const std::vector<int> bad = slotsNearViewEdge(view_, slots.positions, inside);
  if (bad.empty()) return true;
  std::string list;
  for (int i : bad) {
    const Vec3& s = slots.positions[i];
    list += "\n      slot " + std::to_string(i) + " at (" + fmt("%.2f", s.x()) + ", " + fmt("%.2f", s.y()) + ", " + fmt("%.2f", s.z()) +
            "): " + fmt("%.0f", 100.0 * view_.depth(s)) + " cm inside the view edge";
  }
  // what would fit: other line angles (same gap), or smaller circle radii
  std::string hint;
  const auto& pl = params_.high_level.planner;
  if (cmd.shape == "line") {
    std::string angles;
    for (int a = 0; a < 180; a += 15) {
      FormationRequest q = request_;
      q.line_axis = "x_axis";
      q.theta = a * M_PI / 180.0;
      if (slotsNearViewEdge(view_, makeShape("line", q).positions, inside).empty()) angles += (angles.empty() ? "" : ", ") + std::to_string(a);
    }
    hint = angles.empty() ? "no line angle fits with this gap: try a smaller gap (>= " +
                                fmt("%.2f", pl.drone_diameter + pl.min_gap + pl.ds) + " m) or fewer drones"
                          : "fits at " + angles + " deg from +x, e.g. FORMATION " + std::to_string(cmd.num_drones) + " line " +
                                fmt("%.2f", request_.spacing) + " " + angles.substr(0, angles.find(','));
  } else if (cmd.shape == "circle") {
    const double s = std::sin(M_PI / cmd.num_drones);
    const double r_min = (pl.drone_diameter + pl.min_gap + pl.ds) / (2.0 * s);
    double r_fit = -1.0;
    for (double r = request_.spacing / (2.0 * s) - 0.05; r >= r_min - 1e-9; r -= 0.05) {
      FormationRequest q = request_;
      q.spacing = 2.0 * r * s;
      if (slotsNearViewEdge(view_, makeShape("circle", q).positions, inside).empty()) { r_fit = r; break; }
    }
    hint = r_fit > 0.0 ? "a smaller ring fits, e.g. FORMATION " + std::to_string(cmd.num_drones) + " circle " + fmt("%.2f", r_fit)
                       : "no ring of this many drones fits around the formation centre";
  }
  warn("FORMATION refused: " + std::to_string(bad.size()) + " slot(s) closer than field_width " + fmt("%.2f", inside) +
           " m to the camera view edge (the force field would hold the drone off its slot, it never settles); " + hint + list,
       out);
  return false;
}

// the current positions of the participants (same order as participants_)
std::vector<Vec3> MissionDecision::participantPositions() const {
  std::vector<Vec3> p;
  for (DroneId id : participants_)
    p.push_back(id >= 0 && id < static_cast<int>(snap_.drones.size()) ? snap_.drones[id].position : Vec3::Zero());
  return p;
}

// SPREAD: the planner refuses two starts closer than d_safe + ds. Before planning, such drones are pushed apart
// (computeStartSpread: horizontal first, a vertical step as the fallback), their hold points move there, and
// PLANNING starts once the starts stay clear for spread_settle_time. Returns true if the SPREAD stage was entered.
bool MissionDecision::startSpread(double now, MissionOutput& out) {
  spread_refused_ = false;
  spread_targets_.clear();
  spread_clear_since_ = -1.0;
  const PlannerParams& pl = params_.high_level.planner;
  if (!pl.spread_enabled) return false;
  const std::vector<Vec3> starts = participantPositions();
  const SpreadResult sr = computeStartSpread(starts, pl, params_.swarm.arena, &view_, params_.safety.view.field_width);
  if (!sr.needed) return false;
  const std::string pair = names_[participants_[sr.closest_a]] + " - " + names_[participants_[sr.closest_b]];
  if (!sr.ok) {
    const std::string why = "cannot separate " + names_[participants_[sr.fail_a]] + " and " + names_[participants_[sr.fail_b]] +
                            ": " + sr.reason;
    warn("FORMATION refused before planning: " + why, out);
    spread_refused_ = true;
    endFormation("start spread impossible", now, out);
    return false;
  }
  spread_targets_ = sr.targets;
  std::string moves;
  for (size_t i = 0; i < participants_.size(); ++i) {
    if (!sr.moved[i]) continue;
    high_.setHold(participants_[i], sr.targets[i]);
    const Vec3 d = sr.targets[i] - starts[i];
    moves += "\n      " + names_[participants_[i]] + ": (" + fmt("%.2f", starts[i].x()) + ", " + fmt("%.2f", starts[i].y()) + ", " +
             fmt("%.2f", starts[i].z()) + ") -> (" + fmt("%.2f", sr.targets[i].x()) + ", " + fmt("%.2f", sr.targets[i].y()) + ", " +
             fmt("%.2f", sr.targets[i].z()) + "), " + fmt("%.3f", d.norm()) + " m";
  }
  out.log_lines.push_back("[SPREAD] starts too close for the planner (closest " + pair + ", margin " + fmt("%.3f", sr.closest_margin) +
                          " m < ds " + fmt("%.3f", pl.ds) + " m): " + sr.reason + moves);
  out.log_lines.push_back(std::string("[STAGE] ") + toString(state_) + ": SPREAD (" + std::to_string(participants_.size()) +
                          " drones, shape " + request_.shape + ")");
  stage_ = FormationStage::SPREAD;
  stage_since_ = now;
  return true;
}

// PLANNING from the current positions
void MissionDecision::startPlanning(const char* why, double now, MissionOutput& out) {
  high_.requestPlan(request_, snap_);
  setStage(FormationStage::PLANNING, why, now, out);
}

// moves the cursor to the next move group that has movers and goes to PRECHECK; false if there is none left
bool MissionDecision::enterNextGroup(double now, MissionOutput& out) {
  while (cursor_.phase < static_cast<int>(plan_.phases.size())) {
    const auto& groups = plan_.phases[cursor_.phase].groups;
    while (cursor_.group < static_cast<int>(groups.size())) {
      const MoveGroup& g = groups[cursor_.group];
      if (!g.movers.empty()) {
        std::string who;
        for (size_t i = 0; i < g.movers.size(); ++i) who += (i ? ", " : "") + names_[g.movers[i]];
        out.log_lines.push_back("move group " + std::to_string(cursor_.phase) + "." + std::to_string(cursor_.group) +
                                ": " + who);
        precheck_blocked_since_ = -1.0;
        setStage(FormationStage::PRECHECK, "next move group", now, out);
        return true;
      }
      ++cursor_.group;
    }
    ++cursor_.phase;
    cursor_.group = 0;
  }
  return false;
}

// every airborne drone whose controller is active holds where it is now (also ends GOTO moves)
void MissionDecision::holdAirborneHere() {
  for (DroneRecord& r : records_)
    if (isAirborne(r.flight) && r.controller == ControllerState::ACTIVE && r.fault == FaultState::NONE &&
        r.id < static_cast<int>(snap_.drones.size()))
      high_.setHold(r.id, snap_.drones[r.id].position);
}

// plans again from the current positions; after max_replans the formation is abandoned
void MissionDecision::replan(const std::string& why, double now, MissionOutput& out) {
  ++cursor_.replans;
  if (cursor_.replans > params_.mission.max_replans) {
    warn("replans exceeded (" + std::to_string(params_.mission.max_replans) + "): " + why, out);
    clearExistingFormation("formation aborted (max_replans)", out);
    endFormation("max_replans exceeded", now, out);
    if (params_.safety.close_abort_enabled) scheduleCloseRestart(formation_command_, false, now, out);
    return;
  }
  warn("replan " + std::to_string(cursor_.replans) + "/" + std::to_string(params_.mission.max_replans) + ": " + why, out);
  cursor_.phase = 0;
  cursor_.group = 0;
  active_.clear();
  high_.requestPlan(request_, snap_);   // from the current positions
  setStage(FormationStage::PLANNING, "replan", now, out);
}

// the formation state is over: stops any move, participants go back to HOVER and so does the swarm
void MissionDecision::endFormation(const char* caller, double now, MissionOutput& out) {
  if (high_.moveGroupActive()) high_.stopMoveGroup();
  active_.clear();
  const FlightState mine = state_ == SwarmState::FORMATION_MAKING_CIRCLE ? FlightState::FORMATION_MAKING_CIRCLE
                                                                         : FlightState::FORMATION_MAKING_LINEAR;
  for (DroneId id : participants_)
    if (records_[id].flight == mine) changeFlight(records_[id], FlightState::HOVER, caller, now, out);
  participants_.clear();
  changeState(SwarmState::HOVER, caller, now, out);
}

// STOP command: cancels or ramps down a wave, or stops the move group of a formation (drones hold where they are)
void MissionDecision::stopCommand(double now, MissionOutput& out) {
  if (inWaveState()) {
    if (wave_stage_ == WaveStage::CHECK) {   // the wave has not started yet
      operatorStop("STOP typed by the operator during the wave check: wave cancelled before it started", out);
      endWave("STOP command", now, out);
    } else if (wave_stage_ == WaveStage::RUNNING && !wave_stop_requested_) {
      wave_stop_requested_ = true;
      high_.stopWave(now);   // the wave stops the way it should; the normal DONE path follows
      operatorStop("STOP typed by the operator: the wave is stopping (the amplitude ramps down; a circular wave also finishes its lap smoothly)", out);
    } else {
      out.log_lines.push_back("STOP: the wave is already stopping");
    }
    return;
  }
  if (!inFormationState()) {
    out.log_lines.push_back(std::string("STOP: nothing is running (swarm is in ") + toString(state_) + ")");
    return;
  }
  high_.stopMoveGroup();   // movers hold where they are
  operatorStop(std::string("STOP typed by the operator during ") + toString(state_) + " (stage " + toString(stage_) +
               "): drones hold where they are", out);
  clearExistingFormation("formation stopped by the operator", out);
  endFormation("STOP command", now, out);
}

// every tick of a formation state: runs the current stage PLANNING -> PRECHECK -> FLY_MOVE_GROUP -> SETTLE (per group) -> HOLD
void MissionDecision::updateFormation(double now, MissionOutput& out) {
  const MissionParams& m = params_.mission;
  switch (stage_) {
    // SPREAD: the pushed drones fly to their targets; PLANNING once every start pair has stayed clear for spread_settle_time
    // (judged on the measured positions, half of spread_slack kept for the hover wobble), or after spread_timeout anyway
    case FormationStage::SPREAD: {
      const PlannerParams& pl = params_.high_level.planner;
      const bool clear = startsClear(participantPositions(), pl, 0.5 * pl.spread_slack);
      if (!clear) spread_clear_since_ = -1.0;
      else if (spread_clear_since_ < 0.0) spread_clear_since_ = now;
      if (clear && now - spread_clear_since_ >= pl.spread_settle_time) {
        startPlanning("starts clear", now, out);
      } else if (now - stage_since_ >= pl.spread_timeout) {
        warn("[SPREAD] starts not clear after " + fmt("%.1f", pl.spread_timeout) + " s, planning anyway", out);
        startPlanning("spread timeout", now, out);
      }
      break;
    }
    // PLANNING: waits for the background plan, refuses on level 4, otherwise prints it and enters the first group
    case FormationStage::PLANNING: {
      if (!high_.planReady()) break;
      plan_ = high_.takePlan();
      if (!plan_.ok || plan_.level == PlanLevel::L4_REFUSED) {
        warn("plan refused: " + (plan_.reason.empty() ? std::string("no reason given") : plan_.reason), out);
        const bool after_freeze = cursor_.replans > 0;   // a replan: the move was frozen (drones too close, off path, lagging)
        endFormation("plan refused", now, out);
        if (after_freeze && params_.safety.close_abort_enabled) {
          out.log_lines.push_back("[SAFETY] close_abort: the replan after a frozen move was refused: the formation waits for a stable swarm");
          scheduleCloseRestart(formation_command_, false, now, out);
        }
        break;
      }
      std::string groups, assign;
      int n_groups = 0;
      for (const auto& ph : plan_.phases) n_groups += static_cast<int>(ph.groups.size());
      for (size_t i = 0; i < participants_.size() && i < plan_.assignment.drone_to_slot.size(); ++i)
        assign += (i ? ", " : "") + names_[participants_[i]] + "->slot" + std::to_string(plan_.assignment.drone_to_slot[i]);
      out.log_lines.push_back(std::string("plan: level ") + toString(plan_.level) + ", " +
                              std::to_string(plan_.phases.size()) + " phase(s), " + std::to_string(n_groups) +
                              " move group(s), assignment cost " + fmt("%.3f", plan_.assignment.total_cost) +
                              " m^2 (rank " + std::to_string(plan_.assignment.rank) + "), min clearance " +
                              fmt("%.2f", plan_.min_clearance) + " m, planning " + fmt("%.0f", plan_.planning_time * 1000.0) +
                              " ms\n      assignment: " + assign);
      cursor_.phase = 0;
      cursor_.group = 0;
      if (!enterNextGroup(now, out)) {
        for (DroneId id : participants_) high_.setHold(id, slotOf(id));
        checker_.reset();
        setStage(FormationStage::HOLD, "no drone has to move", now, out);
      }
      break;
    }
    // PRECHECK: path of every mover must be clear of the drones that stay; if blocked for precheck_retry s -> replan
    case FormationStage::PRECHECK: {
      const MoveGroup* g = currentGroup();
      if (!g) {
        replan("no move group to check", now, out);
        break;
      }
      const PrecheckResult pr = separation_.precheck(*g, snap_);
      if (pr.clear) {
        clearExistingFormation("a new formation is moving the drones", out);
        const int key = high_.startMoveGroup(*g, snap_);
        active_.push_back({key, cursor_.phase, cursor_.group, false});
        ++cursor_.group;
        freeze_reported_ = false;
        setStage(FormationStage::FLY_MOVE_GROUP, "precheck clear", now, out);
        break;
      }
      if (precheck_blocked_since_ < 0.0) {
        precheck_blocked_since_ = now;
        std::string who;
        for (size_t i = 0; i < pr.blocking.size(); ++i)
          who += (i ? ", " : "") + names_[pr.blocking[i].first] + " blocked by " + names_[pr.blocking[i].second];
        warn("precheck blocked (" + who + "), margin " + fmt("%.2f", pr.min_margin) + " m, retry in " +
                 fmt("%.1f", m.precheck_retry) + " s",
             out);
      } else if (now - precheck_blocked_since_ >= m.precheck_retry) {
        replan("precheck still blocked after " + fmt("%.1f", m.precheck_retry) + " s", now, out);
      }
      break;
    }
    // FLY_MOVE_GROUP: waits while frozen (replan after t_freeze_max); when the move is finished, the movers hold the end of their path
    case FormationStage::FLY_MOVE_GROUP: {
      if (high_.frozenSince() >= 0.0) {
        if (!freeze_reported_) {
          freeze_reported_ = true;
          const FreezeDecision f = high_.lastFreeze();
          warn("[SAFETY] move frozen: " + describeFreeze(f, params_.safety, names_) +
                   " (replan after " + fmt("%.1f", params_.safety.t_freeze_max) + " s)",
               out);
        }
        if (now - high_.frozenSince() > params_.safety.t_freeze_max) {
          out.log_lines.push_back("WARN [SAFETY] freeze too long: move dropped");
          high_.stopMoveGroup();
          replan("frozen longer than t_freeze_max (" + fmt("%.1f", params_.safety.t_freeze_max) + " s)", now, out);
        }
        break;
      }
      if (freeze_reported_) out.log_lines.push_back("[SAFETY] freeze released: the cause cleared, the move group continues");
      freeze_reported_ = false;
      bool flying = false;
      for (ActiveMove& a : active_) {
        if (a.done) continue;
        if (!high_.moveGroupFinished(a.key)) {
          flying = true;
          continue;
        }
        const MoveGroup* g = groupAt(a.phase, a.group);
        if (g)   // each mover holds the END of its path (a parking move ends at the park layer, not at the slot)
          for (size_t i = 0; i < g->movers.size() && i < g->paths.size(); ++i)
            if (!g->paths[i].empty()) high_.setHold(g->movers[i], g->paths[i].back());
        high_.finishMoveGroup(a.key);
        a.done = true;
      }
      if (flying) {
        tryOverlap(now, out);
      } else {
        checker_.reset();
        setStage(FormationStage::SETTLE, "move group finished", now, out);
      }
      break;
    }
    // SETTLE: every mover within settle_tol of its target for hover_hold_time, then the next group, or HOLD when all are done
    case FormationStage::SETTLE: {
      std::vector<DroneId> who;
      std::vector<Vec3> targets;   // the end of each mover's path, of every group that has flown since the last settle
      for (const ActiveMove& a : active_) {
        const MoveGroup* g = groupAt(a.phase, a.group);
        if (!g) continue;
        for (size_t i = 0; i < g->movers.size(); ++i) {
          who.push_back(g->movers[i]);
          targets.push_back(i < g->paths.size() && !g->paths[i].empty() ? g->paths[i].back() : slotOf(g->movers[i]));
        }
      }
      // settled on the MEAN error over hover_hold_time (FormationChecker::checkWindow), not on every sample
      const FormationCheck fc = checker_.checkWindow(who, targets, snap_, now, m.hover_hold_time);
      if (fc.settled) {
        active_.clear();   // the cursor already points at the next group (it moved on when a group started)
        if (!enterNextGroup(now, out)) {
          for (DroneId id : participants_) high_.setHold(id, slotOf(id));
          checker_.reset();
          setStage(FormationStage::HOLD, "all move groups done", now, out);
        }
      } else if (now - stage_since_ > m.settle_timeout) {
        // never hang: a drone that cannot reach its target (held off by the camera view's force field, a stuck motor, a bad
        // reference) ends the formation with an issue, every participant holds where it is (inside the clear view) and the swarm
        // returns to HOVER, where the operator can try again
        std::string off;
        for (size_t i = 0; i < who.size(); ++i) {
          const double e = (targets[i] - snap_.drones[who[i]].position).norm();
          if (e > m.settle_tol) off += (off.empty() ? "" : ", ") + names_[who[i]] + " " + fmt("%.2f", e) + " m";
        }
        // a drone that was parked (level 3 of the planner, park_layer_dz below the formation) holds in that layer, not at the formation height
        std::string parked;
        for (DroneId id : participants_)
          if (snap_.drones[id].position.z() < request_.centre.z() + 0.5 * params_.high_level.planner.park_layer_dz)
            parked += (parked.empty() ? "" : ", ") + names_[id];
        warn("[SETTLE] not settled after " + fmt("%.1f", m.settle_timeout) + " s (worst mean error " + fmt("%.2f", fc.worst_mean) +
                 " m); off target: " + (off.empty() ? std::string("none above settle_tol (the peak limit blocked)") : off) +
                 "; the formation ends, the drones hold where they are" +
                 (parked.empty() ? std::string() : "; " + parked + " stays in the parking layer (send GOTO or a new FORMATION to bring it back)"),
             out);
        high_.stopMoveGroup();
        for (DroneId id : participants_) {
          Vec3 hold = snap_.drones[id].position;
          if (view_.valid()) hold = pullIntoView(view_, hold, params_.safety.view.field_width);
          high_.setHold(id, hold);
        }
        clearExistingFormation("SETTLE timed out", out);
        endFormation("SETTLE timeout", now, out);
      }
      break;
    }
    // HOLD: every drone on its slot for command_hold s, then the formation is remembered and the state ends
    case FormationStage::HOLD: {
      std::vector<Vec3> targets;
      for (DroneId id : participants_) targets.push_back(slotOf(id));
      const FormationCheck fc = checker_.checkWindow(participants_, targets, snap_, now, m.command_hold);
      if (fc.settled) {
        setExistingFormation(request_.shape, participants_);   // before endFormation clears participants_
        out.log_lines.push_back("[FORMATION] existing formation: " + request_.shape + " with " +
                                std::to_string(participants_.size()) + " drones (WAVE follows it)");
        endFormation("formation complete", now, out);
      }
      break;
    }
  }
}

// ------------------------------------------------------------------------------ existing formation

// remembers which formation exists (shape and drones), WAVE follows it
void MissionDecision::setExistingFormation(const std::string& shape, const std::vector<DroneId>& drones) {
  existing_shape_ = shape;
  existing_drones_ = drones;
}

// forgets the existing formation and logs why
void MissionDecision::clearExistingFormation(const std::string& why, MissionOutput& out) {
  if (existing_shape_.empty()) return;
  out.log_lines.push_back("[FORMATION] existing formation (" + existing_shape_ + ", " +
                          std::to_string(existing_drones_.size()) + " drones) cleared: " + why);
  existing_shape_.clear();
  existing_drones_.clear();
}

// forgets the existing formation if one of its drones is no longer hovering, controlled and healthy
void MissionDecision::validateExistingFormation(MissionOutput& out) {
  if (existing_shape_.empty()) return;
  for (DroneId id : existing_drones_) {
    if (id < 0 || id >= static_cast<int>(records_.size())) continue;
    const DroneRecord& r = records_[id];
    const bool in_formation_flow = r.flight == FlightState::HOVER || r.flight == FlightState::WAVE ||
                                   r.flight == FlightState::FORMATION_MAKING_CIRCLE ||
                                   r.flight == FlightState::FORMATION_MAKING_LINEAR;
    if (!in_formation_flow || r.controller != ControllerState::ACTIVE || r.fault != FaultState::NONE) {
      clearExistingFormation(names_[id] + " is no longer a hovering, controlled, healthy drone", out);
      return;
    }
  }
}

// ------------------------------------------------------------------------------ wave state

// changes the wave stage and logs [STAGE]
void MissionDecision::setWaveStage(WaveStage stage, const char* why, double now, MissionOutput& out) {
  out.log_lines.push_back(std::string("[STAGE] WAVE: ") + toString(wave_stage_) + " -> " + toString(stage) + " (" + why + ")");
  wave_stage_ = stage;
  stage_since_ = now;
}

// WAVE command: refused unless HOVER and a formation exists with every drone hovering
// the wave type follows the formation (circle -> circular, line -> linear), goes to WAVE, stage CHECK
void MissionDecision::startWaveCommand(const OperatorCommand& cmd, double now, MissionOutput& out) {
  if (state_ != SwarmState::HOVER) {
    warn(std::string("WAVE refused: swarm is ") + toString(state_) + ", needs HOVER", out);
    return;
  }
  const bool want_linear = cmd.shape == "linear";   // WAVE linear: the formation wave, but only on a line
  if (!cmd.shape.empty() && !want_linear) {
    startSoloWaveCommand(cmd, now, out);
    return;
  }
  validateExistingFormation(out);
  if (existing_shape_.empty()) {   // no state change: the wave only runs on a formation that was made
    const std::string why = "WAVE refused: no formation (FORMATION <n> circle|line first)";
    out.log_lines.push_back("ERROR " + why);
    report_.add(why);
    return;
  }
  if (want_linear && existing_shape_ != "line") {
    warn("WAVE linear refused: the formation is a " + existing_shape_ + " (FORMATION <n> line first)", out);
    return;
  }
  for (DroneId id : existing_drones_) {   // every drone of the formation must be hovering with fresh odometry
    const bool fresh = id < static_cast<int>(snap_.drones.size()) && snap_.drones[id].odom_fresh;
    if (records_[id].flight != FlightState::HOVER || !fresh) {
      warn("WAVE refused: " + names_[id] + " not hovering / no odometry", out);
      return;
    }
  }
  if (cmd.spin && (existing_shape_ != "circle" || params_.wave.circle_mode != CircleMode::CONTINUOUS)) {
    warn(existing_shape_ != "circle" ? "WAVE spin refused: the formation is a " + existing_shape_ + " (FORMATION <n> circle first)"
                                     : std::string("WAVE spin refused: needs wave.circle_mode continuous"), out);
    return;
  }
  wave_kind_ = existing_shape_ == "circle" ? WaveKind::CIRCULAR : WaveKind::LINEAR;
  OperatorCommand wave_cmd = cmd;   // a circle wave without k / v takes the yaml defaults (wave.ring_default_k / ring_default_speed)
  if (wave_kind_ == WaveKind::CIRCULAR && params_.wave.circle_mode == CircleMode::CONTINUOUS && !cmd.spin) {
    if (!cmd.k_given) wave_cmd.z_k = params_.wave.ring_default_k;
    if (!cmd.speed_given) wave_cmd.speed = params_.wave.ring_default_speed;
  }
  if (cmd.spin) {   // WAVE spin without v / laps: wave.spin_default_speed / spin_default_laps
    if (!cmd.speed_given) wave_cmd.speed = params_.wave.spin_default_speed;
    if (cmd.spin_laps == 0) wave_cmd.spin_laps = params_.wave.spin_default_laps;
  }
  // WAVE k v: the linear wave (phase step, period) and the continuous circular wave (omega_z, ring speed); not rotate_once
  if ((cmd.z_k != 1.0 || cmd.speed != 1.0) && wave_kind_ == WaveKind::CIRCULAR && params_.wave.circle_mode != CircleMode::CONTINUOUS) {
    const std::string why = std::string("WAVE refused: k and v (WAVE ") + fmt("%.3g", cmd.z_k) + " " + fmt("%.3g", cmd.speed) +
                            ") set the shape and speed of the linear wave and of the circular wave with circle_mode continuous, "
                            "this is the rotate_once circular wave (send WAVE alone)";
    out.log_lines.push_back("ERROR " + why);
    report_.add(why);
    return;
  }
  participants_ = existing_drones_;
  wave_command_ = wave_cmd;
  wave_command_.shape.clear();   // a formation wave: the solo waves are told apart by a shape
  enterWave(now, out);
  out.log_lines.push_back(std::string("[STAGE] WAVE: CHECK (") + std::to_string(participants_.size()) + " drones, " +
                          toString(wave_kind_) + " wave on the existing " + existing_shape_ + " formation)");
}

// WAVE bob / WAVE circle: refused unless exactly one drone is in the air and it hovers, controlled and healthy
void MissionDecision::startSoloWaveCommand(const OperatorCommand& cmd, double now, MissionOutput& out) {
  std::vector<DroneId> up;
  for (const auto& r : records_)
    if (isAirborne(r.flight)) up.push_back(r.id);
  if (up.size() != 1) {
    warn("WAVE " + cmd.shape + " refused: one drone alone only, " + std::to_string(up.size()) + " in the air", out);
    return;
  }
  const DroneRecord& r = records_[up[0]];
  const bool fresh = up[0] < static_cast<int>(snap_.drones.size()) && snap_.drones[up[0]].odom_fresh;
  if (r.flight != FlightState::HOVER || r.controller != ControllerState::ACTIVE || r.fault != FaultState::NONE || !fresh) {
    warn("WAVE " + cmd.shape + " refused: " + names_[up[0]] + " not hovering / no odometry", out);
    return;
  }
  wave_kind_ = cmd.shape == "circle" ? WaveKind::CIRCULAR : WaveKind::LINEAR;
  participants_ = up;
  wave_command_ = cmd;
  enterWave(now, out);
  out.log_lines.push_back("[STAGE] WAVE: CHECK (" + names_[up[0]] + " alone, " + cmd.shape + ")");
}

// swarm and participants go to WAVE, stage CHECK
void MissionDecision::enterWave(double now, MissionOutput& out) {
  changeState(SwarmState::WAVE, "WAVE command", now, out);
  for (DroneId id : participants_) changeFlight(records_[id], FlightState::WAVE, "WAVE command", now, out);
  wave_stage_ = WaveStage::CHECK;
  wave_stop_requested_ = false;
  stage_since_ = now;
}

// the wave state is over: drones hold their start points, go back to HOVER, and so does the swarm
void MissionDecision::endWave(const char* caller, double now, MissionOutput& out) {
  if (high_.waveActive()) high_.finishWave();   // holds at the start points
  for (DroneId id : participants_)
    if (records_[id].flight == FlightState::WAVE) changeFlight(records_[id], FlightState::HOVER, caller, now, out);
  participants_.clear();
  wave_stop_requested_ = false;
  changeState(SwarmState::HOVER, caller, now, out);
}

// every tick of WAVE: runs the current stage CHECK -> RUNNING -> HOLD
void MissionDecision::updateWave(double now, MissionOutput& out) {
  const WaveParams& w = params_.wave;
  if (participants_.empty()) {   // every drone of the wave faulted or was killed
    endWave("no drone left in the wave", now, out);
    return;
  }
  switch (wave_stage_) {
    // CHECK: drones must be on the line or circle and the wave must not be faster than max_speed, otherwise the wave is refused
    case WaveStage::CHECK: {
      if (!wave_command_.shape.empty()) {   // one drone alone: values not typed come from wave_parameters.yaml
        const bool circle = wave_command_.shape == "circle";
        const std::vector<double>& v = wave_command_.values;
        const double size = v.size() > 0 ? v[0] : circle ? w.solo_radius : w.amplitude;
        const double time = v.size() > 1 ? v[1] : circle ? w.solo_lap_time : w.period;
        const int count = v.size() > 2 ? static_cast<int>(v[2]) : circle ? w.solo_laps : w.cycles;
        std::string note;
        const std::string refusal = high_.startSoloWave(wave_command_.shape, participants_[0], size, time, count, snap_, now, note);
        if (!refusal.empty()) {
          const std::string why = "WAVE " + wave_command_.shape + " refused: " + refusal;
          out.log_lines.push_back("ERROR " + why);
          report_.add(why);
          endWave("wave refused", now, out);
          break;
        }
        out.log_lines.push_back("[WAVE] " + names_[participants_[0]] + " alone, " + note);
        setWaveStage(WaveStage::RUNNING, "check passed, wave started", now, out);
        break;
      }
      // WAVE k v: shape omega_z = k (N/2) omega, ring speed v x the fastest the drones follow (not given: wave.ring_default_k / _speed)
      if (wave_command_.spin) high_.setSpinWave(wave_command_.speed, wave_command_.spin_laps);
      else high_.setRingWave(wave_command_.z_k, wave_command_.speed, static_cast<int>(participants_.size()));
      // line: phase step k x, period / v; anything else flies the yaml line values (rotate_once uses them too)
      if (wave_kind_ == WaveKind::LINEAR) high_.setLineWave(wave_command_.z_k, wave_command_.speed, static_cast<int>(participants_.size()));
      else high_.setLineWave(1.0, 1.0, static_cast<int>(participants_.size()));
      const std::string bad = high_.checkWave(wave_kind_, participants_, snap_);
      if (!bad.empty()) {
        const std::string prefix = "not in the expected formation";
        const std::string why = bad.compare(0, prefix.size(), prefix) == 0 ? "WAVE refused: " + bad
                                                                          : "WAVE refused: " + prefix + " (" + bad + ")";
        out.log_lines.push_back("ERROR " + why);
        report_.add(why);
        endWave("wave check failed", now, out);
        break;
      }
      const std::string refusal = high_.startWave(participants_, snap_, now);
      if (!refusal.empty()) {
        const std::string why = refusal.rfind("wave refused", 0) == 0 ? refusal : "WAVE refused: " + refusal;   // the wave texts already start with "wave refused:"
        out.log_lines.push_back("ERROR " + why);
        report_.add(why);
        endWave("wave refused", now, out);
        break;
      }
      if (wave_kind_ == WaveKind::LINEAR) {
        const WaveParams& lw = high_.waveParams();   // period and phase step after WAVE k v
        out.log_lines.push_back("[WAVE] linear: shape k " + fmt("%.3g", wave_command_.z_k) + ", speed v " + fmt("%.3g", wave_command_.speed) +
                                ": A=" + fmt("%.2f", lw.amplitude) + " m, period " + fmt("%.2f", lw.period) + " s (wave.period " + fmt("%.1f", w.period) +
                                " / v), peak speed " + fmt("%.3f", 6.283185307179586 * lw.amplitude / lw.period) +
                                " m/s, " + std::to_string(w.cycles) + " cycles, phase step " + fmt("%.3f", lw.phaseStepFor(static_cast<int>(participants_.size()))) +
                                " rad, ramp " + fmt("%.1f", w.ramp_time) + " s, max speed " + fmt("%.2f", w.max_speed) + " m/s");
      } else if (wave_command_.spin) {
        const WaveParams& sw = high_.waveParams();
        const double om = high_.ringOmega(), r = high_.waveRadius();
        out.log_lines.push_back("[WAVE] spin: N=" + std::to_string(high_.waveDrones()) + ", R=" + fmt("%.3f", r) + " m, omega " +
                                fmt("%.3f", om) + " rad/s (speed v " + fmt("%.3g", wave_command_.speed) + ", " +
                                fmt("%.1f", 6.283185307179586 / om) + " s per lap, " + std::to_string(sw.ring_laps) +
                                " lap(s)), speed " + fmt("%.2f", r * om) + " m/s, heights fixed, whole wave " +
                                fmt("%.1f", high_.waveDuration()) + " s");
      } else if (w.circle_mode == CircleMode::CONTINUOUS) {
        const int n = high_.waveDrones();
        const double kTwoPi = 6.283185307179586;
        const double kz = wave_command_.z_k, om = high_.ringOmega(), follow = high_.ringOmegaFollowable(kz, n);
        const double wz = kz * 0.5 * n * om, r = high_.waveRadius(), vz = w.ring_amplitude * wz;
        out.log_lines.push_back("[WAVE] shape k " + fmt("%.3g", kz) + " (" + fmt("%.3g", kz * 0.5 * n) + " bobs per lap), speed v " +
                                fmt("%.3g", wave_command_.speed) + ": omega = v x min(ring_omega " + fmt("%.3f", w.ring_omega) +
                                ", followable " + fmt("%.3f", follow) + " at z_track_speed " + fmt("%.2f", w.z_track_speed) + " m/s) = " +
                                fmt("%.3f", om) + " rad/s");
        out.log_lines.push_back("[WAVE] circular ring (equations): N=" + std::to_string(n) + ", R=" + fmt("%.3f", r) + " m, omega " +
                                fmt("%.3f", om) + " rad/s (" + fmt("%.1f", kTwoPi / om) + " s per lap, " +
                                std::to_string(w.ring_laps) + " lap(s)), xy phase 2 pi / N = " + fmt("%.3f", kTwoPi / n) + " rad, A=" +
                                fmt("%.2f", w.ring_amplitude) + " m at omega_z = k (N/2) omega = " + fmt("%.3g", kz) + " x " + fmt("%.3f", 0.5 * n * om) + " = " + fmt("%.3f", wz) + " rad/s (period " +
                                fmt("%.1f", kTwoPi / wz) + " s), z phase step " + fmt("%.3f", w.z_phase_step) + " rad, peak speed xy " +
                                fmt("%.2f", r * om) + " / z " + fmt("%.2f", vz) + " m/s, ramp " + fmt("%.1f", w.ramp_time) +
                                " s, whole wave " + fmt("%.1f", high_.waveDuration()) + " s");
        // the pattern closes round the ring only when N z phase steps are a whole number of turns (pi with odd N does not)
        const double turns = w.z_phase_step * n / kTwoPi;
        if (std::fabs(turns - std::round(turns)) > 1e-3)
          out.log_lines.push_back("WARN [WAVE] z_phase_step " + fmt("%.3f", w.z_phase_step) + " rad with " + std::to_string(n) +
                                  " drones does not close round the ring (" + fmt("%.2f", turns) + " turns): the last and the first drone are out of pattern");
        // in althold the stick clamp, not max_vel_z, sets the fastest z the drone can be asked for
        const LowLevelParams& ll = params_.low_level;
        if (ll.z_mode == ZModeSetting::ALTHOLD && ll.stick_per_mps_z > 0.0) {
          const double up = (ALTHOLD_STICK_MAX - ALTHOLD_STICK_CENTRE) / ll.stick_per_mps_z;
          const double down = (ALTHOLD_STICK_CENTRE - ALTHOLD_STICK_MIN) / ll.stick_per_mps_z;
          if (vz > down)
            out.log_lines.push_back("WARN [WAVE] z speed " + fmt("%.2f", vz) + " m/s is above what althold can ask for (up " + fmt("%.2f", up) +
                                    ", down " + fmt("%.2f", down) + " m/s: stick clamp " + fmt("%.0f", ALTHOLD_STICK_MIN) + ".." +
                                    fmt("%.0f", ALTHOLD_STICK_MAX) + " us / stick_per_mps_z): the drones will not reach the full amplitude, "
                                    "A <= " + fmt("%.2f", down / wz) + " m tracks");
        }
      } else {
        out.log_lines.push_back("[WAVE] circular (the ring turns while the drones bob): A=" + fmt("%.2f", w.amplitude) +
                                " m, period " + fmt("%.1f", w.period) + " s, " + std::to_string(w.cycles) +
                                " cycles, phase step " + fmt("%.3f", w.phaseStepFor(static_cast<int>(participants_.size()))) + " rad, " + std::to_string(w.laps) +
                                " lap(s) in the wave time " + fmt("%.1f", w.lap_time) + " s, radius " + fmt("%.3f", high_.waveRadius()) +
                                " m, ramp " + fmt("%.1f", w.ramp_time) + " s, max speed " + fmt("%.2f", w.max_speed) + " m/s");
      }
      setWaveStage(WaveStage::RUNNING, "check passed, wave started", now, out);
      break;
    }
      // RUNNING: waits until the wave says it is done, then every drone holds its start point
    case WaveStage::RUNNING:
      if (high_.wavePhase() == WavePhase::DONE) {
        std::string why;
        if (waveEndNeedsReform(&why)) {   // flying straight back would cross paths: hold in place, re-form once stable
          out.log_lines.push_back("WARN [SAFETY] wave end: " + why + ": every drone holds where it is; once the swarm is stable " +
                                  toString(formation_command_) + " is flown again by the planner (not straight back to the start points)");
          report_.add("wave end: " + why);
          endWave("wave done, drones off their start points", now, out);
          holdAirborneHere();
          if (params_.safety.close_abort_clear_integrator)   // a drone held at the end wound it up toward its wave set point
            for (const DroneRecord& r : records_)   // (endWave cleared participants_)
              if (isAirborne(r.flight) && r.controller == ControllerState::ACTIVE) out.clear_xy_integrator.push_back(r.id);
          close_followed_.clear();
          close_restart_who_ = "wave end";
          close_restart_pending_ = true;
          close_restart_counts_ = false;
          close_restart_cmds_.assign(1, formation_command_);
          close_restart_since_ = now;
          close_stable_since_ = -1.0;
          break;
        }
        high_.finishWave();   // every drone holds its start point
        setWaveStage(WaveStage::HOLD, "wave done, back at the start points", now, out);
      }
      break;
      // HOLD: command_hold s at the start points, then the state ends
    case WaveStage::HOLD:
      if (now - stage_since_ >= params_.mission.command_hold) endWave("wave complete", now, out);
      break;
  }
}

// ------------------------------------------------------------------------------ landing and faults

// true if the drone is in a flying state (take-off, hover, formation, wave, landing)
bool MissionDecision::isAirborne(FlightState s) {
  return s == FlightState::TAKING_OFF || s == FlightState::HOVER || s == FlightState::FORMATION_MAKING_CIRCLE ||
         s == FlightState::FORMATION_MAKING_LINEAR || s == FlightState::WAVE || s == FlightState::LANDING;
}

// true if the drone takes part in the running formation or wave
bool MissionDecision::isParticipant(DroneId id) const {
  for (DroneId p : participants_)
    if (p == id) return true;
  return false;
}

// lands one drone, state LANDING. land_mode controlled (and fresh odometry): this controller keeps flying it, x/y held where it
// is now, z sliding down at land_speed, disarmed at land_disarm_height (updateLanding). Otherwise, or with the odometry / link
// as the fault cause: the firmware LAND (firmwareLand), which only forces the throttle and lets x/y drift.
void MissionDecision::landDrone(DroneRecord& d, const char* caller, double now, MissionOutput& out) {
  const auto& m = params_.mission;
  const bool have = d.id >= 0 && d.id < static_cast<int>(snap_.drones.size());
  const DroneState s = have ? snap_.drones[d.id] : DroneState();
  const bool blind_cause = d.fault == FaultState::F1_FALLBACK &&
                           (d.fault_cause == FaultCode::ODOM_LOST || d.fault_cause == FaultCode::LINK_LOST);
  const bool controlled = m.land_mode == LandMode::CONTROLLED && have && s.odom_fresh && s.fcu.connected && !blind_cause;
  if (std::string(caller) != "LAND command")   // landing because of an error, not an order
    out.log_lines.push_back("ERROR " + names_[d.id] + ": LANDING due to " +
                            (d.fault != FaultState::NONE ? std::string(toString(d.fault_cause)) + " (" + caller + ")" : std::string(caller)));
  changeFlight(d, FlightState::LANDING, caller, now, out);
  d.disarm_sent_at = -1.0;
  d.land_stall = LandStall();
  if (!controlled) {
    firmwareLand(d, m.land_mode == LandMode::FIRMWARE ? std::string("land_mode firmware")
                                                      : std::string("no fresh odometry / FCU link, cannot hold x/y"), now, out);
    return;
  }
  d.controller = ControllerState::ACTIVE;   // already ACTIVE from HOVER (no reset); IDLE after an F1: activated fresh
  d.land_controlled = true;
  high_.setLanding(d.id, s.position, now);
  d.condition_since = now;                  // land_timeout counts from here
  out.log_lines.push_back(names_[d.id] + ": controlled landing: holding x/y (" + fmt("%.2f", s.position.x()) + ", " +
                          fmt("%.2f", s.position.y()) + "), descending at " + fmt("%.2f", m.land_speed) + " m/s from z " +
                          fmt("%.2f", s.position.z()) + " m, disarm at " + fmt("%.2f", m.land_disarm_height) +
                          " m above the floor z " + fmt("%.2f", d.start_position.z()) + " m");
}

// the firmware LAND: controller IDLE (one release is sent), hold cleared, land request sent; land_timeout restarts
void MissionDecision::firmwareLand(DroneRecord& d, const std::string& why, double now, MissionOutput& out) {
  d.controller = ControllerState::IDLE;   // the node sends the one all-zero release
  d.land_controlled = false;
  high_.clearHold(d.id);
  ActionRequest req;
  req.drone = d.id;
  req.action = DroneAction::LAND;
  out.actions.push_back(req);
  d.condition_since = now;                // land_timeout counts from the request
  out.log_lines.push_back("WARN " + names_[d.id] + ": firmware LAND (" + why + "): throttle only, x/y are not held");
}

// a drone LAND can act on right now: every flying state except LANDING itself -- hovering, mid take-off (handed off or not:
// landDrone works either way), in a formation or in a wave. 1 Dec 2026: LAND was refused while the swarm sat in a formation's
// SETTLE stage ("no drone is hovering or taking off"), and the two drones still flying could only be brought down with KILL.
bool MissionDecision::landable(FlightState f) {
  return f == FlightState::HOVER || f == FlightState::TAKING_OFF || f == FlightState::FORMATION_MAKING_CIRCLE ||
         f == FlightState::FORMATION_MAKING_LINEAR || f == FlightState::WAVE;
}

// LAND command: lands every flying drone at once, in any state (take-off, hover, formation, wave). A running formation or wave
// is ended first (its drones hold where they are), then every drone starts its own controlled landing from where it is.
// LAND never waits for the swarm to settle: a take-off or formation that never settles must not leave KILL as the only way down.
void MissionDecision::landCommand(double now, MissionOutput& out) {
  bool any = false;
  for (const auto& r : records_) any = any || landable(r.flight);
  if (!any) {
    warn(std::string("LAND refused: swarm is in ") + toString(state_) + ", no drone is in the air (or every one is already landing)", out);
    return;
  }
  if (inFormationState()) {
    out.log_lines.push_back("LAND: the running formation is stopped first, every drone lands from where it is");
    endFormation("LAND command", now, out);
  } else if (inWaveState()) {
    out.log_lines.push_back("LAND: the running wave is stopped first, every drone lands from where it is");
    endWave("LAND command", now, out);
  }
  clearExistingFormation("LAND started", out);
  changeState(SwarmState::LANDING, "LAND command", now, out);
  for (auto& r : records_)
    if (landable(r.flight)) landDrone(r, "LAND command", now, out);   // a drone in F1 lands too
}

// a landing drone is LANDED when the firmware reports disarmed after the request, or after land_timeout.
// controlled landing: DISARM at land_disarm_height above the take-off floor z; odometry or link lost, or land_timeout before
// that height -> firmware LAND; a DISARM not confirmed is sent again every second.
void MissionDecision::updateLanding(double now, MissionOutput& out) {
  const auto& m = params_.mission;
  for (auto& r : records_) {
    if (r.flight != FlightState::LANDING) continue;
    const DroneState& d = snap_.drones[r.id];
    // landed = the firmware reports disarmed in a status received after the land request
    const bool landed = d.fcu.stamp > r.condition_since && !d.fcu.armed;
    const bool timeout = now - r.condition_since > m.land_timeout;
    if (landed) {
      r.controller = ControllerState::IDLE;
      r.land_controlled = false;
      high_.clearHold(r.id);
      changeFlight(r, FlightState::LANDED, "landed and disarmed", now, out);
      continue;
    }
    if (r.land_controlled && r.disarm_sent_at < 0.0) {
      const double height = d.position.z() - r.start_position.z();
      // standing on something above the disarm height: it no longer goes down although the reference stays below it
      const bool stalled = d.odom_fresh && landingStalled(r.land_stall, now, d.position.z(), m.land_stall_drop, m.land_stall_time) &&
                           height <= m.land_stall_height;
      if (!d.odom_fresh || !d.fcu.connected) {
        firmwareLand(r, !d.fcu.connected ? "FCU link lost during the controlled landing" : "odometry lost during the controlled landing",
                     now, out);
      } else if (height <= m.land_disarm_height || stalled) {
        r.controller = ControllerState::IDLE;   // release the sticks; magisros holds the throttle low once disarmed
        high_.clearHold(r.id);
        r.disarm_sent_at = now;
        out.actions.push_back({r.id, DroneAction::DISARM, 0.0});
        out.log_lines.push_back(names_[r.id] + ": controlled landing: " + fmt("%.2f", height) + " m above the floor (" +
                                (height <= m.land_disarm_height
                                     ? "<= " + fmt("%.2f", m.land_disarm_height) + " m"
                                     : "touched down: no further descent for " + fmt("%.1f", m.land_stall_time) + " s") +
                                "), x/y error " +
                                fmt("%.1f", 100.0 * (d.position.head<2>() - r.start_position.head<2>()).norm()) +
                                " cm from the take-off point, DISARM");
      } else if (timeout) {
        firmwareLand(r, "land_timeout " + fmt("%.0f", m.land_timeout) + " s, still " + fmt("%.2f", height) + " m above the floor", now, out);
      }
      continue;
    }
    if (r.land_controlled && now - r.disarm_sent_at >= 1.0) {   // not yet confirmed disarmed: ask again
      r.disarm_sent_at = now;
      out.actions.push_back({r.id, DroneAction::DISARM, 0.0});
    }
    if (timeout) {
      const std::string why = names_[r.id] + " did not report disarmed within land_timeout (" +
                              fmt("%.0f", params_.mission.land_timeout) + " s), treated as LANDED";
      out.log_lines.push_back("ERROR " + why);
      report_.add(why);
      r.controller = ControllerState::IDLE;
      r.land_controlled = false;
      high_.clearHold(r.id);
      changeFlight(r, FlightState::LANDED, "land_timeout", now, out);
    }
  }
}

// when no drone is airborne any more, drops any move or wave and goes to LANDED
void MissionDecision::checkAllDown(double now, MissionOutput& out) {
  switch (state_) {
    case SwarmState::INIT: case SwarmState::PREFLIGHT: case SwarmState::ARMING: case SwarmState::ARMED:
    case SwarmState::LANDED:
      return;
    default:
      break;
  }
  bool any_landed = false;
  for (const auto& r : records_) {
    if (isAirborne(r.flight)) return;
    any_landed = any_landed || r.flight == FlightState::LANDED;
  }
  if (!any_landed) return;
  if (high_.moveGroupActive()) high_.stopMoveGroup();
  if (high_.waveActive()) high_.finishWave();
  participants_.clear();
  pending_.clear();
  changeState(SwarmState::LANDED, "every drone is down", now, out);
}

// applies the fault events of this tick: kill -> killDrone, cleared -> clearF1, new -> faultF1
void MissionDecision::applyFaults(const std::vector<FaultEvent>& faults, double now, MissionOutput& out) {
  for (const auto& ev : faults) {
    if (ev.drone < 0 || ev.drone >= static_cast<int>(records_.size())) continue;
    if (ev.emergency_stop) killDrone(records_[ev.drone], std::string("fault event ") + toString(ev.code), now, out);
    else if (ev.cleared) clearF1(ev, now, out);
    else faultF1(ev, now, out);
  }
}

// F1: controller released (the firmware holds level and altitude), hold cleared
// aborts the formation, or drops the drone from the wave, or lands it at once in a circular wave
void MissionDecision::faultF1(const FaultEvent& ev, double now, MissionOutput& out) {
  DroneRecord& d = records_[ev.drone];
  const FlightState f = d.flight;
  const bool in_air = f == FlightState::TAKING_OFF || f == FlightState::HOVER || f == FlightState::FORMATION_MAKING_CIRCLE ||
                      f == FlightState::FORMATION_MAKING_LINEAR || f == FlightState::WAVE;
  if (!in_air || d.fault == FaultState::F2_EMERGENCY_STOP) return;   // on the ground / landing / killed: nothing to fall back from
  const std::string what = names_[d.id] + ": " + toString(ev.code) + (ev.detail.empty() ? "" : " (" + ev.detail + ")");
  if (d.fault == FaultState::F1_FALLBACK && ev.code != FaultCode::OUT_OF_VIEW) {   // one more cause while already in F1: keep the clock, note the cause
    d.fault_cause = ev.code;
    out.log_lines.push_back("WARN [SAFETY] FAULT " + what + "\n        already in F1_FALLBACK: the cause changed, the fault_persist_time clock keeps running");
    return;
  }
  const bool participant = isParticipant(d.id);
  const bool circular_wave = inWaveState() && participant && (high_.waveActive() ? high_.waveKind() : wave_kind_) == WaveKind::CIRCULAR;
  d.fault = FaultState::F1_FALLBACK;
  d.fault_cause = ev.code;
  d.fault_since = ev.stamp > 0.0 ? ev.stamp : now;
  d.previous = d.flight;
  // LOW_BATTERY: the drone is still tracked (odometry and link are fine), so it is NOT released: it lands at once under this
  // controller (controlled descent, x/y held). 1 Dec 2026: released for fault_persist_time (4 s), drones drifted 1.2-1.7 m with
  // nobody holding x/y, out of the camera view, and two came down on the firmware alone.
  // ABOVE_CEILING: the same (still tracked); the force field and the wall of the ceiling did not bring it down, so the firmware's
  // altitude hold is not following the controller (2 Dec 2026: drone3 climbed from 1.0 to 1.5 m+ at 0.9 m/s while asked to descend).
  const bool land_now = ev.code == FaultCode::LOW_BATTERY || ev.code == FaultCode::ABOVE_CEILING ||
                        ev.code == FaultCode::OUT_OF_VIEW;
  if (land_now) {
    out.log_lines.push_back("WARN [SAFETY] FAULT " + what + "\n        response: controlled landing at once from where it is (the drone is still tracked: the "
                            "controller is not released)");
  } else {
    d.controller = ControllerState::IDLE;   // rpty released: the firmware holds level and altitude
    // a second dropout during the gentle return: the point it was returning to, not the point on the way
    d.fault_hold_valid = high_.recoveryTarget(d.id, &d.fault_hold) || high_.lastReference(d.id, &d.fault_hold);   // where it should be: resumed when the fault clears (clearF1)
    high_.clearHold(d.id);
    out.log_lines.push_back("WARN [SAFETY] FAULT " + what + "\n        response: F1_FALLBACK: controller released (rpty off, the firmware holds level and altitude), hold point cleared;" +
                            "\n        the drone lands if the cause lasts " + fmt("%.1f", params_.safety.fault_persist_time) +
                                " s (fault_persist_time), or returns to HOVER if it clears first");
  }
  report_.add("FAULT " + what);

  if (inFormationState() && participant) {   // the plan cannot continue without this drone
    out.log_lines.push_back("WARN formation aborted: " + names_[d.id] + " is faulty (the others hold where they are)");
    endFormation("fault in formation", now, out);
    // flown again once the swarm is stable: the faulty drone is back in HOVER (cause cleared) or down (5 Dec real run 151936: a 1 s
    // Wi-Fi stall aborted the formation, the WAVE after it was refused, "no formation")
    if (params_.safety.close_abort_enabled && params_.safety.close_abort_restart_after_fault &&
        formation_command_.type == OperatorCommandType::FORMATION)
      scheduleCloseRestart(formation_command_, false, now, out, "fault restart");
  } else if (inWaveState() && participant) {
    high_.dropWaveDrone(d.id);              // the wave keeps running for the others
    for (size_t i = 0; i < participants_.size(); ++i)
      if (participants_[i] == d.id) { participants_.erase(participants_.begin() + i); break; }
    if (params_.safety.fault_response == FaultResponse::SWARM_HOVER) {
      out.log_lines.push_back("WARN fault_response swarm_hover: the wave is stopped, everyone hovers");
      high_.finishWave();                    // drops the wave; then every other drone holds where it is
      for (DroneId id : participants_)
        if (id < static_cast<int>(snap_.drones.size())) high_.setHold(id, snap_.drones[id].position);
      endWave("fault: swarm_hover", now, out);
    }
  }
  if (land_now)
    landDrone(d, ev.code == FaultCode::LOW_BATTERY    ? "low battery: controlled landing at once"
                 : ev.code == FaultCode::OUT_OF_VIEW ? "outside the camera view: controlled landing at once"
                                                     : "above the ceiling: controlled landing at once",
              now, out);
  else if (circular_wave) landDrone(d, "fault in a circular wave: descends first", now, out);
}

// the cause went away in time: the drone holds where it is, controller ACTIVE again, back to HOVER
void MissionDecision::clearF1(const FaultEvent& ev, double now, MissionOutput& out) {
  DroneRecord& d = records_[ev.drone];
  if (d.fault != FaultState::F1_FALLBACK) return;
  if (d.flight == FlightState::LANDING || d.flight == FlightState::LANDED) {
    out.log_lines.push_back("WARN " + names_[d.id] + ": fault cleared, but landing has already started");
    return;
  }
  d.fault = FaultState::NONE;
  d.fault_cause = FaultCode::NONE;
  d.fault_since = -1.0;
  const bool have = ev.drone < static_cast<int>(snap_.drones.size());
  const bool resume_takeoff = d.flight == FlightState::TAKING_OFF && have && snap_.drones[d.id].takeoff_handoff;
  // a drone on a take-off stagger path (it was flying it: only airborne drones get an F1): back onto the planned path where it is
  // nearest, then the rest of it; never straight across to its final point (2 Dec 2026, Gazebo: the path was dropped and the drone
  // stayed at its lift-off point for the rest of the take-off)
  const bool on_path = d.flight == FlightState::TAKING_OFF && have && d.id < static_cast<int>(stagger_path_.size()) &&
                       !stagger_path_[d.id].empty();
  std::string where = "holding the current position";
  if (have && on_path) {
    const std::vector<Vec3> rest = resumeStaggerPath(stagger_path_[d.id], snap_.drones[d.id].position);
    const std::string what = high_.startTakeoffPath(d.id, snap_.drones[d.id].position, rest);
    d.fault_hold_valid = false;
    d.controller = ControllerState::ACTIVE;
    out.log_lines.push_back("[SAFETY] " + names_[d.id] + ": cause cleared (" + ev.detail + ")\n        response: back on its planned take-off path: " +
                            what + ", controller ACTIVE");
    return;
  }
  if (have) {
    const Vec3 now_at = snap_.drones[d.id].position;
    Vec3 hold = now_at;
    if (resume_takeoff) {
      hold = d.takeoff_target;      // one take-off: on to its take-off hold point (the steady check is against it), no restart
    } else {
      // back to the reference it had when the fault started, not where the firmware let it drift (see fault_hold.hpp)
      const FaultResume r = resumeHoldAfterFault(now_at, d.fault_hold_valid, d.fault_hold, params_.safety.fault_return_max_xy);
      hold = r.hold;
      if (r.restored_xy)
        where = "back to its pre-fault point (" + fmt("%.2f", hold.x()) + ", " + fmt("%.2f", hold.y()) + ", " + fmt("%.2f", hold.z()) +
                "), drifted " + fmt("%.0f", 100.0 * (now_at - hold).norm()) + " cm";
      else if (r.restored_z)
        where = "back to its pre-fault height " + fmt("%.2f", hold.z()) + " m (dz " + fmt("%+.0f", 100.0 * (now_at.z() - hold.z())) +
                " cm), x/y kept: drifted " + fmt("%.0f", 100.0 * std::hypot(now_at.x() - d.fault_hold.x(), now_at.y() - d.fault_hold.y())) +
                " cm > fault_return_max_xy";
    }
    high_.startRecovery(d.id, now_at, hold);   // from where it is, slowly, tilt limited: never a step it jumps at
  }
  d.fault_hold_valid = false;
  d.controller = ControllerState::ACTIVE;
  out.log_lines.push_back("[SAFETY] " + names_[d.id] + ": cause cleared (" + ev.detail + ")\n        response: " +
                          (resume_takeoff ? "take-off continues to its hold point (" + fmt("%.2f", d.takeoff_target.x()) + ", " +
                                                fmt("%.2f", d.takeoff_target.y()) + ", " + fmt("%.2f", d.takeoff_target.z()) + ")"
                                          : "back under control, " + where) +
                          ", controller ACTIVE");
  if (d.flight == FlightState::FORMATION_MAKING_CIRCLE || d.flight == FlightState::FORMATION_MAKING_LINEAR ||
      d.flight == FlightState::WAVE)
    changeFlight(d, FlightState::HOVER, "fault cleared", now, out);
}

// lands a drone whose F1 has lasted fault_persist_time
void MissionDecision::updateFaults(double now, MissionOutput& out) {
  for (auto& d : records_) {
    if (d.fault != FaultState::F1_FALLBACK) continue;
    if (!isAirborne(d.flight) || d.flight == FlightState::LANDING) continue;   // a landed (or never flown) drone is not landed again
    if (d.fault_since >= 0.0 && now - d.fault_since >= params_.safety.fault_persist_time) {
      landDrone(d, "fault persisted", now, out);
    }
  }
}

// F2: disarms the drone at once, removes it from the formation or wave
void MissionDecision::killDrone(DroneRecord& d, const std::string& why, double now, MissionOutput& out) {
  if (d.fault == FaultState::F2_EMERGENCY_STOP) return;
  const bool airborne = isAirborne(d.flight);
  ActionRequest req;
  req.drone = d.id;
  req.action = DroneAction::DISARM;
  out.actions.push_back(req);
  d.fault = FaultState::F2_EMERGENCY_STOP;
  d.fault_cause = FaultCode::KILL_SWITCH;
  d.fault_since = now;
  d.previous = d.flight;
  d.controller = ControllerState::IDLE;
  high_.clearHold(d.id);
  out.log_lines.push_back("ERROR KILL: " + names_[d.id] + " disarmed (F2_EMERGENCY_STOP, " + why + ")");
  report_.add("KILL " + names_[d.id]);
  if (inFormationState() && isParticipant(d.id)) {
    out.log_lines.push_back("WARN formation aborted: " + names_[d.id] + " was killed");
    endFormation("KILL in formation", now, out);
  } else if (inWaveState() && isParticipant(d.id)) {
    high_.dropWaveDrone(d.id);
    for (size_t i = 0; i < participants_.size(); ++i)
      if (participants_[i] == d.id) { participants_.erase(participants_.begin() + i); break; }
  }
  if (airborne) changeFlight(d, FlightState::LANDED, "KILL", now, out);
  else if (d.flight == FlightState::READY_ARMED) changeFlight(d, FlightState::READY_DISARMED, "KILL", now, out);
}

// KILL [id] command: kills one drone, or all if no id; ARMING or ARMED goes back to PREFLIGHT
void MissionDecision::killCommand(const OperatorCommand& cmd, double now, MissionOutput& out) {
  if (cmd.target >= static_cast<int>(records_.size())) {
    warn("KILL refused: no such drone", out);
    return;
  }
  for (auto& r : records_)
    if (cmd.target < 0 || r.id == cmd.target) killDrone(r, "KILL command", now, out);
  // killed on the ground in ARMING / ARMED: nobody is armed any more
  if (state_ == SwarmState::ARMING || state_ == SwarmState::ARMED) {
    arm_failed_ = false;
    changeState(SwarmState::PREFLIGHT, "KILL command", now, out);
  }
}

// ------------------------------------------------------------------------------ text

// one line with every drone's state, for the status blocks
std::string MissionDecision::droneLine() const {
  std::string s;
  for (size_t i = 0; i < records_.size(); ++i)
    s += (i ? " | " : "") + names_[i] + " " + toString(records_[i].flight);
  return s;
}

// issues of this state plus every open fault, 'none' if there are none
std::string MissionDecision::openIssues() const {
  std::string s = report_.ok() ? "" : report_.text();
  for (const auto& r : records_) {
    if (r.fault == FaultState::NONE) continue;
    s += std::string(s.empty() ? "" : "; ") + names_[r.id] + " " + toString(r.fault) + " (" + toString(r.fault_cause) + ")";
  }
  return s.empty() ? "none" : s;
}

// text of the STATUS command: swarm state, stage, queued commands, and per drone state, fault, controller, armed, odom age and position
std::string MissionDecision::statusTable(double now) const {
  std::ostringstream os;
  os << "[STATUS] swarm " << toString(state_) << "  t=" << fmt("%.2f", now - t0_) << " s  (in state "
     << fmt("%.1f", now - state_since_) << " s)";
  if (inFormationState()) os << "  stage=" << toString(stage_);
  if (inWaveState()) os << "  stage=" << toString(wave_stage_);
  if (!pending_.empty()) os << "  queued: " << queuedText(pending_);
  os << "\n";
  for (size_t i = 0; i < records_.size(); ++i) {
    const DroneRecord& r = records_[i];
    os << "         " << names_[i] << "  " << toString(r.flight) << "  fault=" << toString(r.fault)
       << "  ctrl=" << toString(r.controller);
    if (i < snap_.drones.size()) {
      const DroneState& d = snap_.drones[i];
      char buf[160];
      std::snprintf(buf, sizeof(buf), "  armed=%d  odom=%s age=%s  pos=(%.2f, %.2f, %.2f)", d.fcu.armed ? 1 : 0,
                    d.odom_fresh ? "fresh" : "STALE", d.stamp < 0 ? "never" : fmt("%.2fs", snap_.now - d.stamp).c_str(),
                    d.position.x(), d.position.y(), d.position.z());
      os << buf;
    }
    os << (i + 1 < records_.size() ? "\n" : "");
  }
  return os.str();
}

// ------------------------------------------------------------------------------ close_abort (safety.yaml)

// in a formation state or WAVE: a participant (flying, no fault, fresh odometry) closer than close_abort.gap (surface) to any drone with
// fresh odometry at about its height (|dz| < close_abort.dz) for close_abort.persist_time aborts the formation / wave
void MissionDecision::checkCloseAbort(double now, MissionOutput& out) {
  const SafetyParams& s = params_.safety;
  if (!s.close_abort_enabled || !(inFormationState() || inWaveState())) {
    close_hist_.clear();
    wave_off_since_.clear();
    close_last_t_ = -1.0;
    return;
  }
  const double dt = close_last_t_ < 0.0 || now - close_last_t_ > 0.5 ? 0.0 : now - close_last_t_;
  close_last_t_ = now;
  const double diameter = params_.high_level.planner.drone_diameter;
  const size_t n = std::min(records_.size(), snap_.drones.size());
  auto flown = [&](DroneId p) {
    if (p < 0 || p >= static_cast<DroneId>(n)) return false;
    const DroneRecord& a = records_[p];
    const DroneState& d = snap_.drones[p];
    return isAirborne(a.flight) && a.flight != FlightState::LANDING && a.fault == FaultState::NONE && d.stamp >= 0.0 && d.odom_fresh;
  };
  // 1. close pairs: time in the zone (gap < close_abort.gap, |dz| < dz) summed over the last `window` seconds
  std::map<std::pair<DroneId, DroneId>, double> gap_now;
  for (DroneId p : participants_) {
    if (!flown(p)) continue;
    const DroneState& da = snap_.drones[p];
    for (size_t j = 0; j < n; ++j) {
      if (static_cast<DroneId>(j) == p) continue;
      const DroneState& db = snap_.drones[j];
      if (db.stamp < 0.0 || !db.odom_fresh) continue;
      const Vec3 d = db.position - da.position;
      if (std::fabs(d.z()) >= s.close_abort_dz) continue;   // another layer
      const double gap = d.norm() - diameter;
      if (gap >= s.close_abort_gap) continue;
      const auto key = std::make_pair(p, static_cast<DroneId>(j));
      close_hist_[key].emplace_back(now, dt);
      gap_now[key] = gap;
    }
  }
  for (auto it = close_hist_.begin(); it != close_hist_.end();) {
    auto& q = it->second;
    while (!q.empty() && q.front().first < now - s.close_abort_window) q.pop_front();
    if (q.empty()) {
      it = close_hist_.erase(it);
      continue;
    }
    double total = 0.0;
    for (const auto& e : q) total += e.second;
    if (total >= s.close_abort_persist && total > 0.0) {
      const DroneId p = it->first.first, j = it->first.second;
      const auto g = gap_now.find(it->first);
      const std::string gap_text = g != gap_now.end() ? fmt("%.1f", 100.0 * g->second) + " cm apart now" : "apart again just now";
      close_hist_.clear();
      wave_off_since_.clear();
      abortForClose(names_[p] + " and " + names_[j] + " were closer than " + fmt("%.0f", 100.0 * s.close_abort_gap) + " cm (surface gap) for " +
                        fmt("%.1f", total) + " s within the last " + fmt("%.1f", s.close_abort_window) + " s (" + gap_text + ", limit " +
                        fmt("%.1f", s.close_abort_persist) + " s)",
                    now, out);
      return;
    }
    ++it;
  }
  // 2. a wave drone that does not follow its wave reference (held, blocked, pushed away)
  if (!s.wave_off_path_enabled || !inWaveState() || wave_stage_ != WaveStage::RUNNING) {
    wave_off_since_.clear();
    return;
  }
  for (DroneId p : participants_) {
    Vec3 ref;
    if (!flown(p) || !high_.lastReference(p, &ref)) {
      wave_off_since_.erase(p);
      continue;
    }
    const double err = (snap_.drones[p].position - ref).norm();
    if (err <= s.wave_off_path_distance) {
      wave_off_since_.erase(p);
      continue;
    }
    const auto it = wave_off_since_.emplace(p, now).first;
    if (now - it->second >= s.wave_off_path_time) {
      const double held = now - it->second;
      close_hist_.clear();
      wave_off_since_.clear();
      abortForClose(names_[p] + " is " + fmt("%.0f", 100.0 * err) + " cm off its wave path for " + fmt("%.1f", held) + " s (limit " +
                        fmt("%.0f", 100.0 * s.wave_off_path_distance) + " cm for " + fmt("%.1f", s.wave_off_path_time) +
                        " s): held, blocked or pushed",
                    now, out);
      return;
    }
  }
}

// stops the running formation (drones hold where they are) or wave (drones go back to their start points), then plans the restart
void MissionDecision::abortForClose(const std::string& why, double now, MissionOutput& out) {
  const SafetyParams& s = params_.safety;
  const bool wave = inWaveState();
  const OperatorCommand cmd = wave ? wave_command_ : formation_command_;
  out.log_lines.push_back("ERROR [SAFETY] CLOSE ABORT: " + why + "\n        response: " + (wave ? "the wave" : "the formation move") +
                          " (" + toString(cmd) + ") is aborted, every drone holds where it is (brake, push and retreat separate close pairs)");
  report_.add("CLOSE ABORT " + why);
  if (wave) {
    endWave("close_abort", now, out);
    holdAirborneHere();   // not back to the start points: the ring has turned, those paths cross each other
  } else {
    high_.stopMoveGroup();   // movers hold where they are
    clearExistingFormation("formation aborted: two drones too close", out);
    endFormation("close_abort", now, out);
  }
  if (s.close_abort_clear_integrator) {   // a held / blocked drone wound it up toward its old set point: let go, it would shoot that way
    for (const DroneRecord& r : records_)
      if (isAirborne(r.flight) && r.controller == ControllerState::ACTIVE) out.clear_xy_integrator.push_back(r.id);
  }
  scheduleCloseRestart(cmd, wave, now, out);
}

// the aborted command runs again once the swarm is stable (updateCloseRestart), unless restart is off or max_restarts is reached
void MissionDecision::scheduleCloseRestart(const OperatorCommand& cmd, bool wave, double now, MissionOutput& out, const std::string& who) {
  const SafetyParams& s = params_.safety;
  close_restart_who_ = who;
  if (!s.close_abort_restart) {
    out.log_lines.push_back("[SAFETY] " + who + ": restart is off: the operator gives the next command");
    return;
  }
  if (close_restarts_ >= s.close_abort_max_restarts) {
    warn(who + ": " + toString(cmd) + " is given up: aborted again after " + std::to_string(close_restarts_) + " restart(s) (max_restarts " +
             std::to_string(s.close_abort_max_restarts) + ")",
         out);
    close_restarts_ = 0;
    return;
  }
  close_restart_pending_ = true;
  close_restart_counts_ = true;
  close_restart_cmds_.clear();
  // a formation wave needs its formation: the drones hold wherever the wave left them, so the formation is flown again first
  if (wave && cmd.shape.empty() && formation_command_.type == OperatorCommandType::FORMATION) close_restart_cmds_.push_back(formation_command_);
  close_restart_cmds_.push_back(cmd);
  close_restart_since_ = now;
  close_stable_since_ = -1.0;
  close_followed_.clear();
  out.log_lines.push_back("[SAFETY] " + who + ": " + restartText() + " runs again (restart " + std::to_string(close_restarts_ + 1) + "/" +
                          std::to_string(s.close_abort_max_restarts) + ") once every flying drone is slower than " +
                          fmt("%.2f", s.close_abort_stable_speed) + " m/s and every pair at least " + fmt("%.0f", 100.0 * s.close_abort_clear_gap) +
                          " cm apart for " + fmt("%.1f", s.close_abort_stable_time) + " s (given up after " + fmt("%.0f", s.close_abort_restart_timeout) +
                          " s)");
}

// stable: every flying drone (controller ACTIVE, no fault) has fresh odometry and is slow, and no pair at about the same height is
// closer than clear_gap
bool MissionDecision::swarmStableForRestart(std::string* why) const {
  const SafetyParams& s = params_.safety;
  const double diameter = params_.high_level.planner.drone_diameter;
  const size_t n = std::min(records_.size(), snap_.drones.size());
  for (size_t i = 0; i < n; ++i) {
    const DroneRecord& r = records_[i];
    if (!isAirborne(r.flight)) continue;
    const DroneState& d = snap_.drones[i];
    if (r.fault != FaultState::NONE || r.controller != ControllerState::ACTIVE || !d.odom_fresh) {
      *why = names_[i] + " is not flown normally";
      return false;
    }
    if (d.velocity.norm() >= s.close_abort_stable_speed) {
      *why = names_[i] + " still moves";
      return false;
    }
    for (size_t j = 0; j < n; ++j) {
      if (j == i || snap_.drones[j].stamp < 0.0 || !snap_.drones[j].odom_fresh) continue;
      const Vec3 v = snap_.drones[j].position - d.position;
      if (std::fabs(v.z()) >= s.close_abort_dz) continue;
      if (v.norm() - diameter < s.close_abort_clear_gap) {
        *why = names_[i] + " and " + names_[j] + " are still close";
        return false;
      }
    }
  }
  return true;
}

// every tick: an aborted command waits in HOVER until the swarm is stable for stable_time, then runs again
void MissionDecision::updateCloseRestart(double now, MissionOutput& out) {
  if (!close_restart_pending_) return;
  const SafetyParams& s = params_.safety;
  if (state_ != SwarmState::HOVER) {   // landing, killed, ...: nothing to restart into
    cancelCloseRestart(std::string("the swarm is in ") + toString(state_), out);
    return;
  }
  followHoldPoints(now, out);
  std::string why;
  const bool stable = swarmStableForRestart(&why);
  if (now - close_restart_since_ > s.close_abort_restart_timeout) {
    cancelCloseRestart("not stable within " + fmt("%.0f", s.close_abort_restart_timeout) + " s (" + why + ")", out);
    return;
  }
  if (!stable) {
    close_stable_since_ = -1.0;
    return;
  }
  if (close_stable_since_ < 0.0) close_stable_since_ = now;
  if (now - close_stable_since_ < s.close_abort_stable_time) return;
  close_restart_pending_ = false;
  if (close_restart_counts_) {
    ++close_restarts_;
    out.log_lines.push_back("[SAFETY] " + close_restart_who_ + ": the swarm has been stable for " + fmt("%.1f", now - close_stable_since_) + " s: restart " +
                            std::to_string(close_restarts_) + "/" + std::to_string(s.close_abort_max_restarts) + ": " + restartText());
  } else {
    out.log_lines.push_back("[SAFETY] wave end: the swarm has been stable for " + fmt("%.1f", now - close_stable_since_) +
                            " s: the formation is flown again by the planner: " + restartText());
  }
  if (!adaptRestartToFlyingDrones(out)) return;
  // the first runs now, the rest wait in the queue (front, in order) until the swarm is back in HOVER
  for (size_t k = close_restart_cmds_.size(); k-- > 1;) pending_.push_front(close_restart_cmds_[k]);
  handleCommand(close_restart_cmds_.front(), now, out);
}

// a formation wave ends with a drone farther than wave_end_reform.max_offset from its start point (needs close_abort and a formation)
bool MissionDecision::waveEndNeedsReform(std::string* why) const {
  const SafetyParams& s = params_.safety;
  if (!s.close_abort_enabled || !s.wave_end_reform_enabled || !wave_command_.shape.empty() ||
      formation_command_.type != OperatorCommandType::FORMATION)
    return false;
  double worst = 0.0;
  DroneId who = -1;
  for (DroneId p : participants_) {
    Vec3 start;
    if (p < 0 || p >= static_cast<DroneId>(snap_.drones.size()) || !high_.waveStart(p, &start)) continue;
    const double off = (snap_.drones[p].position - start).norm();
    if (off > worst) {
      worst = off;
      who = p;
    }
  }
  if (who < 0 || worst <= s.wave_end_reform_offset) return false;
  *why = names_[who] + " is " + fmt("%.0f", 100.0 * worst) + " cm from its start point (limit " + fmt("%.0f", 100.0 * s.wave_end_reform_offset) + " cm)";
  return true;
}

// waiting for a restart / re-form: a drone moved more than hold_follow from its hold point (a hand let go of it elsewhere, the push or
// the camera-view field moved it) holds where it is now. Flying back would cross the others (5 Dec real run 122835).
void MissionDecision::followHoldPoints(double now, MissionOutput& out) {
  const SafetyParams& s = params_.safety;
  if (s.close_abort_hold_follow <= 0.0) return;
  if (now <= close_restart_since_) return;   // the tick of the abort: lastReference() is still the wave / move reference
  for (const DroneRecord& r : records_) {
    if (!isAirborne(r.flight) || r.controller != ControllerState::ACTIVE || r.fault != FaultState::NONE ||
        r.id >= static_cast<DroneId>(snap_.drones.size()) || !snap_.drones[r.id].odom_fresh)
      continue;
    Vec3 hold;
    if (!high_.lastReference(r.id, &hold)) continue;
    const Vec3 here = snap_.drones[r.id].position;
    const double off = (here - hold).norm();
    if (off <= s.close_abort_hold_follow) continue;
    high_.setHold(r.id, here);
    if (s.close_abort_clear_integrator) out.clear_xy_integrator.push_back(r.id);
    if (close_followed_.insert(r.id).second)   // once per drone and wait: a hand carrying it moves the point every hold_follow
      out.log_lines.push_back("[SAFETY] close_abort: " + names_[r.id] + " is " + fmt("%.0f", 100.0 * off) +
                              " cm from its hold point: it holds where it is now (" + fmt("%.2f", here.x()) + ", " + fmt("%.2f", here.y()) +
                              ", " + fmt("%.2f", here.z()) + ") instead of flying back past the others");
  }
}

// the restart's FORMATION asks for more drones than now hover healthy (one landed after a fault): it flies with those that do;
// fewer than 2: nothing to form, the swarm stays in HOVER. false = given up
bool MissionDecision::adaptRestartToFlyingDrones(MissionOutput& out) {
  int healthy = 0;
  for (const auto& r : records_) {
    const bool fresh = r.id < static_cast<int>(snap_.drones.size()) && snap_.drones[r.id].odom_fresh;
    if (r.flight == FlightState::HOVER && r.controller == ControllerState::ACTIVE && r.fault == FaultState::NONE && fresh) ++healthy;
  }
  for (auto& c : close_restart_cmds_) {
    if (c.type != OperatorCommandType::FORMATION || c.num_drones <= healthy) continue;
    if (healthy < 2) {
      warn(close_restart_who_ + ": " + restartText() + " is given up: only " + std::to_string(healthy) +
               " drone(s) still hovering (a formation needs 2): the swarm stays in HOVER",
           out);
      return false;
    }
    out.log_lines.push_back("[SAFETY] " + close_restart_who_ + ": " + toString(c) + " flies with the " + std::to_string(healthy) +
                            " drones still hovering");
    c.num_drones = healthy;
  }
  return true;
}

std::string MissionDecision::restartText() const {
  std::string t;
  for (const auto& c : close_restart_cmds_) t += (t.empty() ? "" : " then ") + toString(c);
  return t;
}

void MissionDecision::cancelCloseRestart(const std::string& why, MissionOutput& out) {
  if (!close_restart_pending_) return;
  close_restart_pending_ = false;
  if (close_restart_counts_) close_restarts_ = 0;
  out.log_lines.push_back("[SAFETY] " + close_restart_who_ + ": the " + std::string(close_restart_counts_ ? "restart" : "re-form") + " of " + restartText() +
                          " is cancelled: " + why);
}

}  // namespace magis_swarm_control
