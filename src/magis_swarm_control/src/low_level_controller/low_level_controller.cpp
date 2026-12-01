#include "magis_swarm_control/low_level_controller/low_level_controller.hpp"

#include <algorithm>
#include <cmath>

#include "magis_swarm_control/utils/math_utils.hpp"

namespace magis_swarm_control {

namespace {
// "steady" for the switch to manual throttle: |vz| below this (from node.py)
constexpr double SWITCH_STEADY_VZ = 0.3;  // m/s
// the firmware ALTHOLD report only counts this long after the z-mode changed (from node.py)
constexpr double REPORT_GRACE = 1.0;      // s
constexpr int REPORTS_TO_REVERT = 2;
constexpr double DT_MIN = 1e-3, DT_MAX = 0.1;  // s, tick dt limits (from node.py)
constexpr double RAD2DEG = 180.0 / M_PI;
constexpr double GRAVITY = 9.80665;  // m/s^2 (as in velocity_loop.cpp)

// true if the firmware reports this mode box as active
bool hasBox(const std::vector<std::string>& boxes, const char* name) {
  return std::find(boxes.begin(), boxes.end(), name) != boxes.end();
}
}  // namespace

// stores the settings and builds the velocity loop, attitude and thrust modules of this drone
LowLevelController::LowLevelController(const LowLevelParams& params)
    : p_(params), velocity_loop_(params), attitude_(params), thrust_(params) {}

// starts controlling this drone: clears all loops and starts in altitude hold
void LowLevelController::activate(const DroneState& state, double now) {
  velocity_loop_.reset();
  thrust_.reset();
  z_ = ZModeState();
  z_.active_since = now;
  request_time_ = -1.0;
  last_status_stamp_ = -1.0;
  holding_ = false;
  last_state_ = state;
  // yaw_lock: every drone holds the SAME world heading, yaw_lock_heading_deg (0 = nose along +x), not the one it happens to have now;
  // a drone put down at another heading turns there at max_yaw_rate after the hand-off
  locked_yaw_ = wrapPi(p_.yaw_lock_heading_deg / RAD2DEG);
  if (p_.yaw_lock) {
    std::string msg = state.name + ": yaw locked at " + std::to_string(static_cast<int>(std::lround(locked_yaw_ * RAD2DEG))) + " deg" +
                      (std::fabs(locked_yaw_) < 1e-9 ? " (nose along +x)" : "");
    if (std::isfinite(state.yaw))
      msg += ", now at " + std::to_string(static_cast<int>(std::lround(wrapPi(state.yaw) * RAD2DEG))) + " deg" +
             (std::fabs(wrapPi(locked_yaw_ - state.yaw)) > 10.0 / RAD2DEG
                  ? ": it turns there once " + std::to_string(static_cast<int>(std::lround(100.0 * p_.yaw_lock_start_height))) +
                        " cm above its take-off spot (put it down facing that way)"
                  : "");
    pending_messages_.push_back(msg);
  }
  else
    pending_messages_.push_back(state.name + ": yaw unlocked: no yaw control, yaw stick centred");
}

// stops controlling this drone: clears all loops
void LowLevelController::deactivate() {
  velocity_loop_.reset();
  thrust_.reset();
  z_ = ZModeState();
  holding_ = false;
  // a SET_MODE_ANGLE reply arriving after this is handled in onSetModeResult
}

// goes back to the firmware's own altitude hold, remembers why and when
void LowLevelController::zToAlthold(const std::string& why, double now) {
  if (z_.mode != ZMode::ALTHOLD) pending_messages_.push_back("z: back to the firmware altitude hold (" + why + ")");
  z_.mode = ZMode::ALTHOLD;
  z_.active_since = now;
  z_.last_attempt = now;  // retry only after z_direct_retry
  z_.althold_reports = 0;
}

// the answer to the 'manual throttle' request: refused -> back to altitude hold, accepted -> direct mode starts
void LowLevelController::onSetModeResult(bool success, double now) {
  if (z_.mode != ZMode::SWITCHING) {
    // went idle (or fell back) meanwhile: if the firmware did switch, put it back to altitude hold
    if (success) pending_althold_ = true;
    return;
  }
  if (!success) {
    zToAlthold("manual throttle refused", now);
    return;
  }
  thrust_.startDirect(last_state_, STICK_CENTRE);  // the firmware sees 1500 right now
  z_.mode = ZMode::DIRECT;
  z_.active_since = now;
  z_.althold_reports = 0;
  pending_messages_.push_back("z: direct (manual throttle, this controller flies z)");
}

// decides how height is controlled this tick: follows the firmware back to altitude hold, or asks for manual throttle when z_mode is direct and the drone is steady
void LowLevelController::zUpdate(const DroneState& state, double now, Output& out) {
  if (z_.mode == ZMode::DIRECT && state.fcu.stamp > last_status_stamp_) {
    // follow the firmware if it reports altitude hold while direct (magisros reverted); count only statuses
    // stamped after the request
    last_status_stamp_ = state.fcu.stamp;
    if (state.fcu.stamp > request_time_ && now - z_.active_since > REPORT_GRACE && hasBox(state.fcu.active_boxes, "BARO")) {
      if (++z_.althold_reports >= REPORTS_TO_REVERT) zToAlthold("firmware reports ALTHOLD", now);
    } else {
      z_.althold_reports = 0;
    }
  }
  const bool retry_ok = z_.last_attempt < 0.0 || now - z_.last_attempt >= p_.z_direct_retry;
  if (p_.z_mode == ZModeSetting::DIRECT && z_.mode == ZMode::ALTHOLD && retry_ok) {
    if (now - z_.active_since >= p_.z_direct_delay && state.position.z() >= p_.z_direct_min_alt &&
        std::fabs(state.velocity.z()) <= SWITCH_STEADY_VZ) {
      z_.mode = ZMode::SWITCHING;
      z_.active_since = now;
      z_.request_angle = true;
      request_time_ = now;
      out.request_set_mode_angle = true;
      pending_messages_.push_back("z: requesting manual throttle (stick held at 1500)");
    }
  }
}

// the reference to fly: the high level's, or the position the drone had when the setpoint was lost
ReferencePoint LowLevelController::selectReference(const DroneState& state, const DesiredState& desired, double now) {
  ReferencePoint ref;
  if (!desired.valid || now - desired.stamp > p_.setpoint_timeout) {
    if (!holding_) {
      holding_ = true;
      hold_pos_ = state.position;
      hold_yaw_ = state.yaw;
    }
    ref.position = hold_pos_;
    ref.yaw = hold_yaw_;
  } else {
    holding_ = false;
    ref = desired.ref;
  }
  return ref;
}

// the velocity setpoint before the collision filter (position P plus the reference velocity)
Vec3 LowLevelController::nominalVelocity(const DroneState& state, const DesiredState& desired, double now) {
  return velocity_loop_.velocitySetpoint(state, selectReference(state, desired, now));
}

// every tick of an active drone: reference in, four sticks out
// position and velocity loop -> acceleration -> tilt and yaw sticks, plus the throttle; a lost reference makes it hold the position it had
LowLevelController::Output LowLevelController::update(const DroneState& state, const DesiredState& desired,
                                                      double now, double dt, const Vec3* vel_override) {
  Output out;
  dt = clamp(dt, DT_MIN, DT_MAX);
  last_state_ = state;

  // setpoint lost: hold the position the drone had when it was lost
  const ReferencePoint ref = selectReference(state, desired, now);

  zUpdate(state, now, out);

  const VelocityLoop::Output vl = velocity_loop_.update(state, ref, dt, vel_override);
  // yaw_lock true: steer to yaw_lock_heading_deg (the high level's ref.yaw is not used), but not yet during the first
  // yaw_lock_start_height of a take-off (desired.yaw_hold); false: no yaw control
  const bool steer_yaw = p_.yaw_lock && !desired.yaw_hold;
  const double yaw_sp = steer_yaw ? locked_yaw_ : state.yaw;
  const Attitude::Output att = attitude_.update(vl.accel_sp, state.yaw, yaw_sp, steer_yaw);

  int throttle;
  if (z_.mode == ZMode::SWITCHING) throttle = STICK_CENTRE;  // bridge: 1500 is "hold" in ALTHOLD and ~hover in manual
  else if (z_.mode == ZMode::DIRECT) throttle = thrust_.direct(state, vl.vel_sp.z(), dt);
  else throttle = thrust_.altHold(vl.vel_sp.z(), dt);

  out.command.roll_us = att.roll_us;
  out.command.pitch_us = att.pitch_us;
  out.command.yaw_us = att.yaw_us;
  out.command.throttle_us = throttle;
  out.command.release = false;

  out.debug.limits = vl.limits | att.limits | (z_.mode != ZMode::SWITCHING && thrust_.atLimit() ? LIMIT_THROTTLE : 0u);
  out.debug.vel_sp = vl.vel_sp;
  out.debug.accel_sp = vl.accel_sp;
  out.debug.roll_deg = att.roll_deg;
  out.debug.pitch_deg = att.pitch_deg;
  out.debug.tilt_deg = att.setpoint.tilt * RAD2DEG;
  out.debug.yaw_deg = yaw_sp * RAD2DEG;   // the heading actually steered to (unlocked: the measured one)
  out.debug.yaw_rate_deg_s = att.yaw_rate * RAD2DEG;

  if (pending_althold_) {
    out.request_set_mode_althold = true;
    pending_althold_ = false;
  }
  out.messages.swap(pending_messages_);
  pending_messages_.clear();
  z_.request_angle = false;
  return out;
}

}  // namespace magis_swarm_control
