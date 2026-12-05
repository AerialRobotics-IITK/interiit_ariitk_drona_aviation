#pragma once
// One per drone: runs the three phases (velocity loop -> attitude -> thrust) every tick, holds the drone's own
// last position when the setpoint is lost, and owns the z-mode machine ALTHOLD -> SWITCHING -> DIRECT.
// Port of Cascade.update + the z-mode logic of the reference node.py (position mode only).
#include <string>
#include <vector>

#include "magis_swarm_control/low_level_controller/attitude.hpp"
#include "magis_swarm_control/low_level_controller/thrust.hpp"
#include "magis_swarm_control/low_level_controller/velocity_loop.hpp"
#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

enum class ZMode { ALTHOLD, SWITCHING, DIRECT };  // z sub-state of ACTIVE

struct ZModeState {
  ZMode mode = ZMode::ALTHOLD;
  double active_since = -1.0;  // s, last z-mode change / the controller became ACTIVE
  double last_attempt = -1.0;  // s, a refusal or revert, for z_direct_retry (-1 = none yet)
  int althold_reports = 0;     // firmware said ALTHOLD (BARO active) while DIRECT (revert at 2)
  bool request_angle = false;  // -> ActionRequest SET_MODE_ANGLE (taken by the node)
};

class LowLevelController {
 public:
  explicit LowLevelController(const LowLevelParams& params);

  struct Output {
    AttitudeThrustCommand command;   // release stays false: the node sets it on ACTIVE -> IDLE
    ControllerDebug debug;
    bool request_set_mode_angle = false;    // once, when the z-mode machine starts SWITCHING
    bool request_set_mode_althold = false;  // once, to undo a manual-throttle switch that came too late
    std::vector<std::string> messages;      // z-mode log lines for the publisher (core has no logging)
  };

  // The controller became ACTIVE: reset every integrator / filter / pulse state.
  void activate(const DroneState& state, double now);
  // The controller went IDLE (the node publishes the one all-zero rpty).
  void deactivate();
  // forget the horizontal velocity integrator (an aborted wave: a held drone wound it up toward its old set point)
  void clearHorizontalIntegrator() { velocity_loop_.clearHorizontalIntegrator(); }
  // the velocity this drone would be asked to fly this tick (the input of the collision filter)
  Vec3 nominalVelocity(const DroneState& state, const DesiredState& desired, double now);
  // desired.stamp must be the node clock of the tick that produced it (older than setpoint_timeout = lost).
  // vel_override: when not null, the collision filter's velocity setpoint replaces the nominal one.
  Output update(const DroneState& state, const DesiredState& desired, double now, double dt,
                const Vec3* vel_override = nullptr);
  // Reply to the SET_MODE_ANGLE request: refused -> back to ALTHOLD, accepted -> DIRECT.
  void onSetModeResult(bool success, double now);

  ZMode zMode() const { return z_.mode; }
  bool holdingOwnPosition() const { return holding_; }
  double lockedYaw() const { return locked_yaw_; }   // rad, the heading held when yaw_lock is true (yaw_lock_heading_deg)

 private:
  ReferencePoint selectReference(const DroneState& state, const DesiredState& desired, double now);
  void zUpdate(const DroneState& state, double now, Output& out);
  void zToAlthold(const std::string& why, double now);

  LowLevelParams p_;
  VelocityLoop velocity_loop_;
  Attitude attitude_;
  Thrust thrust_;
  ZModeState z_;
  DroneState last_state_;
  double request_time_ = -1.0;       // s, when SET_MODE_ANGLE was requested (only newer FCU statuses count)
  double last_status_stamp_ = -1.0;  // s, FcuStatus::stamp already counted
  bool pending_althold_ = false;
  std::vector<std::string> pending_messages_;
  bool holding_ = false;             // setpoint lost: holding hold_pos_
  Vec3 hold_pos_ = Vec3::Zero();
  double hold_yaw_ = 0.0;
  double locked_yaw_ = 0.0;          // rad, yaw_lock: the world heading held (yaw_lock_heading_deg)
};

}  // namespace magis_swarm_control
