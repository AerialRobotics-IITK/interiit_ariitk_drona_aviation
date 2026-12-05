#pragma once
// Phase 1 of the low level: position error -> velocity setpoint -> horizontal acceleration setpoint.
// Port of Cascade.position_to_velocity + velocity_to_accel (reference core.py), position mode only.
//   position P (speed caps) + velocity feed-forward -> velocity PID (filtered D on the measurement,
//   conditional integral clamp, drag feed-forward) -> acceleration with a jerk (slew) limit.
// The vertical part only produces the vertical velocity setpoint vel_sp.z() (thrust turns it into a stick).
#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

struct VelocityLoopState {
  Vec3 integral = Vec3::Zero();       // m/s^2 (xy used)
  Vec3 d_filtered = Vec3::Zero();     // m/s^2, low-pass D term
  Vec3 prev_velocity = Vec3::Zero();  // m/s
  bool has_prev_velocity = false;
  Vec3 prev_accel_sp = Vec3::Zero();  // m/s^2, for the jerk (slew) limit
  double z_integral = 0.0;            // m/s, slow height integral (pos_ki_z) added to the z velocity request
};

class VelocityLoop {
 public:
  explicit VelocityLoop(const LowLevelParams& params);

  struct Output {
    Vec3 vel_sp = Vec3::Zero();    // m/s, world frame
    Vec3 accel_sp = Vec3::Zero();  // m/s^2, world frame, horizontal (z = 0)
    unsigned limits = 0;           // LimitBit flags: the caps this tick reached
  };

  void reset();
  // the drone is on the floor: forget the horizontal integrator, D filter and acceleration (the caller sends level roll / pitch)
  void releaseHorizontal();
  // only the horizontal integrator (the acceleration keeps its jerk limit): its pull toward an old set point is forgotten
  void clearHorizontalIntegrator() { s_.integral.x() = 0.0; s_.integral.y() = 0.0; }
  // position P (capped) + the reference velocity, capped again: what the drone is asked to fly before any collision filter
  Vec3 velocitySetpoint(const DroneState& state, const ReferencePoint& ref) const;
  // dt in seconds (> 0). The reference acceleration (ref.acceleration, xy) is added as feed-forward (GOTO and the circle waves; x accel_ff_gain).
  // vel_override: when not null, replaces the velocity setpoint (the collision filter's result, capped the same way).
  Output update(const DroneState& state, const ReferencePoint& ref, double dt, const Vec3* vel_override = nullptr);

 private:
  double capXY(const ReferencePoint& ref) const;   // horizontal speed cap in force (reference cap or low_level.max_vel_xy)
  double capZ(const ReferencePoint& ref) const;    // vertical speed cap in force
  double heightError(const DroneState& state, const ReferencePoint& ref) const;   // led height target minus the height
  LowLevelParams p_;
  VelocityLoopState s_;
};

}  // namespace magis_swarm_control
