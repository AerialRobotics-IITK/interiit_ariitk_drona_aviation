#pragma once
// Phase 2 of the low level: horizontal acceleration + yaw -> roll / pitch / yaw sticks.
// Port of Cascade.accel_to_attitude, tilt_to_stick_us and yaw_rate_to_stick (reference core.py).
// Sign conventions (magis_bringup README, section 6): pitch + = nose down = flies forward, roll + = right
// side down = flies right, yaw stick + = clockwise, throttle + = climb. World ENU, body FLU.
#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

// Centre of every RC stick, us. The only copy (thrust.cpp and low_level_controller.cpp use it).
inline constexpr int STICK_CENTRE = 1500;

struct AttitudeSetpoint {
  double roll = 0.0;   // rad, + = right side down
  double pitch = 0.0;  // rad, + = nose down
  double tilt = 0.0;   // rad, hypot(roll, pitch) after the max_tilt clamp
};

class Attitude {
 public:
  explicit Attitude(const LowLevelParams& params);

  struct Output {
    AttitudeSetpoint setpoint;
    double roll_deg = 0.0, pitch_deg = 0.0;  // commanded tilt, deg
    double yaw_rate = 0.0;                   // rad/s, commanded turn rate (after max_yaw_rate)
    int roll_us = STICK_CENTRE, pitch_us = STICK_CENTRE, yaw_us = STICK_CENTRE;
    unsigned limits = 0;                     // LimitBit flags: LIMIT_TILT, LIMIT_YAW_RATE
  };

  // accel: world horizontal acceleration (x, y used); yaw: measured; yaw_sp: desired (rad)
  // steer_yaw false: no yaw control, yaw stick centred (yaw_sp ignored); yaw is still used for the heading frame of roll/pitch
  Output update(const Vec3& accel, double yaw, double yaw_sp, bool steer_yaw = true) const;
  // signed tilt (deg) -> signed stick offset from 1500 (us) through the measured map (linear if the map is empty)
  double tiltToStickUs(double deg) const;

 private:
  LowLevelParams p_;
};

}  // namespace magis_swarm_control
