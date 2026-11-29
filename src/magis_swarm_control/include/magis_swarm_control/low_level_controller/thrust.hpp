#pragma once
// Phase 3 of the low level: the throttle stick.
//   ALTHOLD: climb rate -> stick of the firmware altitude hold, with sigma-delta pulses below the smallest step.
//   DIRECT : vertical velocity PI -> acceleration -> thrust stick (tilt compensation, clamp, slew, bumpless start).
// Port of Cascade.climb_to_throttle, start_direct, velocity_to_throttle_direct (reference core.py).
#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

// althold stick range. The firmware turns the stick into a climb request (stick - 1500) / 4 cm/s, capped at -100 / +120 cm/s
// (MagisV2 altitudehold.cpp), so a stick below 1100 or above 1980 asks for nothing more. Below mincheck (1050 to 1100) the
// firmware sees THROTTLE_LOW: motors stop (MOTOR_STOP) and yaw is ignored, in the air. 1150 keeps a margin above that.
// With stick_per_mps_z the largest z velocity althold can ask for is (1980 - 1500) / stick_per_mps_z up and
// (1500 - 1150) / stick_per_mps_z down, whatever max_vel_z says.
constexpr double ALTHOLD_STICK_MIN = 1150.0;
constexpr double ALTHOLD_STICK_MAX = 1980.0;
constexpr double ALTHOLD_STICK_CENTRE = 1500.0;

struct ThrustState {
  double pulse_slot = -1.0;   // s into the sigma-delta slot, -1 = new slot
  double pulse_error = 0.0;   // m, climb owed
  int pulse_dir = 0;          // -1 / 0 / +1
  double z_integral = 0.0;    // m/s^2, direct mode
  double z_stick = -1.0;      // us, last direct stick, -1 = not started
};

class Thrust {
 public:
  explicit Thrust(const LowLevelParams& params);

  void reset();
  // ALTHOLD: vz = vertical velocity setpoint (m/s), dt in s -> stick us
  int altHold(double vz, double dt);
  // DIRECT: begin from the stick the firmware sees now (bumpless)
  void startDirect(const DroneState& state, double stick_now);
  bool directStarted() const { return s_.z_stick >= 0.0; }
  // the last altHold() / direct() call ended with the stick (or the acceleration) at its end
  bool atLimit() const { return at_limit_; }
  // DIRECT: vertical velocity setpoint -> stick us (starts itself from the centre stick if needed)
  int direct(const DroneState& state, double vz_sp, double dt);

 private:
  double tiltCos(const DroneState& state) const;

  LowLevelParams p_;
  ThrustState s_;
  bool at_limit_ = false;
};

}  // namespace magis_swarm_control
