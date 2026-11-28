#include "magis_swarm_control/low_level_controller/thrust.hpp"

#include <algorithm>
#include <cmath>

#include "magis_swarm_control/low_level_controller/attitude.hpp"  // STICK_CENTRE
#include "magis_swarm_control/utils/math_utils.hpp"

namespace magis_swarm_control {

namespace {
// bounded tilt compensation: cos(tilt) is floored at cos(max_tilt + 5 deg), never beyond 45 deg (from core.py)
constexpr double TILT_COMP_MARGIN_DEG = 5.0;
constexpr double TILT_COMP_LIMIT_DEG = 45.0;
// althold stick range. The firmware turns the stick into a climb request (stick - 1500) / 4 cm/s, capped at -100 / +120 cm/s
// (MagisV2 altitudehold.cpp), so a stick below 1100 or above 1980 asks for nothing more. Below mincheck (1050 to 1100) the
// firmware sees THROTTLE_LOW: motors stop (MOTOR_STOP) and yaw is ignored, in the air. 1150 keeps a margin above that.
constexpr double ALTHOLD_STICK_MIN = 1150.0;
constexpr double ALTHOLD_STICK_MAX = 1980.0;
}  // namespace

// stores the settings
Thrust::Thrust(const LowLevelParams& params) : p_(params) {}

// clears the thrust state
void Thrust::reset() { s_ = ThrustState(); }

// throttle stick when the firmware holds altitude: centre for small climbs, short up or down pulses for slow ones, a proportional stick for fast ones
int Thrust::altHold(double vz, double dt) {
  // The firmware altitude hold ignores sticks within +-40 us of centre, so the smallest climb it can be asked
  // for is v_min = throttle_deadband / stick_per_mps_z (~0.1 m/s). Faster climbs map linearly. Slower ones
  // (the small corrections of the position loop while hovering) are pulse modulated: every z_pulse_period s
  // the stick is set to the smallest step up, down or centre, chosen so the average climb equals vz
  // (first-order sigma-delta).
  const double step = p_.throttle_deadband;
  const double v_min = step / p_.stick_per_mps_z;
  if (std::fabs(vz) < p_.z_hold_deadband) {
    s_.pulse_slot = -1.0; s_.pulse_error = 0.0; s_.pulse_dir = 0;
    return STICK_CENTRE;
  }
  if (std::fabs(vz) >= v_min || p_.z_pulse_period <= 0.0 || dt <= 0.0) {
    s_.pulse_slot = -1.0; s_.pulse_error = 0.0; s_.pulse_dir = 0;
    return stick(clamp(STICK_CENTRE + std::copysign(std::max(step, p_.stick_per_mps_z * std::fabs(vz)), vz),
                       ALTHOLD_STICK_MIN, ALTHOLD_STICK_MAX));
  }
  const double T = p_.z_pulse_period;
  if (s_.pulse_slot < 0.0 || s_.pulse_slot >= T - 1e-9) {  // start of a slot: decide it
    s_.pulse_slot = 0.0;
    s_.pulse_error += vz * T;  // climb wanted during this slot
    s_.pulse_dir = s_.pulse_error >= 0.5 * v_min * T ? 1 : (s_.pulse_error <= -0.5 * v_min * T ? -1 : 0);
    s_.pulse_error -= s_.pulse_dir * v_min * T;  // minus what the slot will fly
    s_.pulse_error = clamp(s_.pulse_error, -v_min * T, v_min * T);
  }
  s_.pulse_slot += dt;
  return s_.pulse_dir != 0 ? stick(STICK_CENTRE + s_.pulse_dir * step) : STICK_CENTRE;
}

// how much lift is lost because the drone is tilted (cos roll times cos pitch, not below a floor)
double Thrust::tiltCos(const DroneState& state) const {
  const double floor_cos = std::cos(std::min(p_.max_tilt_deg + TILT_COMP_MARGIN_DEG, TILT_COMP_LIMIT_DEG) * M_PI / 180.0);
  return std::max(std::cos(state.roll) * std::cos(state.pitch), floor_cos);
}

// starts direct throttle so that the first stick equals the one the firmware sees now (no jump)
void Thrust::startDirect(const DroneState& state, double stick_now) {
  // the integrator is set so the first output is stick_now at the current tilt
  const double k = std::max(p_.stick_per_mps2_z, 1e-6);
  s_.z_integral = clamp(((stick_now - p_.stick_zero_thrust) * tiltCos(state) - (p_.hover_stick - p_.stick_zero_thrust)) / k,
                        -p_.vel_i_max_z, p_.vel_i_max_z);
  s_.z_stick = stick_now;
}

// direct throttle: PI on the climb rate, hover stick, tilt compensation and a slew limit
int Thrust::direct(const DroneState& state, double vz_sp, double dt) {
  if (s_.z_stick < 0.0) startDirect(state, STICK_CENTRE);
  const double ez = vz_sp - state.velocity.z();
  double az = p_.vel_kp_z * ez + s_.z_integral;
  if (std::fabs(az) <= p_.max_accel_z || ez * az < 0.0)  // conditional integration
    s_.z_integral = clamp(s_.z_integral + p_.vel_ki_z * ez * dt, -p_.vel_i_max_z, p_.vel_i_max_z);
  az = clamp(az, -p_.max_accel_z, p_.max_accel_z);
  const double u_raw = p_.stick_zero_thrust +
                       (p_.hover_stick - p_.stick_zero_thrust + p_.stick_per_mps2_z * az) / tiltCos(state);
  const double u = clamp(u_raw, p_.z_stick_min, p_.z_stick_max);
  const double step = p_.z_stick_slew * dt;
  s_.z_stick += clamp(u - s_.z_stick, -step, step);
  return stick(s_.z_stick);
}

}  // namespace magis_swarm_control
