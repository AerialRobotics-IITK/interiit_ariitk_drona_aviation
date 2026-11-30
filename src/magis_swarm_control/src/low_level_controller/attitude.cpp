#include "magis_swarm_control/low_level_controller/attitude.hpp"

#include <cmath>

#include "magis_swarm_control/utils/math_utils.hpp"

namespace magis_swarm_control {

namespace {
constexpr double GRAVITY = 9.80665;  // m/s^2
constexpr double RAD2DEG = 180.0 / M_PI;
}  // namespace

// stores the settings
Attitude::Attitude(const LowLevelParams& params) : p_(params) {}

// tilt angle in degrees to a stick offset in us, from the tilt_map table
double Attitude::tiltToStickUs(double deg) const {
  const auto& xs = p_.tilt_map_deg;
  const auto& ys = p_.tilt_map_us;
  if (xs.size() < 2 || xs.size() != ys.size()) return p_.stick_per_deg * deg;
  const double a = std::fabs(deg);
  for (size_t k = 1; k < xs.size(); ++k) {
    if (a <= xs[k] || k == xs.size() - 1) {
      const double span = xs[k] - xs[k - 1];
      const double f = span > 0.0 ? (a - xs[k - 1]) / span : 0.0;
      return std::copysign(ys[k - 1] + f * (ys[k] - ys[k - 1]), deg);
    }
  }
  return 0.0;
}

// acceleration setpoint -> pitch and roll in the drone's heading frame (limited to max_tilt_deg) -> roll and pitch sticks, and yaw error -> yaw rate -> yaw stick
Attitude::Output Attitude::update(const Vec3& accel, double yaw, double yaw_sp, bool steer_yaw) const {
  Output out;
  // world horizontal acceleration -> heading frame
  const double c = std::cos(yaw), s = std::sin(yaw);
  const double a_fwd = c * accel.x() + s * accel.y();
  const double a_left = -s * accel.x() + c * accel.y();
  const double m = p_.max_tilt_deg;
  const double pitch_wanted = std::atan2(a_fwd, GRAVITY) * RAD2DEG;
  const double roll_wanted = -std::atan2(a_left, GRAVITY) * RAD2DEG;
  if (std::fabs(pitch_wanted) >= m || std::fabs(roll_wanted) >= m) out.limits |= LIMIT_TILT;
  out.pitch_deg = clamp(pitch_wanted, -m, m);   // + = nose down = forward
  out.roll_deg = clamp(roll_wanted, -m, m);     // + = right down = right
  out.setpoint.roll = out.roll_deg / RAD2DEG;
  out.setpoint.pitch = out.pitch_deg / RAD2DEG;
  out.setpoint.tilt = std::hypot(out.setpoint.roll, out.setpoint.pitch);
  out.roll_us = stick(STICK_CENTRE + tiltToStickUs(out.roll_deg));
  out.pitch_us = stick(STICK_CENTRE + tiltToStickUs(out.pitch_deg));

  if (!steer_yaw) return out;   // yaw unlocked: yaw_rate 0, yaw stick centred
  // yaw error -> turn rate -> stick (+ stick = clockwise, so a counter-clockwise turn lowers it)
  const double yaw_rate_wanted = p_.yaw_kp * wrapPi(yaw_sp - yaw);
  if (std::fabs(yaw_rate_wanted) >= p_.max_yaw_rate) out.limits |= LIMIT_YAW_RATE;
  out.yaw_rate = clamp(yaw_rate_wanted, -p_.max_yaw_rate, p_.max_yaw_rate);
  out.yaw_us = stick(STICK_CENTRE - p_.stick_per_rad_s * out.yaw_rate);
  return out;
}

}  // namespace magis_swarm_control
