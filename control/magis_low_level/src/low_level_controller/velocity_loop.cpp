#include "magis_swarm_control/low_level_controller/velocity_loop.hpp"

#include <algorithm>
#include <cmath>

#include "magis_swarm_control/utils/math_utils.hpp"

namespace magis_swarm_control {

namespace {
constexpr double GRAVITY = 9.80665;  // m/s^2
constexpr double AT_LIMIT = 0.999;   // a value this close to its cap counts as at the cap
}

// stores the settings
VelocityLoop::VelocityLoop(const LowLevelParams& params) : p_(params) {}

// the speed caps in force: the low level maximum, or the lower cap the reference brings with it (the take-off climb)
double VelocityLoop::capXY(const ReferencePoint& ref) const {
  return ref.max_vel_xy > 0.0 ? std::min(p_.max_vel_xy, ref.max_vel_xy) : p_.max_vel_xy;
}
double VelocityLoop::capZ(const ReferencePoint& ref) const {
  return ref.max_vel_z > 0.0 ? std::min(p_.max_vel_z, ref.max_vel_z) : p_.max_vel_z;
}

// clears the integral, the filtered D term and the last acceleration
void VelocityLoop::reset() { s_ = VelocityLoopState(); }

// position P (capped) plus the reference velocity (feed-forward), capped again.
// z has no inner velocity loop in althold mode (thrust.cpp maps the rate request straight to a stick for the
// firmware's own barometer altitude hold), so a pure P here is a gain wrapped around a laggy, unseen actuator:
// it settles into a sustained oscillation instead of damping out (seen on a real drone, 27 Nov, ~0.2 m amplitude,
// never decaying). pos_kd_z subtracts a share of the actual climb rate from the request, so the controller backs
// off as soon as it is moving fast towards the target instead of only reacting to the position error.
// z_lead_time: the height target is taken z_lead_time ahead along the reference (z + lead * vz): the firmware altitude hold lags
// 0.10-0.14 s behind a bobbing reference (5 Dec real run 141236). pos_ki_z: a slow integral of the height error (the drones flew
// 1-3 cm high in every wave), only while the error is below pos_i_window_z.
double VelocityLoop::heightError(const DroneState& state, const ReferencePoint& ref) const {
  return ref.position.z() + p_.z_lead_time * ref.velocity.z() - state.position.z();
}

Vec3 VelocityLoop::velocitySetpoint(const DroneState& state, const ReferencePoint& ref) const {
  const Vec3 err = ref.position - state.position;
  const double cap_xy = capXY(ref), cap_z = capZ(ref);
  Vec3 vel_sp = limitNormXY(Vec3(p_.pos_kp_xy * err.x(), p_.pos_kp_xy * err.y(), 0.0), cap_xy);
  vel_sp.z() = clamp(p_.pos_kp_z * heightError(state, ref) - p_.pos_kd_z * state.velocity.z() + s_.z_integral, -cap_z, cap_z);
  vel_sp += ref.velocity;
  vel_sp = limitNormXY(vel_sp, cap_xy);
  vel_sp.z() = clamp(vel_sp.z(), -cap_z, cap_z);
  return vel_sp;
}

void VelocityLoop::releaseHorizontal() {
  s_.integral = Vec3::Zero();
  s_.z_integral = 0.0;   // on the floor: the height integral starts again in the air
  s_.d_filtered = Vec3::Zero();
  s_.prev_accel_sp = Vec3::Zero();
  s_.has_prev_velocity = false;
}

// velocity setpoint (or the collision filter's replacement of it) -> velocity PID with drag feed-forward -> acceleration setpoint, limited by max tilt and a jerk limit
VelocityLoop::Output VelocityLoop::update(const DroneState& state, const ReferencePoint& ref, double dt,
                                          const Vec3* vel_override) {
  Output out;

  if (p_.pos_ki_z > 0.0 && dt > 0.0) {   // slow height integral, frozen during big height changes (climb, landing)
    const double ez = heightError(state, ref);
    if (std::fabs(ez) < p_.pos_i_window_z) s_.z_integral = clamp(s_.z_integral + p_.pos_ki_z * ez * dt, -p_.pos_i_max_z, p_.pos_i_max_z);
  }
  Vec3 vel_sp = velocitySetpoint(state, ref);
  if (vel_override) {   // the filter only removes or redirects speed; the same caps apply
    vel_sp = limitNormXY(*vel_override, capXY(ref));
    vel_sp.z() = clamp(vel_override->z(), -capZ(ref), capZ(ref));
  }
  // acceleration feed-forward of the reference; dropped while the collision filter has changed the velocity setpoint, or it
  // would keep pushing along the planned path against the brake
  const bool filtered = vel_override && (*vel_override - velocitySetpoint(state, ref)).head<2>().norm() > 1e-6;
  // accel_ff_gain: the real drone reaches only ~0.65-0.7 of a commanded tilt (4 Dec tilt response, 5 Dec ring 4-6 cm too wide)
  const double g = filtered ? 0.0 : p_.accel_ff_gain;
  double a_ff[2] = {g * ref.acceleration.x(), g * ref.acceleration.y()};
  out.vel_sp = vel_sp;
  if (std::hypot(vel_sp.x(), vel_sp.y()) >= p_.max_vel_xy * AT_LIMIT) out.limits |= LIMIT_VEL_XY;
  if (std::fabs(vel_sp.z()) >= p_.max_vel_z * AT_LIMIT) out.limits |= LIMIT_VEL_Z;

  // the reference's own tilt limit (the gentle return after a fault) does not hold back a brake of the filter or camera view
  const double tilt = ref.max_tilt_deg > 0.0 && !filtered ? std::min(p_.max_tilt_deg, ref.max_tilt_deg) : p_.max_tilt_deg;
  const double a_max = std::min(p_.max_accel_xy, GRAVITY * std::tan(tilt * M_PI / 180.0));
  const double ex = vel_sp.x() - state.velocity.x();
  const double ey = vel_sp.y() - state.velocity.y();

  // D on the measurement (no kick on setpoint steps), low-passed
  if (s_.has_prev_velocity && dt > 0.0 && p_.vel_kd_xy > 0.0) {
    const double alpha = dt / (dt + 1.0 / (2.0 * M_PI * std::max(p_.vel_d_lpf_hz, 1e-3)));
    for (int k = 0; k < 2; ++k) {
      const double raw = -(state.velocity[k] - s_.prev_velocity[k]) / dt;
      s_.d_filtered[k] += alpha * (raw - s_.d_filtered[k]);
    }
  }
  s_.prev_velocity = Vec3(state.velocity.x(), state.velocity.y(), 0.0);
  s_.has_prev_velocity = true;

  // feed-forward: the acceleration needed just to hold vel_sp against (linear) drag
  double ax = p_.vel_kp_xy * ex + s_.integral.x() + p_.vel_kd_xy * s_.d_filtered.x() + p_.drag_ff_xy * vel_sp.x() + a_ff[0];
  double ay = p_.vel_kp_xy * ey + s_.integral.y() + p_.vel_kd_xy * s_.d_filtered.y() + p_.drag_ff_xy * vel_sp.y() + a_ff[1];
  const bool saturated = std::hypot(ax, ay) > a_max;
  // conditional integration: do not wind up while saturated, unless it unwinds
  const double e[2] = {ex, ey};
  const double a[2] = {ax, ay};
  for (int k = 0; k < 2; ++k) {
    if (!saturated || e[k] * a[k] < 0.0)
      s_.integral[k] = clamp(s_.integral[k] + p_.vel_ki_xy * e[k] * dt, -p_.vel_i_max, p_.vel_i_max);
  }
  const Vec3 accel = limitNormXY(Vec3(ax, ay, 0.0), a_max);
  if (saturated) out.limits |= LIMIT_ACCEL;

  // jerk limit
  const double step = p_.max_accel_slew * dt;
  const Vec3 wanted(accel.x() - s_.prev_accel_sp.x(), accel.y() - s_.prev_accel_sp.y(), 0.0);
  if (wanted.norm() > step) out.limits |= LIMIT_JERK;
  const Vec3 delta = limitNormXY(wanted, step);
  s_.prev_accel_sp = Vec3(s_.prev_accel_sp.x() + delta.x(), s_.prev_accel_sp.y() + delta.y(), 0.0);
  out.accel_sp = s_.prev_accel_sp;
  return out;
}

}  // namespace magis_swarm_control
