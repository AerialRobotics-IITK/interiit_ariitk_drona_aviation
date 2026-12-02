#include "magis_swarm_control/high_level_controller/wave/ring_profile.hpp"

#include "magis_swarm_control/high_level_controller/formation_transition/trajectory.hpp"

namespace magis_swarm_control {

namespace {
// integral of the min-jerk curve s from 0 to tau (0..1): the angle covered while speeding up, in units of w * ramp
double minJerkArea(double tau) {
  const double t4 = tau * tau * tau * tau;
  return t4 * (2.5 - 3.0 * tau + tau * tau);
}
}  // namespace

double constantSpeedRingDuration(double w, double ramp, double turn) { return w > 0.0 ? turn / w + ramp : 0.0; }

// speed up, constant, slow down (the law SoloCircle has used since it was written)
RingAngle constantSpeedRing(double t, double w, double ramp, double turn) {
  RingAngle r;
  if (w <= 0.0 || turn <= 0.0) return r;
  const double constant_end = turn / w;   // the slow-down starts here
  if (t <= 0.0) return r;
  if (t >= constant_end + ramp) {
    r.phi = turn;
    return r;
  }
  if (t < ramp && t < constant_end) {
    const MinJerkSample m = minJerk(t / ramp);
    r.phi = w * ramp * minJerkArea(t / ramp);
    r.omega = w * m.s;
    r.alpha = w * m.ds / ramp;
  } else if (t < constant_end) {
    r.phi = w * (t - 0.5 * ramp);
    r.omega = w;
  } else {
    const double u = t - constant_end;
    const MinJerkSample m = minJerk(u / ramp);
    r.phi = w * (constant_end - 0.5 * ramp) + w * (u - ramp * minJerkArea(u / ramp));
    r.omega = w * (1.0 - m.s);
    r.alpha = -w * m.ds / ramp;
  }
  return r;
}

}  // namespace magis_swarm_control
