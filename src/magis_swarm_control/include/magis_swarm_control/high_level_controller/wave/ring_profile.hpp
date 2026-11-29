#pragma once
// Constant-speed ring rotation, shared by the solo circle (WAVE circle) and the continuous circular wave.
// Pure mathematics, no ROS.
//
//   turning speed: 0 -> w over `ramp` s (min-jerk), CONSTANT w, w -> 0 over `ramp` s (min-jerk)
//   total angle turned = `turn` (rad, > 0) exactly, in turn / w + ramp seconds
//
// Each min-jerk ramp turns w * ramp / 2, so the constant part lasts turn / w - ramp. turn / w must be at least
// `ramp` (the callers check it); otherwise the slow-down starts before the speed-up has finished.

namespace magis_swarm_control {

struct RingAngle {
  double phi = 0.0;     // rad, angle turned since the start
  double omega = 0.0;   // rad/s
  double alpha = 0.0;   // rad/s^2
};

RingAngle constantSpeedRing(double t, double w, double ramp, double turn);   // t: s since the start
double constantSpeedRingDuration(double w, double ramp, double turn);        // turn / w + ramp

}  // namespace magis_swarm_control
