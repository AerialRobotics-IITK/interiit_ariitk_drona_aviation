#pragma once
// Solo circle (WAVE circle): ONE drone flies a horizontal circle, height and yaw fixed. No formation is needed.
// Pure mathematics, no ROS, no feedback: the low level closes the loop.
//
//   p_d(t) = c + r (cos(theta0 + phi(t)), sin(theta0 + phi(t))),   z = the start height, counter-clockwise
//   turning speed: 0 -> w over ramp_time (min-jerk), CONSTANT w = 2 pi / lap_time, w -> 0 over ramp_time
//   whole wave: laps * lap_time + ramp_time, it ends exactly on the start point
//
// The constant part is the one to judge tracking on. STOP: the lap that can still be finished is the last one (the
// reference before the slow-down does not change, so nothing jumps).
#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

class SoloCircle {
 public:
  // centre of the circle for a drone at `start`: one radius away toward `room_centre` (xy); when the drone is already
  // there, one radius toward -x. z = the start height.
  static Vec3 centreFor(const Vec3& start, const Vec3& room_centre, double radius);

  // laps * lap_time must be at least ramp_time (the caller checks it)
  void start(DroneId drone, const Vec3& start, const Vec3& centre, double lap_time, int laps, double ramp_time, double now);
  void stop(double now);   // finishes the current lap (the next one when it is too late to slow down); phase STOPPING
  void step(double now);   // -> DONE after duration()

  WavePhase phase() const { return phase_; }
  ReferencePoint reference(DroneId d, double now) const;   // yaw is left 0 (the manager sets it)
  double duration() const { return laps_ * lap_time_ + ramp_; }
  int laps() const { return laps_; }

 private:
  void angle(double t, double& phi, double& omega) const;   // phi(t) and its derivative, t since the start

  WavePhase phase_ = WavePhase::IDLE;
  DroneId drone_ = -1;
  Vec3 start_ = Vec3::Zero();
  Vec3 centre_ = Vec3::Zero();
  double radius_ = 0.0, theta0_ = 0.0, lap_time_ = 1.0, ramp_ = 1.0, t0_ = 0.0;
  int laps_ = 0;
};

}  // namespace magis_swarm_control
