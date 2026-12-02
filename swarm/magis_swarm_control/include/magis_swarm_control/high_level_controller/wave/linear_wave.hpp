#pragma once
// Linear wave: drones standing on a line bob up and down, the wave travelling along the line.
// Purely mathematical (no ROS, no feedback): it gives a reference per drone, the low level closes the loop.
//
//   z_j(t) = z_j0 + a(t) * sin(2 pi t / period - j * phase_step),   x, y fixed at the start point
//
// a(t) rises 0 -> A over ramp_time (min-jerk), holds A for `cycles` periods, falls A -> 0 over ramp_time,
// so the drones end exactly at their start heights. STOP starts the fall at once from the current amplitude.
#include <string>
#include <vector>

#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

class LinearWave {
 public:
  explicit LinearWave(const WaveParams& p);

  struct CheckResult {
    bool ok = false;
    std::string reason;
    std::vector<DroneId> order;     // drones ordered along the line (index j = position in this vector)
    double max_deviation = 0.0;     // m, largest distance of a drone from the fitted line
  };

  // Fit a horizontal line (xy best fit, z = mean) through the measured positions; every drone must be within
  // wave.line_tol. Order = ascending projection on the line direction, the direction pointing to +x (then +y).
  CheckResult check(const std::vector<DroneId>& drones, const SwarmSnapshot& snap) const;

  std::string startRefusal() const;   // "" or a reason when 2 pi A / period > max_speed

  // time at full amplitude between the two ramps; default cycles * period. The continuous circular wave sets it so
  // the bobbing lasts exactly as long as the ring turns (any length, not whole cycles). Call before start().
  void setHoldTime(double seconds) { hold_time_ = seconds > 0.0 ? seconds : 0.0; }
  double duration() const { return 2.0 * p_.ramp_time + hold_time_; }

  void start(const std::vector<DroneId>& order, const SwarmSnapshot& snap, double now);  // start points = measured, RUNNING
  void stop(double now);   // amplitude falls to 0 over ramp_time from its current value; phase STOPPING
  void step(double now);   // RUNNING -> DONE after ramp-up + cycles * period + ramp-down; STOPPING -> DONE at amplitude 0

  WavePhase phase() const { return phase_; }
  ReferencePoint reference(DroneId d, double now) const;   // yaw is left 0 (the manager sets it)

  const std::vector<Vec3>& startPoints() const { return start_points_; }
  const std::vector<DroneId>& order() const { return order_; }

 private:
  void amplitude(double now, double& a, double& da) const;   // amplitude and its time derivative

  WaveParams p_;
  double hold_time_;                 // s at full amplitude (cycles * period unless setHoldTime)
  WavePhase phase_ = WavePhase::IDLE;
  std::vector<DroneId> order_;
  std::vector<Vec3> start_points_;   // same order as order_
  double t0_ = 0.0;                  // start time
  bool stopping_ = false;
  double stop_time_ = 0.0;           // clock value at STOP
  double stop_amplitude_ = 0.0;      // amplitude at STOP
};

}  // namespace magis_swarm_control
