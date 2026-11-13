#pragma once
// Circular wave: drones standing on a ring turn around its centre (rigid rotation, counter-clockwise) AND bob
// up and down while they turn. The two parts run together.
// Pure mathematics, no ROS, no feedback: the low level closes the loop.
//
//   x, y: p_d(t) = c + r_d (cos(theta_d + phi(t)), sin(theta_d + phi(t)))   r_d, theta_d = the drone's own start
//         radius and angle about the fitted centre c (no step at the start)
//   phi(t) = 2 pi laps s(t / lap_time), s = minimum jerk: the drones start from rest and stop on their start points
//   z:    z_j(t) = z_j0 + a(t) sin(2 pi t / period - j phase_step)   (exactly the LinearWave, composed here)
//
// j is the drone index in angle order. STOP: the amplitude ramps down (LinearWave) and the rotation FINISHES THE
// CURRENT LAP with a smooth slow-down (a quintic that never reverses), ending on the start points.
// DONE when the rotation has finished AND the vertical wave is DONE.
#include <string>
#include <vector>

#include "magis_swarm_control/high_level_controller/wave/linear_wave.hpp"
#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

class CircularWave {
 public:
  explicit CircularWave(const WaveParams& p);

  struct CheckResult {
    bool ok = false;
    std::string reason;
    std::vector<DroneId> order;   // drones sorted by start angle (counter-clockwise)
    double max_deviation = 0.0;   // m, largest | |p - c| - r |
    Vec3 centre = Vec3::Zero();   // m, z of the mean height
    double radius = 0.0;          // m
  };

  // Least-squares (Kasa) circle fit in xy of the measured positions. Fails with a reason starting
  // "not in the expected formation" when fewer than 3 drones, when the points are not spread around the
  // centre (collinear), or when one is farther than wave.circle_tol from the fitted radius.
  CheckResult check(const std::vector<DroneId>& drones, const SwarmSnapshot& snap) const;

  // Text when the combined PEAK speed would exceed wave.max_speed, "" when fine:
  //   sqrt((PEAK_SPEED r 2 pi laps / lap_time)^2 + (2 pi A / period)^2) > max_speed.
  static std::string startRefusal(const WaveParams& p, double radius);
  std::string startRefusal() const;   // with the radius found by start() (0 before)

  void start(const std::vector<DroneId>& order, const SwarmSnapshot& snap, double now);   // phase RUNNING
  void stop(double now);   // STOP: amplitude ramps down, the lap is finished smoothly; phase STOPPING
  void step(double now);   // -> DONE when the rotation and the vertical wave are both done

  WavePhase phase() const { return phase_; }
  ReferencePoint reference(DroneId d, double now) const;
  const std::vector<Vec3>& startPoints() const { return wave_.startPoints(); }
  const std::vector<DroneId>& order() const { return wave_.order(); }

 private:
  struct Fit { bool ok; Vec3 centre; double radius; std::vector<double> dist; std::vector<double> angle; std::string reason; };
  static Fit fitCircle(const std::vector<Vec3>& points);

  struct Stop {   // quintic slow-down of the rotation angle phi
    double t0 = 0.0, T = 0.0, phi0 = 0.0, omega0 = 0.0, alpha0 = 0.0, phi_end = 0.0;
    double c[6] = {0, 0, 0, 0, 0, 0};
  };
  void rotation(double now, double& phi, double& omega) const;   // phi(t) and its derivative
  bool rotationDone(double now) const;
  bool planStop(double now);   // builds stop_; false when the rotation cannot be slowed down within the lap

  WaveParams p_;
  LinearWave wave_;   // the vertical sine, amplitude ramps and STOP
  WavePhase phase_ = WavePhase::IDLE;
  Vec3 centre_ = Vec3::Zero();
  double radius_ = 0.0;
  std::vector<double> r_, theta_;   // per drone, same order as wave_.order()
  double t0_ = 0.0;
  bool stopping_ = false;
  Stop stop_;
};

}  // namespace magis_swarm_control
