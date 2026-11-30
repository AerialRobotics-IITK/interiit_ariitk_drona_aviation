#pragma once
// Circular wave: drones standing on a ring turn around its centre (rigid rotation, counter-clockwise) AND bob
// up and down while they turn. The two parts run together.
// Pure mathematics, no ROS, no feedback: the low level closes the loop.
//
//   x, y: p_d(t) = c + r_d (cos(theta_d + phi(t)), sin(theta_d + phi(t)))   r_d, theta_d = the drone's own start
//         radius and angle about the fitted centre c (no step at the start)
//   phi(t), circle_mode rotate_once: 2 pi laps s(t / lap_time), s = minimum jerk: the drones start from rest and stop
//           on their start points
//   z, rotate_once: z_j(t) = z_j0 + a(t) sin(2 pi t / period - j phase_step)   (the LinearWave, composed here)
//
// circle_mode CONTINUOUS = the ring trajectory equations (N drones, i = j + 1, omega = ring_omega, A = ring_amplitude):
//   X_i(t) = Cx + R cos(phi(t) + theta0 + 2 pi / N (i-1))
//   Y_i(t) = Cy + R sin(phi(t) + theta0 + 2 pi / N (i-1))
//   Z_i(t) = z_i0 + A s(t) sin((N/2) phi(t) - phz (i-1))           phz = z_phase_step (pi)
//   phi(t): speed 0 -> omega over ramp_time (min jerk), CONSTANT omega, -> 0 over ramp_time, exactly ring_laps laps
//           (ring_profile.hpp); at the constant speed phi = omega t + const, so (N/2) phi = omega_z t + const with
//           omega_z = (N/2) omega: the equations as written (times k with the command WAVE k, WaveParams::z_omega_k, default 1). The ramps avoid a velocity step at the start and the end.
//   s(t) = omega(t) / omega: the amplitude rises and falls with the ring speed (1 at the constant speed), so z and its
//           velocity start and end at z_i0 and 0 for every phz
//   R, C: the fitted circle of the formation; theta0: the formation's own orientation (the equations use 0; taking the
//         measured one avoids turning the whole ring at the start); z_i0: each drone's start height (the equations' z0)
//   The drones must be EVENLY spaced (2 pi / N) within circle_tol of these start points, otherwise check() refuses.
//
// j is the drone index in angle order (counter-clockwise). STOP: the amplitude ramps down (LinearWave) and the rotation FINISHES THE
// CURRENT LAP with a smooth slow-down (a quintic that never reverses), ending on the start points.
// DONE when the rotation has finished AND the vertical wave is DONE.
#include <algorithm>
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

  // Text when the wave may not start, "" when fine (n = drones in the wave):
  //   rotate_once: sqrt((PEAK_SPEED r 2 pi laps / lap_time)^2 + (2 pi A / period)^2) > max_speed
  //   continuous:  R > ring_max_radius, A > ring_max_amplitude, R omega > max_speed_xy, A k (N/2) omega > max_speed_z,
  //                ring acceleration > 1 m/s^2, or fewer than ramp_time seconds of turning
  static std::string startRefusal(const WaveParams& p, double radius, int n);

  void start(const std::vector<DroneId>& order, const SwarmSnapshot& snap, double now);   // phase RUNNING
  void stop(double now);   // STOP: amplitude ramps down, the lap is finished smoothly; phase STOPPING
  void step(double now);   // -> DONE when the rotation and the vertical wave are both done

  WavePhase phase() const { return phase_; }
  ReferencePoint reference(DroneId d, double now) const;
  const std::vector<Vec3>& startPoints() const { return wave_.startPoints(); }
  const std::vector<DroneId>& order() const { return wave_.order(); }
  double duration() const { return std::max(rotationDuration(), wave_.duration()); }   // s, the whole wave (no STOP)

 private:
  struct Fit { bool ok; Vec3 centre; double radius; std::vector<double> dist; std::vector<double> angle; std::string reason; };
  static Fit fitCircle(const std::vector<Vec3>& points);
  // continuous: theta0 that puts the evenly spaced angles theta0 + 2 pi j / N closest to the measured ones (in ring order)
  static double evenOffset(const std::vector<double>& angles_in_order);

  struct Stop {   // quintic slow-down of the rotation angle phi
    double t0 = 0.0, T = 0.0, phi0 = 0.0, omega0 = 0.0, alpha0 = 0.0, phi_end = 0.0;
    double c[6] = {0, 0, 0, 0, 0, 0};
  };
  void rotation(double now, double& phi, double& omega) const;   // phi(t) and its derivative
  void rotation(double now, double& phi, double& omega, double& alpha) const;   // ... and its second derivative
  double rotationDuration() const;   // s the ring turns (no STOP)
  bool rotationDone(double now) const;
  bool planStop(double now);   // builds stop_; false when the rotation cannot be slowed down within the lap

  WaveParams p_;
  LinearWave wave_;   // the vertical sine, amplitude ramps and STOP
  bool continuous_ = false;   // circle_mode continuous
  WavePhase phase_ = WavePhase::IDLE;
  Vec3 centre_ = Vec3::Zero();
  double radius_ = 0.0;
  std::vector<double> r_, theta_;   // per drone, same order as wave_.order() (continuous: R and theta0 + 2 pi j / N)
  double t0_ = 0.0;
  bool stopping_ = false;
  Stop stop_;
};

}  // namespace magis_swarm_control
