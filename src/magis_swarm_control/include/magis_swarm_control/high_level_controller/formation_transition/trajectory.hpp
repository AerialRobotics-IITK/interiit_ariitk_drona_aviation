#pragma once
// Smooth time-parametrised motion along planned paths (port of trajectory.py). No ROS.
//
// Every move group shares one normalised time tau in [0, 1] and a minimum-jerk profile
// s(tau) = 10 tau^3 - 15 tau^4 + 6 tau^5. All movers of a group start and finish together.
//   peak speed = 1.875 L / T, peak accel = 5.7735 L / T^2.
// Also used by the waves (amplitude ramps).
#include <vector>

#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

struct MinJerkSample {
  double s;     // 0..1
  double ds;    // ds/dtau
  double dds;   // d2s/dtau2
};

// Constants of the min-jerk law (mathematics, not tuning): peak speed / accel factors and the shortest
// duration of any move (T_MIN, s).
inline constexpr double PEAK_SPEED = 1.875;
inline constexpr double PEAK_ACCEL = 5.773502691896258;  // 10 / sqrt(3)
inline constexpr double T_MIN = 1.0;

MinJerkSample minJerk(double tau);                        // tau clamped to [0, 1]
double duration(double L, double v, double a);            // 0 if L <= 0, else max(1.875 L/v, sqrt(5.7735 L/a), T_MIN)

class SynchronisedTransition {
 public:
  struct Sample {
    Vec3 position;   // m,   pointAt(path, s L)
    Vec3 velocity;   // m/s, (L ds / T * rate) * directionAt(path, s L)
    Vec3 acceleration;   // m/s^2, (L dds / T^2 * rate^2) * directionAt(path, s L)
  };

  // Movers whose path is <= 1e-6 m long are dropped (they hold). T = longest duration of the real movers.
  SynchronisedTransition(const MoveGroup& group, const TransitionParams& tp);

  double T() const { return T_; }
  const std::vector<DroneId>& movers() const { return movers_; }   // only the real movers
  Sample sample(int mover_index, double tau, double rate) const;
  Vec3 endPoint(int mover_index) const;
  double length(int mover_index) const { return length_[mover_index]; }   // m, path length
  const Path& path(int mover_index) const { return paths_[mover_index]; }

 private:
  std::vector<DroneId> movers_;
  std::vector<Path> paths_;
  std::vector<double> length_;
  double T_;
};

TransitionProgress makeProgress(const SynchronisedTransition& t, const TransitionParams& tp);
void advance(TransitionProgress& p, double dt, bool go);   // scale -> 1 (go) / 0 by dt/ramp; tau += scale dt / T
bool finished(const TransitionProgress& p);                // tau >= 1

}  // namespace magis_swarm_control
