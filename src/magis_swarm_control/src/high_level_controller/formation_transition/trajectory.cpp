#include "magis_swarm_control/high_level_controller/formation_transition/trajectory.hpp"

#include <algorithm>
#include <cmath>

#include "magis_swarm_control/utils/math_utils.hpp"

namespace magis_swarm_control {

namespace {
constexpr double MIN_PATH_LENGTH = 1e-6;   // m, shorter paths do not move
constexpr double T_EMPTY = 1e-3;           // s, T of a group with no real mover
}  // namespace

// smooth 0 to 1 curve with zero speed and acceleration at both ends; returns position s, speed ds and acceleration dds
MinJerkSample minJerk(double tau) {
  const double t = clamp(tau, 0.0, 1.0);
  return {t * t * t * (10.0 - 15.0 * t + 6.0 * t * t), 30.0 * t * t * (1.0 - t) * (1.0 - t),
          60.0 * t * (1.0 - t) * (1.0 - 2.0 * t)};
}

// time a move of length L needs at speed v and acceleration a, whichever limit is slower, at least T_MIN
double duration(double L, double v, double a) {
  if (L <= 0.0) return 0.0;
  return std::max({PEAK_SPEED * L / v, std::sqrt(PEAK_ACCEL * L / a), T_MIN});
}

// keeps the drones that really move (path longer than ~0) and sets one duration for all of them, the longest, so they arrive together
SynchronisedTransition::SynchronisedTransition(const MoveGroup& group, const TransitionParams& tp) : T_(T_EMPTY) {
  double longest = 0.0;
  for (size_t i = 0; i < group.movers.size() && i < group.paths.size(); ++i) {
    const double L = pathLength(group.paths[i]);
    if (L <= MIN_PATH_LENGTH) continue;   // holds
    movers_.push_back(group.movers[i]);
    paths_.push_back(group.paths[i]);
    length_.push_back(L);
    longest = std::max(longest, duration(L, tp.speed, tp.accel));
  }
  if (longest > 0.0) T_ = longest;
}

// position and velocity of one mover at progress tau (0 to 1); rate is the freeze slow-down factor
SynchronisedTransition::Sample SynchronisedTransition::sample(int mover_index, double tau, double rate) const {
  const MinJerkSample m = minJerk(tau);
  const double L = length_[mover_index];
  const Path& path = paths_[mover_index];
  Sample out;
  out.position = pointAt(path, m.s * L);
  out.velocity = (L * m.ds / T_ * rate) * directionAt(path, m.s * L);
  out.acceleration = (L * m.dds / (T_ * T_) * rate * rate) * directionAt(path, m.s * L);
  return out;
}

// last point of a mover's path
Vec3 SynchronisedTransition::endPoint(int mover_index) const { return paths_[mover_index].back(); }

// starts the progress counter of a move: tau 0, full speed
TransitionProgress makeProgress(const SynchronisedTransition& t, const TransitionParams& tp) {
  TransitionProgress p;
  p.T = t.T();
  p.ramp = tp.freeze_ramp;
  p.tau = 0.0;
  p.scale = 1.0;
  return p;
}

// moves the progress on by dt; when not going, the speed scale ramps to 0 over freeze_ramp (and back up when going again)
void advance(TransitionProgress& p, double dt, bool go) {
  const double target = go ? 1.0 : 0.0;
  const double delta = p.ramp > 0.0 ? dt / p.ramp : 1.0;
  p.scale += clamp(target - p.scale, -delta, delta);
  p.tau = std::min(1.0, p.tau + p.scale * dt / p.T);
}

// true when the move has reached its end (tau = 1)
bool finished(const TransitionProgress& p) { return p.tau >= 1.0; }

}  // namespace magis_swarm_control
