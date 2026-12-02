#include "magis_swarm_control/high_level_controller/formation_transition/formation_check.hpp"

#include <algorithm>

namespace magis_swarm_control {

// stores settle_tol
FormationChecker::FormationChecker(const MissionParams& mission)
    : settle_tol_(mission.settle_tol), settle_peak_tol_(mission.settle_peak_tol) {}

// forgets the time the drones first were all in tolerance
void FormationChecker::reset() {
  in_since_ = -1.0;
  history_.clear();
}

// distance of each drone to its target; in_tolerance is true only if all are within settle_tol, and in_tolerance_since is when that started
FormationCheck FormationChecker::check(const std::vector<DroneId>& drones, const std::vector<Vec3>& targets,
                                       const SwarmSnapshot& snap, double now) {
  FormationCheck result;
  bool all_in = !drones.empty();
  for (size_t i = 0; i < drones.size() && i < targets.size(); ++i) {
    const DroneId id = drones[i];
    if (id < 0 || id >= static_cast<int>(snap.drones.size())) {
      all_in = false;
      continue;
    }
    const double e = (targets[i] - snap.drones[id].position).norm();
    if (e > result.max_error || result.worst < 0) {
      result.max_error = e;
      result.worst = id;
    }
    if (e > settle_tol_) all_in = false;
  }
  if (all_in) {
    if (in_since_ < 0.0) in_since_ = now;
  } else {
    in_since_ = -1.0;
  }
  result.in_tolerance = all_in;
  result.in_tolerance_since = in_since_;
  return result;
}

FormationCheck FormationChecker::checkWindow(const std::vector<DroneId>& drones, const std::vector<Vec3>& targets,
                                             const SwarmSnapshot& snap, double now, double window) {
  FormationCheck result;
  bool settled = !drones.empty();
  for (size_t i = 0; i < drones.size() && i < targets.size(); ++i) {
    const DroneId id = drones[i];
    if (id < 0 || id >= static_cast<int>(snap.drones.size())) {
      settled = false;
      continue;
    }
    const double e = (targets[i] - snap.drones[id].position).norm();
    if (e > result.max_error || result.worst < 0) {
      result.max_error = e;
      result.worst = id;
    }
    auto& h = history_[id];
    h.emplace_back(now, e);
    while (!h.empty() && h.front().first < now - window) h.pop_front();
    // the history must reach back over (almost) the whole window: 2 % slack for the tick jitter
    if (h.front().first > now - 0.98 * window) {
      settled = false;
      continue;
    }
    double sum = 0.0, peak = 0.0;
    for (const auto& s : h) {
      sum += s.second;
      peak = std::max(peak, s.second);
    }
    const double mean = sum / static_cast<double>(h.size());
    result.worst_mean = std::max(result.worst_mean, mean);
    if (mean > settle_tol_ || peak > settle_peak_tol_) settled = false;
  }
  result.settled = settled;
  result.in_tolerance = settled;
  return result;
}

}  // namespace magis_swarm_control
