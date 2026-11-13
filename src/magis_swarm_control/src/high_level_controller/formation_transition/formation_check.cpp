#include "magis_swarm_control/high_level_controller/formation_transition/formation_check.hpp"

namespace magis_swarm_control {

// stores settle_tol
FormationChecker::FormationChecker(const MissionParams& mission) : settle_tol_(mission.settle_tol) {}

// forgets the time the drones first were all in tolerance
void FormationChecker::reset() { in_since_ = -1.0; }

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

}  // namespace magis_swarm_control
