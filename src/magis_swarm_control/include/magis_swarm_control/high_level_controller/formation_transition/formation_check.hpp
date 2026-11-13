#pragma once
// Desired vs actual position: are the drones where the formation says they should be? No ROS.
#include <vector>

#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

class FormationChecker {
 public:
  explicit FormationChecker(const MissionParams& mission);   // uses settle_tol

  void reset();   // forget when the formation entered the tolerance

  // drones[i] is compared with targets[i]. in_tolerance: every drone within settle_tol of its target.
  // in_tolerance_since: time since which this has been true (-1 while out of tolerance).
  FormationCheck check(const std::vector<DroneId>& drones, const std::vector<Vec3>& targets,
                       const SwarmSnapshot& snap, double now);

 private:
  double settle_tol_;
  double in_since_ = -1.0;
};

}  // namespace magis_swarm_control
