#pragma once
// Desired vs actual position: are the drones where the formation says they should be? No ROS.
#include <deque>
#include <map>
#include <utility>
#include <vector>

#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

class FormationChecker {
 public:
  explicit FormationChecker(const MissionParams& mission);   // uses settle_tol, settle_peak_tol

  void reset();   // forget when the formation entered the tolerance

  // drones[i] is compared with targets[i]. in_tolerance: every drone within settle_tol of its target.
  // in_tolerance_since: time since which this has been true (-1 while out of tolerance).
  FormationCheck check(const std::vector<DroneId>& drones, const std::vector<Vec3>& targets,
                       const SwarmSnapshot& snap, double now);

  // the hold check of SETTLE and HOLD: settled when, over the last `window` seconds, every drone's MEAN distance to its target is
  // within settle_tol and no single sample is farther than settle_peak_tol. A drone that bobs a few cm around its slot (never `window`
  // s in a row inside settle_tol) passes; one that is offset, or swings out by more than settle_peak_tol, does not. The history
  // must cover the whole window (it starts again after reset()). Also fills max_error / worst of this tick and worst_mean.
  FormationCheck checkWindow(const std::vector<DroneId>& drones, const std::vector<Vec3>& targets, const SwarmSnapshot& snap,
                             double now, double window);

 private:
  double settle_tol_;
  double settle_peak_tol_;
  double in_since_ = -1.0;
  std::map<DroneId, std::deque<std::pair<double, double>>> history_;   // per drone: (time, error) of the last window
};

}  // namespace magis_swarm_control
