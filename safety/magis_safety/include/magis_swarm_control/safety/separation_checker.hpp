#pragma once
// Drone-to-drone safety: the vertical-cylinder margin model (one copy), the pre-check of a move group and
// the per-tick freeze decision. Plain C++ + Eigen, no ROS.
#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

class SeparationChecker {
 public:
  SeparationChecker(const SafetyParams& safety, const PlannerParams& planner);

  // Vertical-cylinder model: two points conflict when they are closer than rh horizontally AND closer than
  // rv vertically.  margin = max(horizontal_gap - rh, vertical_gap - rv); > 0 means separated.
  static double margin(const Vec3& a, const Vec3& b, double rh, double rv);

  // The planner's margin: rh = drone_diameter + min_gap (prop tip to prop tip plus the required body gap),
  // rv = dz_safe + 2 e_z. THE ONLY copy; planning.cpp calls it for every clearance.
  static double pairMargin(const Vec3& a, const Vec3& b, const PlannerParams& planner);

  // Movers' paths vs the REAL positions of every drone that is not a mover of this group.
  // Uses rh = drone_diameter + min_gap and rv = SafetyParams::dz_layer (the run-time vertical separation).
  PrecheckResult precheck(const MoveGroup& group, const SwarmSnapshot& snap) const;

  // Every tick during a group: TOO_CLOSE (live pair gap < d_stop at similar height), OFF_PATH (a mover is
  // farther than tol_path from its path) or LAGGING (a mover is more than max_lead behind its reference).
  // reference_positions: the current reference of each mover, same order as group.movers.
  FreezeDecision freezeDecision(const MoveGroup& group, const std::vector<Vec3>& reference_positions,
                                const SwarmSnapshot& snap) const;

 private:
  SafetyParams safety_;
  PlannerParams planner_;
};

}  // namespace magis_swarm_control
