#pragma once
// Everything computed for a formation change: the start spread (stage SPREAD, before the plan), shape slots, who goes where
// (Hungarian + Murty), safe paths (L1 straight -> L2 altitude layers -> L3 parking -> L4 refuse) and the move groups. Plain C++ + Eigen.
// Shapes are circle and line only. Pure function: run it on a worker thread, it never blocks the tick.
#include <string>
#include <vector>

#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

// Slots of the shape for req.num_drones drones: circle (radius = spacing / (2 sin(pi/n))) or line along x,
// rotated by req.theta and moved to req.centre (z = formation height). An unknown name gives an empty
// FormationSlots (shape == "" and no positions).
FormationSlots makeShape(const std::string& name, const FormationRequest& req);

// current_positions: same order as req.participants. On success: slots.positions are indexed by slot,
// assignment.drone_to_slot[i] is the slot of participants[i], every MoveGroup holds DroneIds
// (participants[i]) with one polyline per mover from its current position to its slot. Drones that need no
// move (path length <= 1e-6 m) are not movers. On refusal ok == false and reason says why.
FormationPlan planFormation(const FormationRequest& req, const std::vector<Vec3>& current_positions,
                            const PlannerParams& planner, const SafetyParams& safety);


// ---- start spread (stage SPREAD, run before planFormation)
// Start spread: before a formation is planned, drones that hover too close to each other for the planner
// (two starts closer than d_safe + ds) are pushed a few cm apart. Pure geometry, no ROS.
//
//   1. horizontal push apart: every too-close pair is pushed apart along the line between the two drones,
//      each drone half of the shortfall, repeated until no pair is too close (chains of three drones too).
//   2. fallback, when a drone would have to move more than spread_max_move or the push does not converge:
//      one drone of every remaining too-close pair goes up (or down if up is blocked) by the vertical
//      clearance of the planner (dz_safe + 2 e_z + ds + slack).
//   3. still impossible: ok = false and the reason names the pair.
struct SpreadResult {
  bool needed = false;            // at least one pair was too close
  bool ok = true;                 // targets keep every pair clear (false: refuse, see reason)
  bool vertical = false;          // the fallback (a vertical step) was used
  std::vector<Vec3> targets;      // same order as the input positions
  std::vector<bool> moved;        // the drone has to fly to its target
  double max_move = 0.0;          // m, the largest move of any drone
  int closest_a = -1, closest_b = -1;   // indices of the closest pair at the start
  double closest_margin = 0.0;    // m, its planner margin at the start (needs >= ds)
  int fail_a = -1, fail_b = -1;   // ok = false: the pair that cannot be separated
  std::string reason;             // why it is refused, or what was done
};

// positions: the hovering starts of the participants. margin rule = SeparationChecker::pairMargin.
SpreadResult computeStartSpread(const std::vector<Vec3>& positions, const PlannerParams& planner);

// true if every pair of points has a planner margin of at least planner.ds + extra
bool startsClear(const std::vector<Vec3>& positions, const PlannerParams& planner, double extra);

}  // namespace magis_swarm_control
