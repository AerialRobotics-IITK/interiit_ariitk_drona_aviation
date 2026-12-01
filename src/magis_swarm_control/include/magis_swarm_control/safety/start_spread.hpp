#pragma once
// Start spread: before a formation is planned, drones that hover too close to each other for the planner
// (two starts closer than d_safe + ds) are pushed a few cm apart. Pure geometry, no ROS.
//
//   1. horizontal push apart: every too-close pair is pushed apart along the line between the two drones,
//      each drone half of the shortfall, repeated until no pair is too close (chains of three drones too);
//      a drone that would leave the arena stays at the wall and its partner takes the rest of the push.
//   2. fallback, when a drone would have to move more than spread_max_move or the push does not converge:
//      one drone of every remaining too-close pair goes up (or down if up is blocked) by the vertical
//      clearance of the planner (dz_safe + 2 e_z + ds + slack).
//   3. still impossible: ok = false and the reason names the pair.
// With a camera view (view != nullptr and valid), every pushed target is also kept view_inside m (camera_view.field_width) inside the
// usable view, where the force field does not push it back: otherwise a drone at the edge is pushed out, the field pushes it back in,
// the starts never become clear and the plan is refused after spread_timeout anyway. The vertical step never takes a drone closer to
// the view edge than it already is (the view is smaller lower down).
#include <string>
#include <vector>

#include "magis_swarm_control/safety/camera_view.hpp"
#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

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
SpreadResult computeStartSpread(const std::vector<Vec3>& positions, const PlannerParams& planner,
                                const ArenaBounds& arena, const CameraView* view = nullptr, double view_inside = 0.0);

// true if every pair of points has a planner margin of at least planner.ds + extra
bool startsClear(const std::vector<Vec3>& positions, const PlannerParams& planner, double extra);

}  // namespace magis_swarm_control
