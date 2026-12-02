#pragma once
// Everything computed for a formation change: shape slots, who goes where (Hungarian + Murty), safe paths
// (L1 straight -> L2 altitude layers -> L3 parking -> L4 refuse) and the move groups. Plain C++ + Eigen.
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

}  // namespace magis_swarm_control
