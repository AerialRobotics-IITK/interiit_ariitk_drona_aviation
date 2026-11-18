#include "magis_swarm_control/safety/separation_checker.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "magis_swarm_control/utils/math_utils.hpp"

namespace magis_swarm_control {

// stores the safety and planner settings
SeparationChecker::SeparationChecker(const SafetyParams& safety, const PlannerParams& planner)
    : safety_(safety), planner_(planner) {}

// free gap between two points: positive if they are apart horizontally by more than rh or vertically by more than rv
double SeparationChecker::margin(const Vec3& a, const Vec3& b, double rh, double rv) {
  const double horizontal = std::hypot(a.x() - b.x(), a.y() - b.y());
  return std::max(horizontal - rh, std::fabs(a.z() - b.z()) - rv);
}

// the one clearance rule shared by the planner and the run time checks (horizontal drone_diameter + min_gap, vertical dz_safe + 2 e_z)
double SeparationChecker::pairMargin(const Vec3& a, const Vec3& b, const PlannerParams& planner) {
  return margin(a, b, planner.drone_diameter + planner.min_gap, planner.dz_safe + 2.0 * planner.e_z);
}

namespace {

// smallest gap between a path and a standing point, sampled every ds
// Smallest margin between a polyline and a standing point, sampled every ds.
double pathPointMargin(const Path& path, const Vec3& q, double rh, double rv, double ds) {
  const double length = pathLength(path);
  const int n = std::max(1, static_cast<int>(std::ceil(length / ds)));
  double best = std::numeric_limits<double>::infinity();
  for (int k = 0; k <= n; ++k)
    best = std::min(best, SeparationChecker::margin(pointAt(path, length * k / n), q, rh, rv));
  return best;
}

// true if the drone is a mover of this move group
bool isMover(const MoveGroup& group, DroneId id) {
  return std::find(group.movers.begin(), group.movers.end(), id) != group.movers.end();
}

}  // namespace

// before a move: every mover's path against every drone that is not moving; clear is false if any gap is below 0
PrecheckResult SeparationChecker::precheck(const MoveGroup& group, const SwarmSnapshot& snap) const {
  PrecheckResult result;
  result.min_margin = std::numeric_limits<double>::infinity();
  const double rh = planner_.drone_diameter + planner_.min_gap;
  for (size_t k = 0; k < group.movers.size() && k < group.paths.size(); ++k) {
    for (const DroneState& other : snap.drones) {
      if (other.stamp < 0.0 || isMover(group, other.id)) continue;
      const double m = pathPointMargin(group.paths[k], other.position, rh, safety_.dz_layer, planner_.ds);
      result.min_margin = std::min(result.min_margin, m);
      if (m < 0.0) {
        result.clear = false;
        result.blocking.emplace_back(group.movers[k], other.id);
      }
    }
  }
  if (!std::isfinite(result.min_margin)) result.min_margin = 99.0;   // nobody to collide with
  return result;
}

// every tick of a move: freeze if two drones are closer than d_stop horizontally and dz_layer vertically (TOO_CLOSE), a mover is farther than tol_path from its path (OFF_PATH), or farther than max_lead from its reference (LAGGING)
FreezeDecision SeparationChecker::freezeDecision(const MoveGroup& group,
                                                 const std::vector<Vec3>& reference_positions,
                                                 const SwarmSnapshot& snap) const {
  FreezeDecision decision;
  // 1. live pair gaps (every pair with at least one mover)
  for (size_t i = 0; i < snap.drones.size(); ++i) {
    for (size_t j = i + 1; j < snap.drones.size(); ++j) {
      const DroneState& a = snap.drones[i];
      const DroneState& b = snap.drones[j];
      if (a.stamp < 0.0 || b.stamp < 0.0) continue;
      if (!isMover(group, a.id) && !isMover(group, b.id)) continue;
      const double horizontal = std::hypot(a.position.x() - b.position.x(), a.position.y() - b.position.y());
      if (safety_.too_close_enabled && horizontal < safety_.d_stop && std::fabs(a.position.z() - b.position.z()) < safety_.dz_layer) {
        decision.freeze = true;
        decision.reason = FaultCode::TOO_CLOSE;
        decision.a = a.id;
        decision.b = b.id;
        decision.value = horizontal;
        return decision;
      }
    }
  }
  // 2. each mover: off its path, or behind its reference
  for (size_t k = 0; k < group.movers.size() && k < group.paths.size(); ++k) {
    const DroneId id = group.movers[k];
    if (id < 0 || id >= static_cast<int>(snap.drones.size())) continue;
    const Vec3& position = snap.drones[id].position;
    const double off = distToPath(group.paths[k], position);
    if (safety_.off_path_enabled && off > safety_.tol_path) {
      decision.freeze = true;
      decision.reason = FaultCode::OFF_PATH;
      decision.a = id;
      decision.value = off;
      return decision;
    }
    if (k < reference_positions.size()) {
      const double lag = (position - reference_positions[k]).norm();
      if (safety_.lagging_enabled && lag > safety_.max_lead) {
        decision.freeze = true;
        decision.reason = FaultCode::LAGGING;
        decision.a = id;
        decision.value = lag;
        return decision;
      }
    }
  }
  return decision;
}

}  // namespace magis_swarm_control
