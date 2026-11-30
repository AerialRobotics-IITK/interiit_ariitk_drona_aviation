#pragma once
// Geofence braking profile (horizontal plane only), made by the HIGH level every tick and enforced by the low level.
//
// Per wall there are four lines, measured outward from the arena edge E (swarm.arena_min / arena_max):
//   R  rest line  : the drone comes to rest here. R = E - rest_margin once the first hover is reached, and
//                   E + start_margin before that (take-off, the first formation), so a drone placed on the edge is not pushed.
//   O  stop line  : O = R + stop_distance. Between R and O the outward speed is limited to sqrt(2 a (O - x)): a constant
//                   deceleration a_brake (acceleration set point -a) that ends at rest exactly on O.
//   beyond O      : the drone is pulled back with the speed sqrt(2 a (x - R)) (capped at max_pull_speed): it accelerates
//                   inwards, then decelerates at a_brake and comes to rest on R.
//   F  fault line : F = R + fault_distance is the GEOFENCE fault (SafetyMonitor), the F1 response.
// Inside R nothing is limited, so there is no braking while the drone flies well inside the arena. Example 2 x 2 m after the first
// hover: R 0.9 m, O 1.0 m, F 1.2 m from the centre. The result (BoundaryLimit) is part of DesiredState; the velocity loop cuts its
// velocity set point to it and adds the matching acceleration. z is not touched.
// Plain C++ + Eigen, no ROS.
#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

class GeofenceLimit {
 public:
  GeofenceLimit(const GeofenceLimitParams& params, const ArenaBounds& arena) : p_(params), arena_(arena) {}

  // the profile of a drone at position p moving with velocity v; tight = the first hover has been reached
  BoundaryLimit profile(const Vec3& p, const Vec3& v, bool tight) const;
  // the point p with x and y moved inside the rest lines (z unchanged): where a held drone is allowed to rest
  Vec3 clampToRest(const Vec3& p, bool tight) const;
  // how far outside the arena edge the rest line is (m, negative = inside the arena)
  double restOffset(bool tight) const { return tight ? -p_.rest_margin : p_.start_margin; }
  // how far outside the arena edge the GEOFENCE fault line is (m)
  double faultOffset(bool tight) const { return restOffset(tight) + p_.fault_distance; }

 private:
  GeofenceLimitParams p_;
  ArenaBounds arena_;
};

}  // namespace magis_swarm_control
