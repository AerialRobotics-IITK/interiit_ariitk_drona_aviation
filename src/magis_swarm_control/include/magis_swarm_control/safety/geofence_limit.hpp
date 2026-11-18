#pragma once
// Geofence speed limit (horizontal plane only). The geofence fault fires when a drone is outside the arena (swarm.arena_min / arena_max);
// this keeps it from getting there: near a wall the velocity setpoint component pointing OUT through that wall is limited so the drone
// can always stop (deceleration a_brake, lag of the velocity loop) before it is closer than stop_margin to the wall. A drone already
// closer than stop_margin is pushed back in gently. Each of the four walls is handled on its own; z is not touched.
// Plain C++ + Eigen, no ROS.
#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

class GeofenceLimit {
 public:
  GeofenceLimit(const GeofenceLimitParams& params, const ArenaBounds& arena) : p_(params), arena_(arena) {}

  // the velocity with its outward xy component limited at every wall; limited is set when it was changed,
  // depth_out is the distance to the nearest wall (m, negative outside)
  Vec3 limit(const Vec3& p, const Vec3& v, bool* limited = nullptr, double* depth_out = nullptr) const;

 private:
  GeofenceLimitParams p_;
  ArenaBounds arena_;
};

}  // namespace magis_swarm_control
