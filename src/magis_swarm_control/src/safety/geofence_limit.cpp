#include "magis_swarm_control/safety/geofence_limit.hpp"

#include <algorithm>
#include <cmath>

namespace magis_swarm_control {

namespace {
constexpr double RESTORE_RATE = 1.0;   // 1/s, push-back speed per metre closer than stop_margin
constexpr double RESTORE_MAX = 0.30;   // m/s, largest push-back speed
}  // namespace

Vec3 GeofenceLimit::limit(const Vec3& p, const Vec3& v, bool* limited, double* depth_out) const {
  Vec3 out = v;
  bool any = false;
  double nearest = 1e9;
  for (int axis = 0; axis < 2; ++axis) {
    for (int side = 0; side < 2; ++side) {   // side 0: lower wall, 1: upper wall
      const double sign = side == 0 ? -1.0 : 1.0;                       // outward direction along the axis
      const double wall = side == 0 ? arena_.min[axis] : arena_.max[axis];
      const double d = sign * (wall - p[axis]);                         // distance to the wall, positive inside
      nearest = std::min(nearest, d);
      const double u = sign * out[axis];                                // outward speed
      if (u <= 0.0 && d >= p_.stop_margin) continue;
      double u_max;
      if (d >= p_.stop_margin) {
        const double aL = p_.a_brake * p_.lag;
        u_max = -aL + std::sqrt(aL * aL + 2.0 * p_.a_brake * (d - p_.stop_margin));
      } else {
        u_max = -std::min(RESTORE_MAX, RESTORE_RATE * (p_.stop_margin - d));
      }
      if (u > u_max) {
        out[axis] = sign * u_max;
        any = true;
      }
    }
  }
  if (limited) *limited = any;
  if (depth_out) *depth_out = nearest;
  return out;
}

}  // namespace magis_swarm_control
