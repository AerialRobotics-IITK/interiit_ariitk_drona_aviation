#include "magis_swarm_control/safety/geofence_limit.hpp"

#include <algorithm>
#include <cmath>

namespace magis_swarm_control {

namespace {
constexpr double AT_REST = 1e-3;   // m, closer than this to the rest line counts as on it
constexpr double AT_STOP = 1e-9;   // m, rounding allowance when a position sits exactly on the stop line
}  // namespace

BoundaryLimit GeofenceLimit::profile(const Vec3& p, const Vec3& v, bool tight) const {
  BoundaryLimit b;
  const double off = restOffset(tight);
  const double a = p_.a_brake;
  const double S = p_.stop_distance;
  for (int axis = 0; axis < 2; ++axis) {
    for (int side = 0; side < 2; ++side) {   // side 0: lower wall, 1: upper wall
      const double sign = side == 0 ? -1.0 : 1.0;                                  // outward direction along this axis
      const double rest = side == 0 ? arena_.min[axis] - off : arena_.max[axis] + off;   // rest line R
      const double q = sign * (p[axis] - rest);                                   // distance beyond R, negative inside
      b.depth = std::min(b.depth, -q);
      if (q <= AT_REST) continue;                                                  // inside the rest line: no limit
      b.active = true;
      double out_max;           // largest allowed OUTWARD velocity component (negative = must move inwards)
      double out_min;           // smallest allowed outward velocity component
      double a_out;             // acceleration set point along the outward direction when the limit binds
      if (q < S - AT_STOP) {   // braking zone: decelerate at a, at rest on O
        out_max = std::sqrt(2.0 * a * (S - q));
        out_min = -1e9;
        a_out = -a;
      } else {                  // beyond the stop line: pull back, at rest on R
        b.reached = true;
        const double inward = std::min(p_.max_pull_speed, std::sqrt(2.0 * a * q));
        out_max = out_min = -inward;
        // below the profile speed: speed up inwards; above it: slow the inward motion down
        a_out = sign * v[axis] > -inward ? -a : a;
      }
      if (side == 1) {          // outward = +axis
        b.v_hi[axis] = std::min(b.v_hi[axis], out_max);
        b.a_hi[axis] = a_out;
        if (out_min > -1e8) { b.v_lo[axis] = std::max(b.v_lo[axis], out_min); b.a_lo[axis] = a_out; }
      } else {                  // outward = -axis: the interval flips
        b.v_lo[axis] = std::max(b.v_lo[axis], -out_max);
        b.a_lo[axis] = -a_out;
        if (out_min > -1e8) { b.v_hi[axis] = std::min(b.v_hi[axis], -out_min); b.a_hi[axis] = -a_out; }
      }
    }
  }
  return b;
}

Vec3 GeofenceLimit::clampToRest(const Vec3& p, bool tight) const {
  const double off = restOffset(tight);
  Vec3 out = p;
  for (int axis = 0; axis < 2; ++axis) {
    const double lo = arena_.min[axis] - off, hi = arena_.max[axis] + off;
    if (lo <= hi) out[axis] = std::min(std::max(out[axis], lo), hi);
  }
  return out;
}

}  // namespace magis_swarm_control
