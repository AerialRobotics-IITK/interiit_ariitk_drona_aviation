#include "magis_swarm_control/safety/retreat.hpp"

#include <algorithm>
#include <cmath>

#include "magis_swarm_control/safety/view_fit.hpp"

namespace magis_swarm_control {

bool retreatTarget(const Vec3& position, const Vec3& reference, const Vec3& neighbour, const RetreatLimits& lim, const CameraView& view,
                   Vec3* target) {
  const Vec3 r = position - neighbour;
  if (r.norm() >= lim.distance) return false;   // already apart: braking at range is not "stuck against" the neighbour
  Vec3 t = position;
  const double hd = std::hypot(r.x(), r.y());
  if (hd >= std::abs(r.z())) {   // side by side: back along the horizontal line, at the drone's own reference height
    t.z() = reference.z();
    const double ux = hd > 1e-6 ? r.x() / hd : 1.0, uy = hd > 1e-6 ? r.y() / hd : 0.0;
    const double dz = t.z() - neighbour.z();
    const double hneed = std::max(hd, std::sqrt(std::max(0.0, lim.distance * lim.distance - dz * dz)));   // never closer than now
    t.x() = neighbour.x() + ux * hneed;
    t.y() = neighbour.y() + uy * hneed;
  } else {                       // one above the other: up or down along the vertical line
    const double up = r.z() >= 0.0 ? 1.0 : -1.0;
    t.z() = neighbour.z() + up * lim.distance;
  }
  t.z() = std::min(std::max(t.z(), lim.z_min), lim.z_max);
  t = pullIntoView(view, t, lim.view_inside);
  *target = t;
  return true;
}

}  // namespace magis_swarm_control
