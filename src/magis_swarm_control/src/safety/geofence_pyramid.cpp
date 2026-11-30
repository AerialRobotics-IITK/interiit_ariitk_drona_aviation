#include "magis_swarm_control/safety/geofence_pyramid.hpp"

#include <algorithm>
#include <cmath>

namespace magis_swarm_control {

namespace {
constexpr double RESTORE_RATE = 1.0;    // 1/s, speed pushing a drone back in per metre it is closer than stop_margin
constexpr double RESTORE_MAX = 0.30;    // m/s, largest push-back speed
}  // namespace

// the base rectangle from the two opposite corners (sorted, at the height of the first), then the outward normal of each side face
GeofencePyramid::GeofencePyramid(const PyramidParams& params) : p_(params) {
  const double x0 = std::min(p_.corner_a.x(), p_.corner_b.x()), x1 = std::max(p_.corner_a.x(), p_.corner_b.x());
  const double y0 = std::min(p_.corner_a.y(), p_.corner_b.y()), y1 = std::max(p_.corner_a.y(), p_.corner_b.y());
  const double z = p_.corner_a.z();
  corners_[0] = Vec3(x0, y0, z);   // counter-clockwise seen from above
  corners_[1] = Vec3(x1, y0, z);
  corners_[2] = Vec3(x1, y1, z);
  corners_[3] = Vec3(x0, y1, z);
  const Vec3 centre(0.5 * (x0 + x1), 0.5 * (y0 + y1), z);
  for (int k = 0; k < 4; ++k) {
    Vec3 n = (corners_[k] - p_.vertex).cross(corners_[(k + 1) % 4] - p_.vertex);
    if (n.norm() < 1e-9) n = Vec3(0.0, 0.0, 1.0);   // degenerate (validate() refuses it); keep the arithmetic finite
    n.normalize();
    if (n.dot(centre - p_.vertex) > 0.0) n = -n;     // outward: the base centre is on the inner side
    normal_[k] = n;
  }
}

// the smallest depth over the four faces: the face the drone is closest to (or farthest outside of)
double GeofencePyramid::depth(const Vec3& p, Vec3* outward_normal) const {
  int best = 0;
  double best_d = 1e18;
  for (int k = 0; k < 4; ++k) {
    const double d = -normal_[k].dot(p - p_.vertex);
    if (d < best_d) {
      best_d = d;
      best = k;
    }
  }
  if (outward_normal) *outward_normal = normal_[best];
  return best_d;
}

// the largest outward speed u through this face from which a stop (lag + deceleration) still ends stop_margin inside it
Vec3 GeofencePyramid::limitFace(const Vec3& n, double d, const Vec3& v, bool* limited) const {
  const double out = v.dot(n);   // outward speed
  if (out <= 0.0 && d >= p_.stop_margin) return v;   // moving inward or along the face, well inside
  double u_max;
  if (d >= p_.stop_margin) {
    const double aL = p_.a_brake * p_.lag;
    u_max = -aL + std::sqrt(aL * aL + 2.0 * p_.a_brake * (d - p_.stop_margin));
  } else {
    u_max = -std::min(RESTORE_MAX, RESTORE_RATE * (p_.stop_margin - d));   // too close or outside: push back in
  }
  if (out <= u_max) return v;
  if (limited) *limited = true;
  return v - (out - u_max) * n;
}

// every face in turn, twice (cutting the speed through one face of a corner must not give another one back)
Vec3 GeofencePyramid::limit(const Vec3& p, const Vec3& v, bool* limited, double* depth_out) const {
  if (depth_out) *depth_out = depth(p);
  if (limited) *limited = false;
  Vec3 out = v;
  for (int pass = 0; pass < 2; ++pass)
    for (int k = 0; k < 4; ++k) out = limitFace(normal_[k], -normal_[k].dot(p - p_.vertex), out, limited);
  return out;
}

}  // namespace magis_swarm_control
