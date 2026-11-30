#pragma once
// Geofence pyramid: a drone must stay inside a pyramid given by its VERTEX and two OPPOSITE CORNERS of its base. The base is the
// axis-aligned rectangle at the corners' height (both corners have the same z); the vertex can be anywhere above it (a right pyramid
// when it is over the middle of the base, an oblique one otherwise). It has four side faces, each the plane through the vertex and one
// base edge. The inside is on the inner side of all four, so points above the vertex are outside.
//   * the velocity setpoint of a drone is limited, face by face, so that its speed OUT through a face can always be stopped before it
//     comes within stop_margin of that face (deceleration a_brake, lag of the velocity loop), and a drone that is already closer than
//     stop_margin is pushed back in gently;
//   * depth() < 0 (outside) is what the SafetyMonitor reports as the GEOFENCE_PYRAMID fault.
// Plain C++ + Eigen, no ROS.
#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

class GeofencePyramid {
 public:
  explicit GeofencePyramid(const PyramidParams& params);

  // perpendicular distance from the nearest side face, positive inside (m); also that face's outward unit normal
  double depth(const Vec3& p, Vec3* outward_normal = nullptr) const;
  // the velocity with its outward component through every face limited; limited is set when it was changed, depth_out = depth(p)
  Vec3 limit(const Vec3& p, const Vec3& v, bool* limited = nullptr, double* depth_out = nullptr) const;

  const Vec3& vertex() const { return p_.vertex; }
  // the four base corners, counter-clockwise seen from above (log lines)
  const Vec3& corner(int k) const { return corners_[k]; }

 private:
  // one face: depth_k(p) = -n_k . (p - vertex), n_k the outward unit normal
  Vec3 limitFace(const Vec3& n, double d, const Vec3& v, bool* limited) const;
  PyramidParams p_;
  Vec3 corners_[4];
  Vec3 normal_[4];
};

}  // namespace magis_swarm_control
