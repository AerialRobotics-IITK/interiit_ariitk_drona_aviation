#pragma once
// Camera cone: the overhead camera only sees a drone inside a cone whose base (radius base_radius) lies at height base_z and
// whose vertex (radius 0) is at height apex_z over the arena centre (the room ceiling, 3 m). This keeps a drone inside it:
//   * the velocity setpoint of a drone is limited so that its speed OUT of the cone surface can always be stopped before it comes
//     within stop_margin of the surface (deceleration a_brake, lag of the velocity loop), and a drone that is already closer than
//     stop_margin is pushed back in gently;
//   * depth() < 0 (outside) is what the SafetyMonitor reports as the CAMERA_CONE fault.
// Plain C++ + Eigen, no ROS.
#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

class CameraCone {
 public:
  CameraCone(const CameraConeParams& params, const ArenaBounds& arena);

  // perpendicular distance from the cone surface, positive inside (m); also the outward unit normal there
  double depth(const Vec3& p, Vec3* outward_normal = nullptr) const;
  // radius of the cone at height z (m)
  double radiusAt(double z) const;
  // the velocity with its outward component along the cone normal limited; limited is set when it was changed
  Vec3 limit(const Vec3& p, const Vec3& v, bool* limited = nullptr, double* depth_out = nullptr) const;

  const Vec3& apex() const { return apex_; }

 private:
  CameraConeParams p_;
  Vec3 apex_;
  double height_;     // m, apex z - base z
  double cos_a_, sin_a_;   // half angle at the vertex: tan = base_radius / height
};

}  // namespace magis_swarm_control
