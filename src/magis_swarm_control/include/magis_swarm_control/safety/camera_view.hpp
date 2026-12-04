#pragma once
// Camera view: the overhead camera only sees a drone inside its field of view, a four-sided pyramid with its apex at the camera. At a
// drone's height that is a (slightly rotated) rectangle on the horizontal plane. The edges of the usable picture are the image
// rectangle shrunk by margin_px on every side (the whole marker must be in the picture), turned into four planes through the camera
// centre with the camera pose and intrinsics of the camera the EKF flies with (the same cameras_*.yaml).
//
//   depth(p)       horizontal distance from p to the nearest edge at p's height, positive inside, negative outside
//   fieldPush(p)   the BACKWARD FORCE FIELD: a horizontal velocity pushing back in, from 0 at field_width inside the edge to push_speed
//                  at the edge and beyond (the pushes of all edges added, at most push_speed long). Added ONCE to a velocity setpoint.
//   limit(p, v)    the hard wall: the outward speed through each edge is cut so the drone can always stop stop_margin inside it
//                  (deceleration a_brake, lag of the velocity loop); closer than that, or outside, it is pushed back in. Idempotent,
//                  like CameraCone::limit and GeofenceLimit::limit, so the node can sweep it together with the other limits.
// THE ALLOWED AREA (box_enabled): four walls around the world origin (half widths at z = 0, narrowing by box_taper per m of height) count as edges too, so every method works on whichever
// of the view and the area is nearer. Only with a valid view; cornersAt stays the view's own.
// THE CEILING (ceiling_enabled): the top of the usable view, a horizontal plane at ceilingZ() = min(ceiling_z, camera z -
// ceiling_min_below_camera). The higher a drone, the smaller the picture around it, and closer to the camera nothing fits: so it
// gets the same field (a DOWNWARD push from field_width below the ceiling) and hard wall (the upward speed is cut so it stops
// stop_margin below; above it, it is pushed down) as the sides. Otherwise only the horizontal motion is touched. Plain C++ + Eigen,
// no ROS.
#include <array>

#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

class CameraView {
 public:
  explicit CameraView(const CameraViewParams& params);

  // false: switched off, no camera pose, or a picture the margin leaves nothing of. Then every method is a no-op.
  bool valid() const { return valid_; }
  // the camera centre in the world (for the occlusion geometry of the take-off stagger); meaningful only when valid()
  const Vec3& centre() const { return c_; }

  // horizontal distance (m) to the nearest edge of the usable view at p's height (positive inside); also the horizontal unit vector
  // that points OUT through that edge
  double depth(const Vec3& p, Vec3* outward = nullptr) const;
  // the backward force field at p (horizontal velocity, m/s); zero deeper inside than field_width
  Vec3 fieldPush(const Vec3& p) const;
  // v with its outward speed through every edge limited; limited is set when it was changed
  Vec3 limit(const Vec3& p, const Vec3& v, bool* limited = nullptr, double* depth_out = nullptr) const;
  // the ceiling: world z of it (only when ceilingOn()), and how far p is below it (positive below, negative above; +1e9 without one)
  bool ceilingOn() const { return valid_ && p_.ceiling_enabled; }
  double ceilingZ() const;
  double ceilingDepth(const Vec3& p) const { return ceilingOn() ? ceilingZ() - p.z() : 1e9; }
  // the corners of the usable view on the horizontal plane at height z (for logs and tests); empty if the camera does not look down
  std::array<Vec3, 4> cornersAt(double z) const;

 private:
  struct Edge {
    Vec3 n = Vec3::Zero();    // unit normal of the plane, pointing OUT
    Vec3 o = Vec3::Zero();    // a point of the plane (the camera centre for a view edge)
    double nxy = 0.0;         // length of its horizontal part
    Vec3 nh = Vec3::Zero();   // horizontal unit vector pointing out
    bool ok = false;          // false: the plane is nearly horizontal, the horizontal distance to it is meaningless
  };
  double edgeDepth(const Edge& e, const Vec3& p) const;

  CameraViewParams p_;
  bool valid_ = false;
  Vec3 c_ = Vec3::Zero();      // camera centre
  Eigen::Matrix3d R_ = Eigen::Matrix3d::Identity();  // optical -> world
  std::array<Edge, 8> edges_;   // 0..3 the view, 4..7 the walls of the allowed area (box)
  std::array<Vec3, 4> rays_;   // the corner rays (world axes), for cornersAt
};

// The per-drone logic around a CameraView, one object per drone, no ROS (so it is unit tested):
//   * the force field is added to the velocity setpoint;
//   * a drone that is OUTSIDE the usable view for outside_return_after seconds in a row (odometry fresh) RETURNS TO THE ORIGIN: its horizontal
//     velocity setpoint flies to `origin` at return_speed (its height stays the mission's), until it is within return_tolerance of the origin
//     and field_width inside the edge (or 30 s have passed); then the mission has it back. Inside again, or a stale odometry, never starts one.
// The hard wall (CameraView::limit) is applied by the caller afterwards, together with the other limits, so a return can never push a drone out.
class CameraViewGuard {
 public:
  enum class Event { NONE, RETURN_STARTED, RETURN_DONE, RETURN_TIMEOUT };
  struct Result {
    Vec3 velocity = Vec3::Zero();   // the setpoint after the force field / the return
    Event event = Event::NONE;      // set on the tick something starts or ends
    double depth = 0.0;             // m inside the usable view (negative = outside)
    double outside_for = 0.0;       // s outside, in a row (0 inside)
    double distance_to_origin = 0.0;
    bool returning = false;
  };
  static constexpr double kReturnTimeout = 30.0;   // s, a return that has not settled by then gives the drone back

  CameraViewGuard(const CameraView& view, const CameraViewParams& params) : view_(&view), p_(params) {}
  void reset() { outside_since_ = start_ = -1.0; returning_ = false; }
  bool returning() const { return returning_; }
  Result apply(double now, const Vec3& position, bool odom_fresh, const Vec3& nominal_velocity);

 private:
  const CameraView* view_;
  CameraViewParams p_;
  double outside_since_ = -1.0;   // s, since when the drone is outside (-1 = inside)
  double start_ = -1.0;           // s, when the return started
  bool returning_ = false;
};

}  // namespace magis_swarm_control
