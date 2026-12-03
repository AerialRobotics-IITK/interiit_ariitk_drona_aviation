#pragma once
// Camera view: the overhead camera only sees a drone inside its field of view, a four-sided pyramid with its apex at the camera. At a
// drone's height that is a (slightly rotated) rectangle on the horizontal plane. The edges of the usable picture are the image
// rectangle shrunk by margin_px on every side (the whole marker must be in the picture), turned into four planes through the camera
// centre with the camera pose and intrinsics of the camera the EKF flies with (the same cameras_*.yaml).
// Used by the take-off stagger only: its points are kept inside the view (depth) and the camera shadows need the camera centre.
//
//   depth(p)       horizontal distance from p to the nearest edge at p's height, positive inside, negative outside
//
// Plain C++ + Eigen, no ROS.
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
  // the corners of the usable view on the horizontal plane at height z (for logs and tests); empty if the camera does not look down
  std::array<Vec3, 4> cornersAt(double z) const;

 private:
  struct Edge {
    Vec3 n = Vec3::Zero();    // unit normal of the plane through the camera centre, pointing OUT of the pyramid
    double nxy = 0.0;         // length of its horizontal part
    Vec3 nh = Vec3::Zero();   // horizontal unit vector pointing out
    bool ok = false;          // false: the plane is nearly horizontal, the horizontal distance to it is meaningless
  };
  double edgeDepth(const Edge& e, const Vec3& p) const;

  CameraViewParams p_;
  bool valid_ = false;
  Vec3 c_ = Vec3::Zero();      // camera centre
  Eigen::Matrix3d R_ = Eigen::Matrix3d::Identity();  // optical -> world
  std::array<Edge, 4> edges_;
  std::array<Vec3, 4> rays_;   // the corner rays (world axes), for cornersAt
};

}  // namespace magis_swarm_control
