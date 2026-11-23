// Per-frame camera measurement for the PX4-only filter: ArUco corners -> marker CENTRE position + yaw + covariance.
// This is the "camera as GPS" of the task: every frame is solved on its own (no filtering) and stamped at the
// exposure (magis_aruco's detector stamps MarkerDetections at mid-exposure of the marker rows). OpenCV, no ROS.
//
// Geometry = magis_aruco's (geometry.py / ekf_core.pnp_world), so both pipelines see the same camera:
//   corners: UNDISTORTED pixels of the pinhole model k = (fx, fy, cx, cy) given in each MarkerDetections message,
//            ArUco order TL, TR, BR, BL; object points (+-s/2, +-s/2, 0) in the marker frame;
//   cv::solvePnPGeneric SOLVEPNP_IPPE_SQUARE; of the two planar solutions keep the one whose marker normal points
//            closest to world up (among those with a reprojection error within 3x + 1 px of the best);
//   camera pose: R_wc (optical frame -> world) and centre c from the calibrated cameras_*.yaml (via the launch file);
//   body from marker: R_wb = R_wc R_cm R_BM' with R_BM = [[0,1,0],[-1,0,0],[0,0,1]].
// Difference with pnp_world: that returns base_link = marker - R_pnp (0,0,marker_dz) with the PnP tilt, which is
// noisy (degrees) for a 5 cm marker at 2 m. This returns the MARKER CENTRE and the filter removes the lever arm with
// its own attitude (IMU + FC, ~0.2 deg).
// Covariance: isotropic corner noise r_px propagated to first order through the PnP (as pnp_world).
#pragma once

#include <optional>
#include <vector>

#include "magis_fusion/utils/types.hpp"

namespace magis_fusion {

struct PnpResult {
  Vec3 marker_centre = Vec3::Zero();  // m, world
  Mat3 cov = Mat3::Zero();            // m^2
  double yaw = 0.0;                   // rad, body yaw in the world
  double var_yaw = 0.0;               // rad^2
  double reprojection_error = 0.0;    // px, of the chosen solution
};

class PnpCamera {
 public:
  explicit PnpCamera(const PnpParams& params);

  // true if a camera with this MarkerDetections.camera_index is configured
  bool hasCamera(int camera_index) const;

  // k = (fx, fy, cx, cy), corners = 8 numbers (u, v) x 4 in ArUco order
  std::optional<PnpResult> solve(int camera_index, const double k[4], const double corners[8]) const;

 private:
  struct CameraPose {
    int index;
    Mat3 R_wc;
    Vec3 c;
  };
  double marker_size_;
  double r_px_;
  std::vector<CameraPose> cams_;
};

}  // namespace magis_fusion
