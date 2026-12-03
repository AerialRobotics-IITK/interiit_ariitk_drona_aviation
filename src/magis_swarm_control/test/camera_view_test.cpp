// Unit tests of CameraView (where the camera sees a drone; used by the take-off). No ROS.
// The geometry is checked against an INDEPENDENT pinhole projection: a point is inside the usable view exactly when it projects into the
// picture shrunk by margin_px in front of the camera. The camera is the Jetson pole camera of calibration/output/cameras_calibrated.yaml
// (29 Nov 2026): 3.26 m high, tilted 5.7 degrees from straight down.
#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "magis_swarm_control/safety/camera_view.hpp"

using magis_swarm_control::CameraView;
using magis_swarm_control::CameraViewParams;
using magis_swarm_control::Vec3;

namespace {

CameraViewParams jetson() {
  CameraViewParams p;
  p.enabled = true;
  p.pose_loaded = true;
  p.position = Vec3(-0.2224491263638943, -0.29161188171734126, 3.2617715870983988);
  p.R_wc = {0.9948388480176454, -0.02798805135053604, 0.09753120247655893, -0.026141652486487515, -0.9994549794115718,
            -0.02015832668378802, 0.09804223824556178, 0.017504659694331588, -0.9950282942754876};
  p.fx = 1137.57221; p.fy = 1137.775149; p.cx = 957.856265; p.cy = 601.086591;
  p.width = 1920.0; p.height = 1080.0;
  p.margin_px = 90.0;
  p.inside_margin = 0.35;
  return p;
}

// independent: does the world point p project into [m, W-m] x [m, H-m] in front of the camera?
bool inPicture(const CameraViewParams& q, const Vec3& p) {
  Eigen::Matrix3d R;
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c) R(r, c) = q.R_wc[static_cast<size_t>(3 * r + c)];
  const Vec3 pc = R.transpose() * (p - q.position);   // in the camera axes
  if (pc.z() <= 1e-6) return false;
  const double u = q.fx * pc.x() / pc.z() + q.cx, v = q.fy * pc.y() / pc.z() + q.cy;
  return u >= q.margin_px && u <= q.width - q.margin_px && v >= q.margin_px && v <= q.height - q.margin_px;
}

}  // namespace

TEST(CameraView, DepthSignAgreesWithTheProjection) {
  const CameraViewParams q = jetson();
  const CameraView view(q);
  ASSERT_TRUE(view.valid());
  std::mt19937 gen(7);
  std::uniform_real_distribution<double> ux(-3.0, 3.0), uy(-3.0, 3.0), uz(0.0, 2.5);
  int checked = 0;
  for (int i = 0; i < 4000; ++i) {
    const Vec3 p(ux(gen), uy(gen), uz(gen));
    const double d = view.depth(p);
    if (std::abs(d) < 1e-3) continue;   // on the edge itself
    EXPECT_EQ(d > 0.0, inPicture(q, p)) << "p = " << p.transpose() << " depth " << d;
    ++checked;
  }
  EXPECT_GT(checked, 3000);
}

TEST(CameraView, MovingOutByTheDepthLandsOnTheEdge) {
  const CameraViewParams q = jetson();
  const CameraView view(q);
  for (const Vec3& p : {Vec3(0, 0, 1), Vec3(0.3, -0.4, 1.2), Vec3(-0.5, 0.2, 0.6)}) {
    Vec3 n;
    const double d = view.depth(p, &n);
    ASSERT_GT(d, 0.0);
    EXPECT_NEAR(n.z(), 0.0, 1e-12);
    EXPECT_NEAR(n.norm(), 1.0, 1e-9);
    EXPECT_NEAR(view.depth(p + n * d), 0.0, 1e-6) << "p = " << p.transpose();
  }
}

TEST(CameraView, TheCommandedPointOfTheLastFlightIsOutside) {
  // 29 Nov flight: GOTO 1 1 1 1 -> (1, 1, 1): the marker left the picture at the top edge
  const CameraView view(jetson());
  EXPECT_LT(view.depth(Vec3(1.0, 1.0, 1.0)), 0.0);
  EXPECT_GT(view.depth(Vec3(0.0, 0.0, 1.0)), 0.5);   // the middle of the room is well inside
}

TEST(CameraView, SwitchedOffOrWithoutAPoseNothingHappens) {
  CameraViewParams q = jetson();
  q.pose_loaded = false;
  const CameraView off(q);
  EXPECT_FALSE(off.valid());
  q = jetson();
  q.margin_px = 2000.0;   // leaves no picture
  EXPECT_FALSE(CameraView(q).valid());
}
