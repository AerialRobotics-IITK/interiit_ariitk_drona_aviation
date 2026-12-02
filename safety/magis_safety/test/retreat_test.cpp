// Collision retreat target (safety/retreat.hpp). No ROS. Situations of 1 Dec 2026, run 20261201_065118 (drone2 falling near drone1),
// camera of config/localization/calibration/cameras_calibrated.yaml (30 Nov): usable view at 1 m about x -1.64..1.84, y -1.08..0.83.
#include <gtest/gtest.h>

#include <cmath>

#include "magis_swarm_control/safety/camera_view.hpp"
#include "magis_swarm_control/safety/retreat.hpp"

using namespace magis_swarm_control;

namespace {

CameraViewParams camera() {
  CameraViewParams p;
  p.enabled = true;
  p.pose_loaded = true;
  p.position = Vec3(-0.0235544276954035, -0.03578539555027452, 3.2204957336093925);
  p.R_wc = {0.9981255623299846, -0.04502225564336081, 0.04145308577459858, -0.04217649491327637, -0.9968518541598117,
            -0.0671380974929727, 0.04434529400379181, 0.06526390545262672, -0.9968821984290761};
  p.fx = 1137.57221; p.fy = 1137.775149; p.cx = 957.856265; p.cy = 601.086591;
  p.width = 1920.0; p.height = 1080.0;
  p.margin_px = 90.0;
  p.field_width = 0.35; p.push_speed = 0.5; p.stop_margin = 0.10; p.a_brake = 1.5; p.lag = 0.5;
  p.outside_return_after = 1.0; p.origin = {0.0, 0.0}; p.return_speed = 0.6; p.return_tolerance = 0.15;
  return p;
}

RetreatLimits limits() {
  RetreatLimits l;
  l.distance = 0.45; l.z_min = 0.5; l.z_max = 2.3; l.view_inside = 0.35;
  return l;
}

}  // namespace

// 279.4 s: drone2 falling at z 0.49 (reference 0.99), drone1 at (0.33, 0.03, 1.00), 1.28 m... the old rule moved drone2 to 0.45 m
// from drone1 (toward it) at its measured height 0.55. Already farther apart than retreat_distance: no retreat at all.
TEST(Retreat, NoRetreatWhenAlreadyApart) {
  const CameraView v(camera());
  Vec3 t(9, 9, 9);
  EXPECT_FALSE(retreatTarget(Vec3(0.08, 0.27, -0.23), Vec3(0.03, 0.34, 0.99), Vec3(0.33, 0.03, 1.00), limits(), v, &t));
  EXPECT_TRUE(t.isApprox(Vec3(9, 9, 9)));   // untouched
}

TEST(Retreat, SideBySideKeepsTheReferenceHeightAndMovesAway) {
  const CameraView v(camera());
  const Vec3 me(0.10, 0.00, 0.80), ref(0.10, 0.00, 1.00), other(-0.20, 0.00, 1.00);   // 0.36 m apart, me sagging 20 cm
  Vec3 t;
  ASSERT_TRUE(retreatTarget(me, ref, other, limits(), v, &t));
  EXPECT_NEAR(t.z(), 1.00, 1e-9);                       // the reference height, not the measured 0.80
  EXPECT_GT(t.x(), me.x());                              // away from the neighbour
  EXPECT_NEAR((t - other).norm(), 0.45, 1e-6);           // retreat_distance centre to centre
}

TEST(Retreat, NeverMovesCloserHorizontally) {   // close vertically, already 0.40 m apart sideways: x/y stay, only the height is set
  const CameraView v(camera());
  const Vec3 me(0.40, 0.0, 1.00), ref(0.40, 0.0, 1.00), other(0.0, 0.0, 1.05);
  Vec3 t;
  ASSERT_TRUE(retreatTarget(me, ref, other, limits(), v, &t));
  EXPECT_GE(std::hypot(t.x() - other.x(), t.y() - other.y()), 0.40 - 1e-9);
}

TEST(Retreat, TheTargetStaysInsideTheClearCameraView) {   // near the +y edge: the old rule sent drone2 to y 1.22
  const CameraView v(camera());
  const Vec3 me(0.0, 0.60, 1.0), ref(0.0, 0.60, 1.0), other(0.0, 0.30, 1.0);
  Vec3 t;
  ASSERT_TRUE(retreatTarget(me, ref, other, limits(), v, &t));
  EXPECT_GE(v.depth(t), 0.35 - 1e-6);
}

TEST(Retreat, VerticalRetreatStaysInTheHeightRange) {   // right below a neighbour at 0.8 m: down would be 0.35 m, below z_min
  const CameraView v(camera());
  const Vec3 me(0.0, 0.0, 0.70), ref(0.0, 0.0, 0.70), other(0.0, 0.05, 0.80);
  Vec3 t;
  ASSERT_TRUE(retreatTarget(me, ref, other, limits(), v, &t));
  EXPECT_GE(t.z(), 0.5 - 1e-9);
}
