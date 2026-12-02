// Targets kept in the clear part of the camera's usable view (safety/view_fit): take-off hold point, SPREAD targets, formation slots.
// No ROS. The camera is the Jetson pole camera of config/localization/calibration/cameras_calibrated.yaml (30 Nov, the one the 1 Dec flights used):
// at z = 1 m its usable view is x -1.64..1.84, y -1.08..0.83 (the controller's start-up line of 1 Dec 2026), field_width 0.35 m.
#include <gtest/gtest.h>

#include <cmath>

#include "magis_swarm_control/high_level_controller/formation_transition/planning.hpp"
#include "magis_swarm_control/safety/camera_view.hpp"
#include "magis_swarm_control/safety/separation_checker.hpp"
#include "magis_swarm_control/safety/start_spread.hpp"
#include "magis_swarm_control/safety/view_fit.hpp"

using namespace magis_swarm_control;

namespace {

constexpr double kField = 0.35;

CameraViewParams jetson() {   // config/localization/calibration/cameras_calibrated.yaml of 30 Nov 2026 (session pole1), the camera of the 1 Dec flights
  CameraViewParams p;
  p.enabled = true;
  p.pose_loaded = true;
  p.position = Vec3(-0.0235544276954035, -0.03578539555027452, 3.2204957336093925);
  p.R_wc = {0.9981255623299846, -0.04502225564336081, 0.04145308577459858, -0.04217649491327637, -0.9968518541598117,
            -0.0671380974929727, 0.04434529400379181, 0.06526390545262672, -0.9968821984290761};
  p.fx = 1137.57221; p.fy = 1137.775149; p.cx = 957.856265; p.cy = 601.086591;
  p.width = 1920.0; p.height = 1080.0;
  p.margin_px = 90.0;
  p.field_width = kField; p.push_speed = 0.5; p.stop_margin = 0.10; p.a_brake = 1.5; p.lag = 0.5;
  p.outside_return_after = 1.0; p.origin = {0.0, 0.0}; p.return_speed = 0.6; p.return_tolerance = 0.15;
  return p;
}

PlannerParams planner() {   // high_level_controller.yaml values
  PlannerParams p{};
  p.drone_diameter = 0.20; p.min_gap = 0.15; p.e_z = 0.05; p.dz_safe = 0.20; p.z_min = 0.5; p.z_max = 2.3; p.ds = 0.05;
  p.spread_enabled = true; p.spread_slack = 0.05; p.spread_max_move = 0.15; p.spread_settle_time = 1.0; p.spread_timeout = 6.0;
  return p;
}

ArenaBounds wideArena() {   // mission.yaml: +-10 m, so only the camera view limits anything
  ArenaBounds a;
  a.min = Vec3(-10.0, -10.0, 0.0);
  a.max = Vec3(10.0, 10.0, 4.0);
  return a;
}

FormationRequest line4(const std::string& axis) {
  FormationRequest r;
  r.shape = "line"; r.num_drones = 4; r.centre = Vec3(0.0, 0.0, 1.0); r.theta = 0.0; r.spacing = 0.50; r.line_axis = axis;
  return r;
}

}  // namespace

TEST(ViewFit, TheViewOfTheLastFlightIsWhatTheTestsAssume) {
  const CameraView v(jetson());
  ASSERT_TRUE(v.valid());
  // the controller's start-up line prints the bounding box of the corners at 1 m: x -1.64..1.84, y -1.08..0.83
  double x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9;
  for (const Vec3& c : v.cornersAt(1.0)) {
    x0 = std::min(x0, c.x()); x1 = std::max(x1, c.x());
    y0 = std::min(y0, c.y()); y1 = std::max(y1, c.y());
  }
  EXPECT_NEAR(x0, -1.64, 0.02);
  EXPECT_NEAR(x1, 1.84, 0.02);
  EXPECT_NEAR(y0, -1.08, 0.02);
  EXPECT_NEAR(y1, 0.83, 0.02);
}

// 1 Dec 2026: drone3 took off at (-0.09, 0.77): 6 cm inside the edge, beyond the hard wall. Its hold point moves in to 0.35 m deep.
TEST(ViewFit, TakeOffSpotAtTheEdgeIsPulledIntoTheClearView) {
  const CameraView v(jetson());
  const Vec3 spot(-0.09, 0.77, 1.0);
  const Vec3 q = pullIntoView(v, spot, kField);
  EXPECT_GE(v.depth(q), kField - 1e-6);
  EXPECT_NEAR(q.z(), 1.0, 1e-12);                        // height untouched
  EXPECT_LT(q.y(), spot.y());                            // moved in (toward -y), not sideways
  EXPECT_NEAR(q.x(), spot.x(), 0.03);
  EXPECT_LT((q - spot).norm(), kField);                  // the shortest way, not to the centre
}

TEST(ViewFit, ASpotAlreadyClearIsNotMoved) {
  const CameraView v(jetson());
  const Vec3 spot(0.04, -0.11, 1.0);                     // drone1 of the same flight
  EXPECT_TRUE(pullIntoView(v, spot, kField).isApprox(spot));
  EXPECT_TRUE(clearOfViewEdge(v, spot, kField));
}

TEST(ViewFit, AnInvalidViewChangesNothing) {
  CameraViewParams p = jetson();
  p.pose_loaded = false;
  const CameraView v(p);
  ASSERT_FALSE(v.valid());
  const Vec3 spot(5.0, 5.0, 1.0);
  EXPECT_TRUE(pullIntoView(v, spot, kField).isApprox(spot));
  EXPECT_TRUE(slotsNearViewEdge(v, {spot}, kField).empty());
}

TEST(ViewFit, OutsideTheViewNearACornerComesBackIn) {
  const CameraView v(jetson());
  const Vec3 q = pullIntoView(v, Vec3(2.5, 1.5, 1.0), kField);
  EXPECT_GE(v.depth(q), kField - 1e-6);
}

// the y-axis line of 4 drones 0.5 m apart: slot y +0.75 is 8 cm from the edge (the formation of 1 Dec never settled), -0.75 is 33 cm.
// Along x every slot is clear.
TEST(ViewFit, YAxisLineHasSlotsAtTheEdgeXAxisLineFits) {
  const CameraView v(jetson());
  const FormationSlots y = makeShape("line", line4("y_axis"));
  const FormationSlots x = makeShape("line", line4("x_axis"));
  const std::vector<int> bad = slotsNearViewEdge(v, y.positions, kField);
  ASSERT_EQ(bad.size(), 2u);
  for (int i : bad) EXPECT_NEAR(std::abs(y.positions[i].y()), 0.75, 1e-9);
  EXPECT_TRUE(slotsNearViewEdge(v, x.positions, kField).empty());
}

// SPREAD with the positions of 1 Dec 2026 03:41 (FORMATION refused twice: drone2 - drone3 0.36 m apart). drone3 hovered 25 cm inside
// the +y edge. Without the view the push takes drone3 further out (where the force field pushes it back, the starts never clear);
// with the view no moved target gets closer to the edge than field_width or than it already was.
TEST(ViewFit, SpreadNeverPushesADroneTowardTheViewEdge) {
  const CameraView v(jetson());
  const PlannerParams pl = planner();
  const std::vector<Vec3> starts = {Vec3(0.02, -0.10, 1.00), Vec3(0.18, 0.30, 1.00), Vec3(-0.05, 0.58, 1.00), Vec3(-0.46, 0.02, 1.00)};

  const SpreadResult blind = computeStartSpread(starts, pl, wideArena());
  ASSERT_TRUE(blind.needed);
  EXPECT_LT(v.depth(blind.targets[2]), v.depth(starts[2]));   // the old behaviour: drone3 pushed toward the edge

  const SpreadResult r = computeStartSpread(starts, pl, wideArena(), &v, kField);
  ASSERT_TRUE(r.needed);
  ASSERT_TRUE(r.ok) << r.reason;
  EXPECT_TRUE(startsClear(r.targets, pl, 0.5 * pl.spread_slack));
  for (size_t i = 0; i < starts.size(); ++i) {
    if (!r.moved[i]) continue;
    EXPECT_GE(v.depth(r.targets[i]), std::min(kField, v.depth(starts[i])) - 1e-6) << "drone index " << i << ": " << r.reason;
  }
}

TEST(ViewFit, SpreadWithoutAViewIsUnchanged) {
  const PlannerParams pl = planner();
  const std::vector<Vec3> starts = {Vec3(0.0, 0.0, 1.0), Vec3(0.30, 0.0, 1.0)};
  const SpreadResult a = computeStartSpread(starts, pl, wideArena());
  const SpreadResult b = computeStartSpread(starts, pl, wideArena(), nullptr, kField);
  ASSERT_EQ(a.targets.size(), b.targets.size());
  for (size_t i = 0; i < a.targets.size(); ++i) EXPECT_TRUE(a.targets[i].isApprox(b.targets[i]));
}
