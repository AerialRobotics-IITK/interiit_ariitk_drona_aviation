// Level 3 of the planner parks one drone at planner.park_spots. The mission clears the spots that lie outside the clear camera view
// (FormationRequest::park_spot_usable), so no drone is sent where the view's force field holds it off and SETTLE never ends
// (2 Dec 2026: a 2-drone circle -> y-axis line parked drone1 at (0, 1) m, the view at that height ended at y = 0.7 m). No ROS.
#include <gtest/gtest.h>

#include <cmath>

#include "magis_swarm_control/high_level_controller/formation_transition/planning.hpp"

using namespace magis_swarm_control;

namespace {

PlannerParams planner() {   // config/swarm/high_level_controller.yaml
  PlannerParams p{};
  p.drone_diameter = 0.20; p.min_gap = 0.15; p.e_z = 0.05; p.dz_safe = 0.20; p.z_min = 0.5; p.z_max = 2.3; p.ds = 0.05;
  p.K_max = 30; p.alpha = 0.3; p.W_max = 10; p.overlap_enabled = true; p.release_margin = 0.05;
  p.park_layer_dz = -0.45;
  p.park_spots = {1.0, 0.0, 0.0, 1.0, -1.0, 0.0, 0.0, -1.0};
  p.spread_enabled = false;
  return p;
}

// two drones on the 0.5 m circle (x = +-0.25) become a line along y (y = +-0.25): their paths cross in the middle
FormationRequest circleToLine() {
  FormationRequest r;
  r.shape = "line"; r.line_axis = "y_axis"; r.num_drones = 2; r.participants = {0, 1};
  r.centre = Vec3(0.0, 0.0, 1.0); r.theta = 0.0; r.spacing = 0.50;
  return r;
}

const std::vector<Vec3> kStarts = {Vec3(0.25, 0.0, 1.0), Vec3(-0.25, 0.0, 1.0)};

// the xy the parked drone flies to: the end of its path in the first phase
Vec3 parkSpotOf(const FormationPlan& plan) {
  for (const MoveGroup& g : plan.phases.at(0).groups)
    for (size_t i = 0; i < g.movers.size(); ++i)
      if (g.movers[i] == plan.parked) return g.paths.at(i).back();
  ADD_FAILURE() << "the parked drone moves in no group of the first phase";
  return Vec3::Zero();
}

}  // namespace

TEST(ParkSpots, WithEverySpotUsableTheSwapIsParked) {
  const FormationPlan plan = planFormation(circleToLine(), kStarts, planner(), SafetyParams{});
  ASSERT_TRUE(plan.ok) << plan.reason;
  EXPECT_EQ(plan.level, PlanLevel::L3_PARKING);
  EXPECT_GE(plan.parked, 0);
  EXPECT_NEAR(plan.phases.at(0).groups.at(0).paths.at(0).back().z(), 0.55, 1e-9);   // the parking layer
}

// the spots are tried in order, so with every spot usable the first one wins; clearing it moves the parking to the next, and so on:
// a cleared spot is never used
TEST(ParkSpots, AClearedSpotIsNeverUsed) {
  const FormationPlan all = planFormation(circleToLine(), kStarts, planner(), SafetyParams{});
  ASSERT_TRUE(all.ok) << all.reason;
  const Vec3 first = parkSpotOf(all);
  EXPECT_NEAR(first.x(), 1.0, 1e-9);   // spot 0 = (1, 0)
  EXPECT_NEAR(first.y(), 0.0, 1e-9);

  FormationRequest r = circleToLine();
  r.park_spot_usable = {0, 1, 1, 1};   // (1,0) outside the view
  const FormationPlan second = planFormation(r, kStarts, planner(), SafetyParams{});
  ASSERT_TRUE(second.ok) << second.reason;
  const Vec3 s2 = parkSpotOf(second);
  EXPECT_GT((s2.head<2>() - first.head<2>()).norm(), 0.5);

  r.park_spot_usable = {0, 0, 1, 1};   // (1,0) and (0,1) outside the view
  const FormationPlan third = planFormation(r, kStarts, planner(), SafetyParams{});
  ASSERT_TRUE(third.ok) << third.reason;
  const Vec3 s3 = parkSpotOf(third);
  EXPECT_GT((s3.head<2>() - first.head<2>()).norm(), 0.5);
  EXPECT_GT((s3.head<2>() - Vec3(0.0, 1.0, 0.0).head<2>()).norm(), 0.5);
}

// no spot left: refused with a reason that names the cause, instead of a plan that never settles
TEST(ParkSpots, NoSpotInTheViewRefusesAndSaysWhy) {
  FormationRequest r = circleToLine();
  r.park_spot_usable = {0, 0, 0, 0};
  const FormationPlan plan = planFormation(r, kStarts, planner(), SafetyParams{});
  EXPECT_FALSE(plan.ok);
  EXPECT_EQ(plan.level, PlanLevel::L4_REFUSED);
  EXPECT_NE(plan.reason.find("parking spots lie outside the clear camera view"), std::string::npos) << plan.reason;
}

// a mask shorter than the list leaves the spots beyond it usable; an empty mask changes nothing
TEST(ParkSpots, AShortMaskLeavesTheRestUsable) {
  FormationRequest r = circleToLine();
  r.park_spot_usable = {0};   // only (1,0) off
  const FormationPlan plan = planFormation(r, kStarts, planner(), SafetyParams{});
  ASSERT_TRUE(plan.ok) << plan.reason;
  EXPECT_EQ(plan.level, PlanLevel::L3_PARKING);
}
