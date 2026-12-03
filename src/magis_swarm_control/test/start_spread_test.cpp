// Start spread (stage SPREAD before PLANNING, formation_transition/planning): pure geometry, no ROS.
#include <gtest/gtest.h>

#include "magis_swarm_control/high_level_controller/formation_transition/separation_checker.hpp"
#include "magis_swarm_control/high_level_controller/formation_transition/planning.hpp"

using namespace magis_swarm_control;

namespace {

PlannerParams planner() {   // high_level_controller.yaml values
  PlannerParams p{};
  p.drone_diameter = 0.20;
  p.min_gap = 0.15;
  p.e_z = 0.05;
  p.dz_safe = 0.20;
  p.z_min = 0.5;
  p.z_max = 2.3;
  p.ds = 0.05;
  p.spread_enabled = true;
  p.spread_slack = 0.05;
  p.spread_max_move = 0.15;
  p.spread_settle_time = 1.0;
  p.spread_timeout = 6.0;
  return p;
}

double minMargin(const std::vector<Vec3>& p, const PlannerParams& pl) {
  double m = 1e9;
  for (size_t i = 0; i < p.size(); ++i)
    for (size_t j = i + 1; j < p.size(); ++j) m = std::min(m, SeparationChecker::pairMargin(p[i], p[j], pl));
  return m;
}

}  // namespace

// run 2026-11-30 19:45, FORMATION 4 line at 315.3 s: drone1 and drone3 hovered 0.387 m apart -> plan refused
TEST(StartSpread, RealRunDrone1Drone3PushedApart) {
  const PlannerParams pl = planner();
  const std::vector<Vec3> p = {{0.39, 0.15, 1.02}, {-0.16, 0.50, 1.01}, {0.60, 0.48, 1.02}, {-0.30, -0.09, 1.01}};
  ASSERT_LT(minMargin(p, pl), pl.ds);   // what the planner refused
  const SpreadResult r = computeStartSpread(p, pl);
  EXPECT_TRUE(r.needed);
  EXPECT_TRUE(r.ok);
  EXPECT_FALSE(r.vertical);
  EXPECT_EQ(r.closest_a, 0);
  EXPECT_EQ(r.closest_b, 2);
  EXPECT_TRUE(r.moved[0]);
  EXPECT_TRUE(r.moved[2]);
  EXPECT_FALSE(r.moved[1]);
  EXPECT_FALSE(r.moved[3]);
  EXPECT_LT(r.max_move, 0.05);                                  // a few cm each
  EXPECT_GE(minMargin(r.targets, pl), pl.ds + 0.5 * pl.spread_slack);
  for (size_t i = 0; i < p.size(); ++i) EXPECT_DOUBLE_EQ(r.targets[i].z(), p[i].z());   // horizontal only
}

TEST(StartSpread, ClearStartsUntouched) {
  const PlannerParams pl = planner();
  const std::vector<Vec3> p = {{0.0, 0.0, 1.0}, {0.6, 0.0, 1.0}, {0.0, 0.6, 1.0}};
  const SpreadResult r = computeStartSpread(p, pl);
  EXPECT_FALSE(r.needed);
  EXPECT_TRUE(r.ok);
  for (size_t i = 0; i < p.size(); ++i) EXPECT_FALSE(r.moved[i]);
}

// three in a row 0.30 m apart: the middle one squeezed from both sides, the chain spreads outward
TEST(StartSpread, ChainOfThree) {
  const PlannerParams pl = planner();
  const std::vector<Vec3> p = {{-0.30, 0.0, 1.0}, {0.0, 0.0, 1.0}, {0.30, 0.0, 1.0}};
  const SpreadResult r = computeStartSpread(p, pl);
  EXPECT_TRUE(r.ok);
  EXPECT_FALSE(r.vertical);
  EXPECT_GE(minMargin(r.targets, pl), pl.ds + 0.5 * pl.spread_slack);
  EXPECT_LE(r.max_move, pl.spread_max_move);
  EXPECT_NEAR(r.targets[1].x(), 0.0, 0.01);   // nearly symmetric: the middle stays (pairs are pushed one after another)
}

// far too close (push longer than spread_max_move): the fallback steps one drone up
TEST(StartSpread, VerticalFallback) {
  const PlannerParams pl = planner();
  const std::vector<Vec3> p = {{0.0, 0.0, 1.0}, {0.10, 0.0, 1.0}};
  const SpreadResult r = computeStartSpread(p, pl);
  EXPECT_TRUE(r.needed);
  EXPECT_TRUE(r.ok);
  EXPECT_TRUE(r.vertical);
  EXPECT_DOUBLE_EQ(r.targets[0].z(), 1.0);   // the first keeps the formation height
  EXPECT_GT(r.targets[1].z(), 1.3);          // the second steps up
  EXPECT_DOUBLE_EQ(r.targets[1].x(), 0.10);  // no horizontal move
  EXPECT_GE(minMargin(r.targets, pl), pl.ds + 0.5 * pl.spread_slack);
}

// no room up or down (thin height band) and no room sideways: refused, naming the pair
TEST(StartSpread, ImpossibleRefused) {
  PlannerParams pl = planner();
  pl.z_min = 0.9;
  pl.z_max = 1.1;
  const std::vector<Vec3> p = {{0.0, 0.0, 1.0}, {0.05, 0.0, 1.0}};
  const SpreadResult r = computeStartSpread(p, pl);
  EXPECT_TRUE(r.needed);
  EXPECT_FALSE(r.ok);
  EXPECT_EQ(r.fail_a, 0);
  EXPECT_EQ(r.fail_b, 1);
  EXPECT_FALSE(r.reason.empty());
}
