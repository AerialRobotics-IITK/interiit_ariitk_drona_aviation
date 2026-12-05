// Active push of the collision filter (safety/collision_filter.hpp, safety.yaml collision_filter.push_*). No ROS.
// 5 Dec 2026, real run 20261205_061707: drone1 pushed by hand into hovering drone2 overlapped it by 6.5 cm; the brake only slowed
// drone1 (held by the hand), drone2 never moved away. The push must move the approached drone, and must never act on planned flight.
#include <gtest/gtest.h>

#include <cmath>

#include "magis_swarm_control/safety/collision_filter.hpp"

using namespace magis_swarm_control;

namespace {

constexpr double RADIUS = 0.10;   // planner.drone_diameter / 2
constexpr double DT = 0.02;

CollisionFilterParams params() {   // the values of config/safety/safety.yaml
  CollisionFilterParams p;
  p.enabled = true;
  p.target_gap = 0.04; p.stop_margin = 0.04; p.z_stop_margin = 0.12; p.z_tau = 0.30; p.z_t_delay = 0.30;
  p.a_brake = 2.0; p.max_jerk = 10.0; p.tau = 0.15; p.t_delay = 0.35; p.approach_fraction = 0.5;
  p.neighbour_accel = 0.5; p.stale_speed = 0.10; p.passes = 5;
  p.retreat_enabled = true; p.retreat_after = 1.0; p.retreat_distance = 0.45; p.block_min_change = 0.03;
  p.push_enabled = true; p.push_gap = 0.10; p.push_speed = 0.5; p.push_dz = 0.20;
  return p;
}

CollisionAgent hover(const Vec3& at, const Vec3& v = Vec3::Zero()) {
  CollisionAgent a;
  a.position = at;
  a.velocity = v;
  a.measured = v;
  a.has_measured = true;
  a.valid = true;
  a.controlled = true;
  return a;
}

// a few ticks, so a brake (if any) has settled; returns the last result
std::vector<CollisionResult> run(CollisionFilter& f, const std::vector<CollisionAgent>& agents, int ticks = 10) {
  std::vector<CollisionResult> r;
  for (int k = 0; k < ticks; ++k) r = f.apply(agents);
  return r;
}

}  // namespace

// ---- planned flight is never pushed

TEST(CollisionPush, FormationSpacingIsNotPushed) {   // spacing 0.60 m, line and circle, also while a wave moves them
  CollisionFilter f(params(), RADIUS, DT);
  const auto r = run(f, {hover({0.0, 0.0, 1.0}, {0.0, 0.0, 0.3}), hover({0.60, 0.0, 1.0}, {0.0, 0.0, -0.3})});
  EXPECT_FALSE(r[0].pushed);
  EXPECT_FALSE(r[1].pushed);
  EXPECT_NEAR((r[0].velocity - Vec3(0.0, 0.0, 0.3)).norm(), 0.0, 1e-9);
}

TEST(CollisionPush, PlannerClearanceIsNotPushed) {   // the closest the planner goes: centre 0.35 m (min_gap 0.15), minus 4 cm hover wobble
  CollisionFilter f(params(), RADIUS, DT);
  const auto r = run(f, {hover({0.0, 0.0, 1.0}), hover({0.31, 0.0, 1.0})});
  EXPECT_FALSE(r[0].pushed);
  EXPECT_FALSE(r[1].pushed);
}

TEST(CollisionPush, OtherLayerIsNotPushed) {   // formation layers are >= 0.40 m apart in z: a drone passing above another is left alone
  CollisionFilter f(params(), RADIUS, DT);
  const auto r = run(f, {hover({0.0, 0.0, 0.6}), hover({0.15, 0.0, 1.0})});
  EXPECT_FALSE(r[0].pushed);
  EXPECT_FALSE(r[1].pushed);
}

TEST(CollisionPush, DisabledDoesNothing) {
  CollisionFilterParams p = params();
  p.push_enabled = false;
  CollisionFilter f(p, RADIUS, DT);
  const auto r = run(f, {hover({0.0, 0.0, 1.0}), hover({0.22, 0.0, 1.0})});
  EXPECT_FALSE(r[0].pushed);
  EXPECT_FALSE(r[1].pushed);
}

// ---- something brings a drone in

TEST(CollisionPush, BothDronesArePushedApart) {   // centre 0.25 m = surface gap 0.05 m: half of push_speed each, opposite ways
  CollisionFilter f(params(), RADIUS, DT);
  const auto r = run(f, {hover({0.0, 0.0, 1.0}), hover({0.25, 0.0, 1.0})});
  ASSERT_TRUE(r[0].pushed);
  ASSERT_TRUE(r[1].pushed);
  EXPECT_NEAR(r[0].push.x(), -0.25, 1e-9);
  EXPECT_NEAR(r[1].push.x(), 0.25, 1e-9);
  EXPECT_NEAR(r[0].push.z(), 0.0, 1e-12);   // horizontal only: never toward the floor or the ceiling
  EXPECT_EQ(r[0].push_from, 1);
  EXPECT_NEAR(r[0].push_gap, 0.05, 1e-9);
  EXPECT_LT(r[0].velocity.x(), 0.0);        // the setpoints really move them apart
  EXPECT_GT(r[1].velocity.x(), 0.0);
}

TEST(CollisionPush, HandPushedNeighbourMovesTheOtherOneAway) {   // drone1 shoved toward hovering drone2: drone2 must get out of the way
  CollisionFilter f(params(), RADIUS, DT);
  // drone1 is held by a hand (its measured speed toward drone2 is what the hand does, its setpoint is braked to nothing)
  CollisionAgent d1 = hover({0.0, 0.0, 1.0});
  d1.measured = Vec3(0.3, 0.0, 0.0);
  const auto r = run(f, {d1, hover({0.27, 0.02, 1.0})});
  ASSERT_TRUE(r[1].pushed);
  EXPECT_GT(r[1].velocity.x(), 0.1);   // away from drone1
}

TEST(CollisionPush, OverlapIsCappedAtPushSpeed) {   // props already touching / overlapping, two neighbours: never faster than push_speed
  CollisionFilter f(params(), RADIUS, DT);
  const auto r = run(f, {hover({0.0, 0.0, 1.0}), hover({0.15, 0.0, 1.0}), hover({0.0, 0.15, 1.0})});
  ASSERT_TRUE(r[0].pushed);
  EXPECT_NEAR(r[0].push.norm(), 0.5, 1e-9);
  EXPECT_LT(r[0].push.x(), 0.0);
  EXPECT_LT(r[0].push.y(), 0.0);
}

TEST(CollisionPush, OnlyControlledTrackedDronesArePushed) {   // a drone on the floor / not flown, or with stale odometry, is left alone
  CollisionFilter f(params(), RADIUS, DT);
  CollisionAgent ground = hover({0.25, 0.0, 1.0});
  ground.controlled = false;
  CollisionAgent stale = hover({0.0, -0.25, 1.0});
  stale.stale = true;
  const auto r = run(f, {hover({0.0, 0.0, 1.0}), ground, stale});
  EXPECT_TRUE(r[0].pushed);   // the flown drone is pushed away from both
  EXPECT_FALSE(r[1].pushed);
  EXPECT_FALSE(r[2].pushed);
}
