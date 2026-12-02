// XY separation guard (safety/separation_guard.hpp): S-curve brake from min_xy, dead band, height rule, move-apart targets.
#include <gtest/gtest.h>

#include <cmath>

#include "magis_swarm_control/safety/separation_guard.hpp"

using namespace magis_swarm_control;

namespace {

SeparationGuardParams params() {   // = config/safety.yaml separation_guard
  SeparationGuardParams p;
  p.enabled = true;
  p.min_xy = 0.40;
  p.firm_xy = 0.35;
  p.clear_xy = 0.45;
  p.separate_to_xy = 0.42;
  p.same_layer_dz = 0.10;
  p.release_dz = 0.15;
  p.a_gentle = 1.0;
  p.a_firm = 2.0;
  p.a_max = 3.0;
  p.stop_xy = 0.28;
  p.max_jerk = 10.0;
  p.lag = 0.35;
  p.on_speed = 0.06;
  p.speed_filter = 0.20;
  p.stale_speed = 0.10;
  p.separate_speed = 0.10;
  p.separate_accel = 0.10;
  p.separate_after = 0.5;
  p.rest_speed = 0.05;
  p.settle_time = 1.0;
  p.pause_timeout = 15.0;
  p.wave_restarts = 1;
  p.goto_resumes = 1;
  p.emergency_enabled = true;
  p.emergency_xy = 0.20;
  p.emergency_speed = 0.10;
  p.emergency_persist = 0.1;
  return p;
}

CollisionAgent agent(const Vec3& p, const Vec3& v, bool controlled = true) {
  CollisionAgent a;
  a.position = p;
  a.velocity = v;
  a.measured = v;
  a.has_measured = true;
  a.valid = true;
  a.controlled = controlled;
  return a;
}

constexpr double DT = 0.02;

// ideal drones (they fly exactly the guarded velocity): drone 0 flies at drone 1 at `speed` from 0.60 m; the closest distance reached.
// optional: the largest deceleration, the largest jerk and the largest deceleration while still at or above firm_xy (0.35)
double closestFrom(double speed, double* braked_at, double* max_decel = nullptr, double* max_jerk = nullptr,
                   double* decel_above_firm = nullptr) {
  SeparationGuard g(params(), DT);
  std::vector<CollisionAgent> a = {agent(Vec3(0.0, 0.0, 1.0), Vec3(speed, 0.0, 0.0)), agent(Vec3(0.60, 0.0, 1.0), Vec3::Zero())};
  double closest = 1e9;
  *braked_at = -1.0;
  double v_prev = speed, a_prev = 0.0;
  if (max_decel) *max_decel = 0.0;
  if (max_jerk) *max_jerk = 0.0;
  if (decel_above_firm) *decel_above_firm = 0.0;
  for (int k = 0; k < 500; ++k) {
    const auto r = g.apply(a);
    const double d = SeparationGuard::xy(a[0].position, a[1].position);
    if (r[0].velocity.x() < speed - 1e-9 && *braked_at < 0.0) *braked_at = d;
    const double acc = (v_prev - r[0].velocity.x()) / DT;
    if (max_decel) *max_decel = std::max(*max_decel, acc);
    if (max_jerk && k > 0) *max_jerk = std::max(*max_jerk, std::fabs(acc - a_prev) / DT);
    if (decel_above_firm && d >= 0.35) *decel_above_firm = std::max(*decel_above_firm, acc);
    v_prev = r[0].velocity.x();
    a_prev = acc;
    a[0].position += r[0].velocity * DT;
    a[0].measured = r[0].velocity;
    closest = std::min(closest, SeparationGuard::xy(a[0].position, a[1].position));
  }
  return closest;
}

}  // namespace

TEST(SeparationGuard, BrakeStartsAtMinXyAndComesToRest) {
  for (double v : {0.10, 0.25, 0.40}) {
    double braked_at = 0.0;
    const double closest = closestFrom(v, &braked_at);
    SeparationGuard g(params(), DT);
    const double start = g.brakeStart(v, 0.0);   // 0.40 for a slow drone, further out for a fast one
    EXPECT_LE(braked_at, start + 1e-9) << "speed " << v;            // never before its brake start
    EXPECT_GT(braked_at, start - v * DT - 1e-9) << "speed " << v;   // within one tick of it
    EXPECT_GT(closest, 0.28 - 0.01) << "speed " << v;                // an ideal drone (no lag) stops by stop_xy
    EXPECT_LT(closest, start) << "speed " << v;   // (a real drone goes deeper by its reaction lag: the start allows for that)
  }
}

// the brake start: min_xy for a slow drone, earlier for a fast one or two drones closing head-on
TEST(SeparationGuard, BrakeStartDependsOnSpeed) {
  SeparationGuard g(params(), DT);
  EXPECT_NEAR(g.brakeStart(0.05, 0.0), 0.40, 1e-9);
  EXPECT_NEAR(g.brakeStart(0.10, 0.0), 0.40, 1e-9);
  EXPECT_GT(g.brakeStart(0.40, 0.0), 0.45);
  EXPECT_GT(g.brakeStart(0.25, 0.25), g.brakeStart(0.25, 0.0) + 0.05);   // head-on: both travels count
  EXPECT_NEAR(g.brakeStart(0.40, 0.0), 0.28 + g.travel(0.40), 1e-9);
}

// head-on, ideal drones (no lag) both at 0.30 m/s: both brake early enough and stop apart, never near the emergency line
TEST(SeparationGuard, HeadOnBothStopAboveStopXy) {
  SeparationGuard g(params(), DT);
  std::vector<CollisionAgent> a = {agent(Vec3(0.0, 0.0, 1.0), Vec3(0.30, 0.0, 0.0)), agent(Vec3(0.90, 0.0, 1.0), Vec3(-0.30, 0.0, 0.0))};
  double closest = 1e9;
  for (int k = 0; k < 500; ++k) {
    const auto r = g.apply(a);
    for (int i = 0; i < 2; ++i) {
      a[i].position += r[i].velocity * DT;
      a[i].measured = r[i].velocity;
    }
    closest = std::min(closest, SeparationGuard::xy(a[0].position, a[1].position));
  }
  EXPECT_GT(closest, 0.28);
  EXPECT_LT(closest, SeparationGuard(params(), DT).brakeStart(0.30, 0.30));
}

// the brake is an S-curve: no step in the deceleration (jerk limited), gentle (<= a_gentle) above firm_xy, firmer below it
TEST(SeparationGuard, SmoothGentleThenFirm) {
  double braked_at = 0.0, max_decel = 0.0, max_jerk = 0.0, above = 0.0;
  const double closest = closestFrom(0.30, &braked_at, &max_decel, &max_jerk, &above);
  EXPECT_LE(above, 1.0 + 1e-6);          // gentle between 40 and 35 cm
  EXPECT_GT(max_decel, 0.5);             // it does brake
  EXPECT_LE(max_decel, 2.0 + 1e-6);      // a_firm is enough: a_max not used
  EXPECT_LE(max_jerk, 1.15 * 10.0);      // never a jolt (max_jerk; the last 20 ms step of the fade a little above it)
  EXPECT_GT(closest, 0.28);
}

// a fast approach: the brake goes above a_firm (up to a_max) so it still stops by stop_xy, smoothly
TEST(SeparationGuard, FastApproachBrakesHarderNotLanding) {
  for (double v : {0.40, 0.50, 0.60}) {
    double braked_at = 0.0, max_decel = 0.0, max_jerk = 0.0;
    const double closest = closestFrom(v, &braked_at, &max_decel, &max_jerk);
    EXPECT_GT(closest, 0.25) << v;              // an ideal drone stops near stop_xy, well above the 0.20 emergency line
    EXPECT_LE(max_decel, 3.0 + 1e-6) << v;      // never above a_max
    EXPECT_LE(max_jerk, 1.15 * 10.0) << v;
  }
  double b = 0.0, dec = 0.0;
  closestFrom(0.60, &b, &dec);
  EXPECT_GT(b, 0.50);                           // 0.60 m/s: the brake starts well before 0.40 ...
  EXPECT_LE(dec, 2.0 + 1e-6);                   // ... so a_firm is enough
}

TEST(SeparationGuard, BrakingFromTheTickItCrossesClosingIn) {
  SeparationGuard g(params(), DT);
  // the command is already small (0.02 m/s), but the drone still moves at 0.20 m/s (measured): the brake starts from that speed
  CollisionAgent a0 = agent(Vec3(0.0, 0.0, 1.0), Vec3(0.02, 0.0, 0.0));
  a0.measured = Vec3(0.20, 0.0, 0.0);
  const auto r = g.apply({a0, agent(Vec3(0.399, 0.0, 1.0), Vec3::Zero())});
  EXPECT_TRUE(r[0].braking);
  EXPECT_FALSE(r[0].limited);   // the ramp (from 0.20) is above the command yet
}

// dead band: hover wobble inside min_xy (XY speed flipping +-0.04 m/s, z bobbing at 0.3 m/s) never starts a brake
TEST(SeparationGuard, HoverWobbleIsIgnored) {
  SeparationGuard g(params(), DT);
  for (int k = 0; k < 500; ++k) {
    const double s = (k / 10) % 2 ? 0.04 : -0.04;
    const auto r = g.apply({agent(Vec3(0.0, 0.0, 1.0), Vec3(s, 0.0, 0.3)), agent(Vec3(0.37, 0.0, 1.0), Vec3(-s, 0.0, -0.3))});
    ASSERT_FALSE(r[0].braking) << k;
    ASSERT_FALSE(r[1].braking) << k;
    ASSERT_FALSE(r[0].limited) << k;
  }
}

// a slow steady creep under the dead band is stopped below firm_xy (half the dead band there)
TEST(SeparationGuard, SlowCreepStoppedBelowFirmXy) {
  SeparationGuard g(params(), DT);
  std::vector<CollisionAgent> a = {agent(Vec3(0.0, 0.0, 1.0), Vec3(0.05, 0.0, 0.0)), agent(Vec3(0.45, 0.0, 1.0), Vec3::Zero())};
  double closest = 1e9, started = -1.0;
  for (int k = 0; k < 1000; ++k) {
    const auto r = g.apply(a);
    const double d = SeparationGuard::xy(a[0].position, a[1].position);
    if (r[0].braking && started < 0.0) started = d;
    a[0].position += r[0].velocity * DT;
    a[0].measured = r[0].velocity;
    closest = std::min(closest, d);
  }
  EXPECT_LT(started, 0.35);
  EXPECT_GT(started, 0.34);
  EXPECT_GT(closest, 0.33);
}

TEST(SeparationGuard, NothingOutsideTheBrakeStart) {
  SeparationGuard g(params(), DT);
  // slow (0.08 m/s) at 41 cm: outside min_xy, nothing
  auto r = g.apply({agent(Vec3(0.0, 0.0, 1.0), Vec3(0.08, 0.0, 0.0)), agent(Vec3(0.41, 0.0, 1.0), Vec3::Zero())});
  EXPECT_FALSE(r[0].braking);
  EXPECT_NEAR(r[0].velocity.x(), 0.08, 1e-12);
  // fast (0.30 m/s) just outside its own brake start: nothing either
  SeparationGuard g2(params(), DT);
  const double start = g2.brakeStart(0.30, 0.0);
  r = g2.apply({agent(Vec3(0.0, 0.0, 1.0), Vec3(0.30, 0.0, 0.0)), agent(Vec3(start + 0.01, 0.0, 1.0), Vec3::Zero())});
  EXPECT_FALSE(r[0].braking);
  EXPECT_NEAR(r[0].velocity.x(), 0.30, 1e-12);
}

TEST(SeparationGuard, MovingApartIsNotLimited) {
  SeparationGuard g(params(), DT);
  const auto r = g.apply({agent(Vec3(0.0, 0.0, 1.0), Vec3(-0.3, 0.1, 0.0)), agent(Vec3(0.30, 0.0, 1.0), Vec3::Zero())});
  EXPECT_FALSE(r[0].braking);
  EXPECT_NEAR(r[0].velocity.x(), -0.3, 1e-12);
  EXPECT_NEAR(r[0].velocity.y(), 0.1, 1e-12);
}

TEST(SeparationGuard, InsideMinXyNoClosingAfterTheRamp) {
  SeparationGuard g(params(), DT);
  std::vector<CollisionAgent> a = {agent(Vec3(0.0, 0.0, 1.0), Vec3(0.2, 0.15, 0.0)), agent(Vec3(0.35, 0.0, 1.0), Vec3::Zero())};
  std::vector<GuardDrone> r;
  for (int k = 0; k < 50; ++k) r = g.apply(a);   // positions kept: the ramp runs out
  EXPECT_NEAR(r[0].velocity.x(), 0.0, 1e-9);   // the closing part is gone ...
  EXPECT_NEAR(r[0].velocity.y(), 0.15, 1e-9);  // ... the sideways part is kept
  EXPECT_EQ(r[0].nearest, 1);
}

TEST(SeparationGuard, OtherLayerIgnored) {
  SeparationGuard g(params(), DT);
  const auto r = g.apply({agent(Vec3(0.0, 0.0, 1.0), Vec3(0.3, 0.0, 0.0)), agent(Vec3(0.30, 0.0, 1.11), Vec3::Zero())});
  EXPECT_FALSE(r[0].braking);   // 11 cm apart in height: another plane
  EXPECT_TRUE(g.closePairs().empty());
  std::vector<GuardDrone> r2;
  for (int k = 0; k < 10; ++k)
    r2 = g.apply({agent(Vec3(0.0, 0.0, 1.0), Vec3(0.3, 0.0, 0.0)), agent(Vec3(0.30, 0.0, 1.08), Vec3::Zero())});
  EXPECT_TRUE(r2[0].braking);   // 8 cm apart in height: same layer
}

TEST(SeparationGuard, BothClosingBothBrake) {
  SeparationGuard g(params(), DT);
  std::vector<CollisionAgent> a = {agent(Vec3(0.0, 0.0, 1.0), Vec3(0.2, 0.0, 0.0)), agent(Vec3(0.39, 0.0, 1.0), Vec3(-0.2, 0.0, 0.0))};
  std::vector<GuardDrone> r;
  for (int k = 0; k < 50; ++k) r = g.apply(a);
  EXPECT_NEAR(r[0].velocity.x(), 0.0, 1e-9);
  EXPECT_NEAR(r[1].velocity.x(), 0.0, 1e-9);
}

TEST(SeparationGuard, UnsteeredNeighbourIsAvoidedByTheOther) {
  SeparationGuard g(params(), DT);
  // drone 1 is released (not controlled) and drifts at drone 0 at 0.2 m/s: drone 0 backs away once its own ramp has ended
  std::vector<CollisionAgent> a = {agent(Vec3(0.0, 0.0, 1.0), Vec3::Zero()), agent(Vec3(0.38, 0.0, 1.0), Vec3(-0.2, 0.0, 0.0), false)};
  std::vector<GuardDrone> r;
  for (int k = 0; k < 50; ++k) r = g.apply(a);   // once its ramp has run out
  EXPECT_LT(r[0].velocity.x(), -0.19);
  // a stale neighbour counts as stale_speed toward it
  a[1].stale = true;
  a[1].velocity = Vec3::Zero();
  SeparationGuard g2(params(), DT);
  std::vector<GuardDrone> r2;
  for (int k = 0; k < 50; ++k) r2 = g2.apply(a);
  EXPECT_NEAR(r2[0].velocity.x(), -0.10, 1e-9);
}

TEST(SeparationGuard, ThreeInALineMiddleHeldByBoth) {
  SeparationGuard g(params(), DT);
  std::vector<CollisionAgent> a = {agent(Vec3(0.0, 0.0, 1.0), Vec3::Zero()), agent(Vec3(0.35, 0.0, 1.0), Vec3(0.3, 0.0, 0.0)),
                                   agent(Vec3(0.70, 0.0, 1.0), Vec3::Zero())};
  std::vector<GuardDrone> r;
  for (int k = 0; k < 50; ++k) r = g.apply(a);
  EXPECT_NEAR(r[1].velocity.x(), 0.0, 1e-9);
  a[1].velocity = Vec3(-0.3, 0.0, 0.0);
  for (int k = 0; k < 50; ++k) r = g.apply(a);
  EXPECT_NEAR(r[1].velocity.x(), 0.0, 1e-9);
}

TEST(SeparationGuard, DisabledChangesNothing) {
  SeparationGuardParams p = params();
  p.enabled = false;
  SeparationGuard g(p, DT);
  const auto r = g.apply({agent(Vec3(0.0, 0.0, 1.0), Vec3(0.3, 0.0, 0.0)), agent(Vec3(0.30, 0.0, 1.0), Vec3::Zero())});
  EXPECT_NEAR(r[0].velocity.x(), 0.3, 1e-12);
  EXPECT_FALSE(r[0].braking);
}

TEST(SeparationGuardPush, BothMoveHalfEachAboutTheMiddle) {
  SeparationGuard g(params(), DT);
  const CameraView no_view{CameraViewParams{}};
  Vec3 ta, tb;
  const Vec3 pa(0.0, 0.0, 1.0), pb(0.34, 0.0, 1.05);
  ASSERT_TRUE(g.pushTargets(pa, pa, true, pb, pb, true, no_view, 0.35, 0.5, 1.25, &ta, &tb));
  EXPECT_NEAR(SeparationGuard::xy(ta, tb), 0.42, 1e-9);
  EXPECT_NEAR(0.5 * (ta.x() + tb.x()), 0.17, 1e-9);
  EXPECT_LT(ta.x(), pa.x());   // a moves away from b
  EXPECT_GT(tb.x(), pb.x());
  EXPECT_NEAR(ta.z(), 1.0, 1e-9);   // own reference heights kept
  EXPECT_NEAR(tb.z(), 1.05, 1e-9);
}

TEST(SeparationGuardPush, OnlyOneSteerable) {
  SeparationGuard g(params(), DT);
  const CameraView no_view{CameraViewParams{}};
  Vec3 ta, tb;
  const Vec3 pa(0.0, 0.0, 1.0), pb(0.0, 0.30, 1.0);
  ASSERT_TRUE(g.pushTargets(pa, pa, false, pb, pb, true, no_view, 0.35, 0.5, 1.25, &ta, &tb));
  EXPECT_NEAR(tb.y(), 0.42, 1e-9);
  // the other drone is already moving away (its hold point 0.50 m off): nothing to push
  EXPECT_FALSE(g.pushTargets(pa, Vec3(0.0, -0.20, 1.0), true, pb, pb, false, no_view, 0.35, 0.5, 1.25, &ta, &tb));
  EXPECT_NEAR(ta.y(), 0.0, 1e-9);   // untouched
}

TEST(SeparationGuardPush, ReferencesAlreadyApartNoPush) {
  SeparationGuard g(params(), DT);
  const CameraView no_view{CameraViewParams{}};
  Vec3 ta, tb;
  // the drones wobbled to 0.38 m but their hold points are 0.50 m apart: the position loop separates them
  EXPECT_FALSE(g.pushTargets(Vec3(0.0, 0.0, 1.0), Vec3(-0.05, 0.0, 1.0), true, Vec3(0.38, 0.0, 1.0), Vec3(0.45, 0.0, 1.0), true, no_view, 0.35,
                             0.5, 1.25, &ta, &tb));
  EXPECT_FALSE(g.pushTargets(Vec3(0.0, 0.0, 1.0), Vec3(0.0, 0.0, 1.0), false, Vec3(0.3, 0.0, 1.0), Vec3(0.3, 0.0, 1.0), false, no_view, 0.35,
                             0.5, 1.25, &ta, &tb));
}

TEST(SeparationGuard, StopDistanceForTheLog) {
  SeparationGuard g(params(), DT);
  // lag 0.35 s + S-curve, printed at start: from 0.40 at 0.10 m/s -> rest about 0.36 m apart; faster ones stop deeper, but the
  // adaptive brake keeps them shallower than with a_firm alone
  EXPECT_NEAR(g.stopDistance(0.10), 0.044, 0.005);
  EXPECT_LT(g.stopDistance(0.10), g.stopDistance(0.25));
  EXPECT_LT(g.stopDistance(0.25), g.stopDistance(0.40));
  SeparationGuardParams p = params();
  p.a_max = p.a_firm;   // no adaptive part
  SeparationGuard fixed(p, DT);
  EXPECT_LT(g.stopDistance(0.70), fixed.stopDistance(0.70) - 0.003);   // fast: a_max shortens the stop
  EXPECT_NEAR(g.stopDistance(0.40), fixed.stopDistance(0.40), 0.002);   // up to 0.40 m/s the lag decides, not a_max
  EXPECT_EQ(g.stopDistance(0.0), 0.0);
}

// horizontal only (operator decision 2 Dec 2026): neither the guard nor the collision filter ever changes a drone's z velocity, and a
// push apart never changes a drone's height
TEST(HorizontalOnly, GuardBrakeKeepsZVelocity) {
  SeparationGuard g(params(), DT);
  std::vector<GuardDrone> r;
  for (int k = 0; k < 50; ++k)
    r = g.apply({agent(Vec3(0.0, 0.0, 1.0), Vec3(0.3, 0.0, 0.25)), agent(Vec3(0.35, 0.0, 1.03), Vec3::Zero())});
  EXPECT_NEAR(r[0].velocity.x(), 0.0, 1e-9);
  EXPECT_NEAR(r[0].velocity.z(), 0.25, 1e-12);
}

TEST(HorizontalOnly, PushKeepsHeightsEvenOutsideZRange) {
  SeparationGuard g(params(), DT);
  const CameraView no_view{CameraViewParams{}};
  Vec3 ta, tb;
  ASSERT_TRUE(g.pushTargets(Vec3(0.0, 0.0, 0.40), Vec3(0.0, 0.0, 0.40), true, Vec3(0.3, 0.0, 0.42), Vec3(0.3, 0.0, 0.42), true, no_view,
                            0.35, 0.5, 1.25, &ta, &tb));
  EXPECT_NEAR(ta.z(), 0.40, 1e-12);   // below z_min 0.5, still not moved up
  EXPECT_NEAR(tb.z(), 0.42, 1e-12);
}

TEST(HorizontalOnly, CollisionFilterNoVerticalBrake) {
  CollisionFilterParams c{};
  c.enabled = true;
  c.vertical_enabled = false;
  c.target_gap = 0.04; c.stop_margin = 0.04; c.z_stop_margin = 0.12; c.z_tau = 0.3; c.z_t_delay = 0.3;
  c.a_brake = 2.0; c.max_jerk = 10.0; c.tau = 0.15; c.t_delay = 0.35; c.approach_fraction = 0.5; c.neighbour_accel = 0.5;
  c.stale_speed = 0.1; c.passes = 5; c.retreat_enabled = false; c.retreat_after = 1.0; c.retreat_distance = 0.45; c.block_min_change = 0.03;
  CollisionFilter f(c, 0.10, DT);
  // drone 0 straight below drone 1 (0.05 m apart in XY) climbing at it at 0.4 m/s
  std::vector<CollisionResult> r;
  for (int k = 0; k < 20; ++k) r = f.apply({agent(Vec3(0.0, 0.0, 0.8), Vec3(0.0, 0.0, 0.4)), agent(Vec3(0.05, 0.0, 1.05), Vec3::Zero())});
  EXPECT_NEAR(r[0].velocity.z(), 0.4, 1e-12);
  c.vertical_enabled = true;   // the old behaviour would brake it
  CollisionFilter f2(c, 0.10, DT);
  for (int k = 0; k < 20; ++k) r = f2.apply({agent(Vec3(0.0, 0.0, 0.8), Vec3(0.0, 0.0, 0.4)), agent(Vec3(0.05, 0.0, 1.05), Vec3::Zero())});
  EXPECT_LT(r[0].velocity.z(), 0.4);
}

// height rule with hysteresis: start within same_layer_dz (0.10), let go only above release_dz (0.15)
TEST(SeparationGuard, HeightHysteresis) {
  SeparationGuardParams p = params();
  p.same_layer_dz = 0.10;
  p.release_dz = 0.15;
  SeparationGuard g(p, DT);
  auto run = [&](double dz) {
    return g.apply({agent(Vec3(0.0, 0.0, 1.0), Vec3(0.3, 0.0, 0.0)), agent(Vec3(0.39, 0.0, 1.0 + dz), Vec3::Zero())});
  };
  EXPECT_FALSE(run(0.12)[0].braking);   // 12 cm apart in height: no start
  EXPECT_TRUE(run(0.08)[0].braking);    // within 10 cm: the brake starts
  EXPECT_TRUE(run(0.13)[0].braking);    // bobbed to 13 cm: still braking (below 15)
  EXPECT_FALSE(run(0.16)[0].braking);   // more than 15 cm apart: let go
  EXPECT_FALSE(run(0.12)[0].braking);   // and only a new start within 10 cm brakes again
}
