// the gentle return after a fault and the touchdown of a controlled landing (4 Dec 2026 flight). No ROS.
#include <gtest/gtest.h>

#include <cmath>

#include "magis_swarm_control/high_level_controller/high_level_controller.hpp"
#include "magis_swarm_control/low_level_controller/velocity_loop.hpp"
#include "magis_swarm_control/mission/touchdown.hpp"

using namespace magis_swarm_control;

TEST(Recovery, MovesSlowlyFromWhereTheDroneIsWithLimitedTilt) {
  SwarmControlParams p{};
  p.swarm.num_drones = 1;
  const SeparationChecker separation(p.safety, p.high_level.planner);
  HighLevelController high(p, separation);
  SwarmSnapshot snap;
  snap.drones.resize(1);
  const Vec3 from(0.74, 0.0, 1.2), to(0.62, 0.0, 1.1);
  snap.drones[0].position = from;
  high.startRecovery(0, from, to);
  auto d = high.step(snap, {}, 10.0)[0];
  EXPECT_NEAR((d.ref.position - from).norm(), 0.0, 1e-9);   // no step
  EXPECT_DOUBLE_EQ(d.ref.max_tilt_deg, 8.0);
  EXPECT_DOUBLE_EQ(d.ref.max_vel_xy, 0.25);
  Vec3 target;
  ASSERT_TRUE(high.recoveryTarget(0, &target));
  EXPECT_NEAR((target - to).norm(), 0.0, 1e-12);
  d = high.step(snap, {}, 11.9)[0];
  EXPECT_DOUBLE_EQ(d.ref.max_tilt_deg, 8.0);   // at least min_time
  high.step(snap, {}, 12.1);
  d = high.step(snap, {}, 12.2)[0];
  EXPECT_NEAR((d.ref.position - to).norm(), 0.0, 1e-9);
  EXPECT_DOUBLE_EQ(d.ref.max_tilt_deg, 0.0);   // full authority again
  EXPECT_FALSE(high.recoveryTarget(0, nullptr));
}

TEST(Recovery, TheTiltLimitHoldsExceptAgainstABrake) {
  LowLevelParams p{};
  p.pos_kp_xy = 1.0;
  p.max_vel_xy = 0.5;
  p.max_vel_z = 0.5;
  p.vel_kp_xy = 4.0;
  p.max_accel_xy = 4.0;
  p.max_accel_slew = 1000.0;
  p.max_tilt_deg = 20.0;
  DroneState s;
  s.velocity = Vec3(1.0, 0.0, 0.0);
  ReferencePoint ref;
  ref.max_tilt_deg = 8.0;
  const double limit = 9.80665 * std::tan(8.0 * M_PI / 180.0);
  VelocityLoop a(p);
  EXPECT_NEAR(a.update(s, ref, 0.02, nullptr).accel_sp.norm(), limit, 1e-6);
  VelocityLoop b(p);
  const Vec3 brake(-0.3, 0.0, 0.0);
  EXPECT_GT(b.update(s, ref, 0.02, &brake).accel_sp.norm(), limit + 0.5);
}

TEST(Touchdown, ADroneStandingAboveTheDisarmHeightIsFound) {
  LandStall s;
  double t = 0.0, z = 1.0;
  for (; z > 0.04; t += 0.02, z -= 0.004) ASSERT_FALSE(landingStalled(s, t, z, 0.03, 1.5));   // 0.2 m/s: never
  const double down = t;
  bool found = false;
  for (int i = 0; i < 150 && !found; ++i, t += 0.02) found = landingStalled(s, t, 0.04 + (i % 2 ? 0.01 : -0.01), 0.03, 1.5);
  EXPECT_TRUE(found);
  EXPECT_NEAR(t - down, 1.4, 0.3);
}

TEST(Touchdown, ZeroTimeIsOff) {
  LandStall s;
  EXPECT_FALSE(landingStalled(s, 0.0, 0.1, 0.03, 0.0));
  EXPECT_FALSE(landingStalled(s, 100.0, 0.1, 0.03, 0.0));
}
