// the wave's acceleration feed-forward must reach the low level: without it a circle is flown too wide
#include <gtest/gtest.h>

#include <cmath>

#include "magis_swarm_control/high_level_controller/high_level_controller.hpp"
#include "magis_swarm_control/low_level_controller/velocity_loop.hpp"

using namespace magis_swarm_control;

TEST(SoloWave, TheCircleSendsItsCentripetalAcceleration) {
  SwarmControlParams p{};
  p.swarm.num_drones = 1;
  p.mission.control_rate = 50.0;
  p.high_level.formation.centre = Vec3(0.0, 0.0, 1.0);
  p.high_level.planner.z_min = 0.5;
  p.high_level.planner.z_max = 1.25;
  p.swarm.arena.min = Vec3(-2.0, -2.0, 0.0);
  p.swarm.arena.max = Vec3(2.0, 2.0, 2.0);
  p.wave.solo_min_period = 3.0;
  p.wave.solo_min_radius = 0.15;
  p.wave.max_speed = 0.4;
  p.wave.ramp_time = 2.0;
  const SeparationChecker separation(p.safety, p.high_level.planner);
  HighLevelController high(p, separation);
  SwarmSnapshot snap;
  snap.drones.resize(1);
  snap.drones[0].position = Vec3(-1.0, 0.0, 1.0);
  high.setHold(0, Vec3(-1.0, 0.0, 1.0));
  std::string note;
  ASSERT_EQ(high.startSoloWave("circle", 0, 0.4, 8.0, 3, snap, 0.0, note), "");
  const double omega = 2.0 * M_PI / 8.0;
  const Vec3 centre(-0.6, 0.0, 1.0);
  DesiredState d;
  for (int i = 1; i <= 500; ++i) d = high.step(snap, {}, 0.02 * i)[0];   // 10 s: at constant speed
  const Vec3 in = centre - d.ref.position;
  EXPECT_NEAR(d.ref.acceleration.x(), omega * omega * in.x(), 1e-6);
  EXPECT_NEAR(d.ref.acceleration.y(), omega * omega * in.y(), 1e-6);
  EXPECT_NEAR(d.ref.acceleration.head<2>().norm(), omega * omega * 0.4, 1e-6);
}

// a formation move: the acceleration is the derivative of the velocity it sends
TEST(Transition, SendsTheDerivativeOfItsVelocity) {
  MoveGroup group;
  group.movers = {0};
  group.paths = {{Vec3(0.0, 0.0, 1.0), Vec3(0.8, 0.0, 1.0)}};
  TransitionParams tp{};
  tp.speed = 0.25;
  tp.accel = 0.25;
  const SynchronisedTransition tr(group, tp);
  const double h = 1e-5;
  for (double tau : {0.1, 0.3, 0.7, 0.9}) {
    const Vec3 dv = (tr.sample(0, tau + h, 1.0).velocity - tr.sample(0, tau - h, 1.0).velocity) / (2.0 * h * tr.T());
    EXPECT_NEAR((tr.sample(0, tau, 1.0).acceleration - dv).norm(), 0.0, 1e-5);
  }
}

// WAVE spin: the circle formation only turns; the next WAVE bobs again
TEST(SpinWave, TurnsTheRingAtFixedHeight) {
  SwarmControlParams p{};
  p.swarm.num_drones = 3;
  p.high_level.planner.z_min = 0.5;
  p.high_level.planner.z_max = 1.25;
  p.swarm.arena.min = Vec3(-2.0, -2.0, 0.0);
  p.swarm.arena.max = Vec3(2.0, 2.0, 2.0);
  p.low_level.max_vel_z = 0.5;
  p.wave.circle_mode = CircleMode::CONTINUOUS;
  p.wave.circle_tol = 0.2;
  p.wave.ramp_time = 2.0;
  p.wave.ring_omega = 0.5;
  p.wave.ring_laps = 2;
  p.wave.ring_amplitude = 0.15;
  p.wave.z_track_speed = 0.2;
  p.wave.z_phase_step = 2.094;
  p.wave.ring_max_radius = 1.5;
  p.wave.ring_max_amplitude = 1.0;
  p.wave.max_speed_xy = 0.8;
  p.wave.max_speed_z = 1.05;
  const SeparationChecker separation(p.safety, p.high_level.planner);
  HighLevelController high(p, separation);
  SwarmSnapshot snap;
  snap.drones.resize(3);
  const std::vector<DroneId> ids = {0, 1, 2};
  for (int i = 0; i < 3; ++i) {
    const double a = 2.0 * M_PI * i / 3.0;
    snap.drones[i].position = Vec3(0.4 * std::cos(a), 0.4 * std::sin(a), 1.0);
    high.setHold(i, snap.drones[i].position);
  }
  high.setSpinWave(1.0, 1);
  ASSERT_EQ(high.checkWave(WaveKind::CIRCULAR, ids, snap), "");
  ASSERT_EQ(high.startWave(ids, snap, 0.0), "");
  EXPECT_NEAR(high.waveDuration(), 2.0 * M_PI / 0.5 + 2.0, 1e-6);
  double turned = 0.0;
  for (int k = 1; k <= 400; ++k) {
    const auto d = high.step(snap, {}, 0.02 * k);
    for (int i = 0; i < 3; ++i) {
      EXPECT_NEAR(d[i].ref.position.z(), 1.0, 1e-9);
      EXPECT_NEAR(d[i].ref.velocity.z(), 0.0, 1e-9);
      EXPECT_NEAR(d[i].ref.position.head<2>().norm(), 0.4, 1e-9);
    }
    turned = std::max(turned, (d[0].ref.position - snap.drones[0].position).norm());
  }
  EXPECT_GT(turned, 0.5);
  high.setRingWave(1.0, 1.0, 3);
  EXPECT_DOUBLE_EQ(high.waveParams().ring_amplitude, 0.15);
  EXPECT_EQ(high.waveParams().ring_laps, 2);
}
