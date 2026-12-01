// Unit tests of low_level.yaw_lock (low_level_controller.yaml). No ROS.
// true: the heading at activate() is held, whatever the high level's ref.yaw says; false: no yaw control, yaw stick centred.
#include <gtest/gtest.h>

#include <cmath>

#include "magis_swarm_control/low_level_controller/attitude.hpp"
#include "magis_swarm_control/low_level_controller/low_level_controller.hpp"

using namespace magis_swarm_control;

namespace {

LowLevelParams params(bool yaw_lock) {
  LowLevelParams p{};
  p.yaw_lock = yaw_lock;
  p.pos_kp_xy = 1.0; p.pos_kp_z = 1.5; p.pos_kd_z = 0.6; p.max_vel_xy = 1.0; p.max_vel_z = 0.5;
  p.vel_kp_xy = 2.0; p.vel_d_lpf_hz = 10.0; p.vel_i_max = 3.0; p.max_accel_xy = 4.0; p.max_accel_slew = 20.0;
  p.max_tilt_deg = 20.0; p.stick_per_deg = 14.0;
  p.yaw_kp = 1.5; p.max_yaw_rate = 1.0; p.stick_per_rad_s = 375.0;
  p.stick_per_mps_z = 1100.0;
  return p;
}

DroneState drone(double yaw) {
  DroneState s;
  s.name = "drone1";
  s.position = Vec3(0.0, 0.0, 1.0);
  s.yaw = yaw;
  return s;
}

DesiredState hover(double ref_yaw) {
  DesiredState d;
  d.valid = true;
  d.stamp = 0.0;
  d.ref.position = Vec3(0.0, 0.0, 1.0);
  d.ref.yaw = ref_yaw;
  return d;
}

}  // namespace

TEST(YawLock, LockedHoldsPlusXWhateverTheHeadingAtActivate) {   // yaw_lock_heading_deg 0: every drone faces +x
  LowLevelController c(params(true));
  c.activate(drone(1.2), 0.0);                                    // put down at 69 deg
  EXPECT_NEAR(c.lockedYaw(), 0.0, 1e-12);
  const auto o = c.update(drone(0.0), hover(0.7), 0.0, 0.02);    // on +x; the high level asks for 0.7 rad: ignored
  EXPECT_EQ(o.command.yaw_us, STICK_CENTRE);                      // already on the locked heading: no turn
}

TEST(YawLock, ADroneAtAnotherHeadingTurnsToPlusX) {
  LowLevelController c(params(true));
  c.activate(drone(1.2), 0.0);
  const auto o = c.update(drone(1.2), hover(0.0), 0.0, 0.02);    // 1.2 rad counter-clockwise of +x
  EXPECT_GT(o.command.yaw_us, STICK_CENTRE);                      // clockwise turn back (stick + = clockwise)
  EXPECT_NEAR(o.debug.yaw_rate_deg_s, -1.0 * 180.0 / M_PI, 1e-6);   // 1.5 x -1.2 rad/s, cut at max_yaw_rate 1.0
}

TEST(YawLock, TheHeadingIsConfigurable) {
  LowLevelParams p = params(true);
  p.yaw_lock_heading_deg = 90.0;                                  // nose along +y
  LowLevelController c(p);
  c.activate(drone(0.0), 0.0);
  EXPECT_NEAR(c.lockedYaw(), M_PI / 2, 1e-12);
}

TEST(YawLock, LockedCorrectsDriftBackToTheLockedHeading) {
  LowLevelController c(params(true));
  c.activate(drone(0.0), 0.0);
  const auto o = c.update(drone(-0.2), hover(0.0), 0.0, 0.02);   // drifted 0.2 rad clockwise of +x
  EXPECT_LT(o.command.yaw_us, STICK_CENTRE);                     // counter-clockwise turn back (stick + = clockwise)
  EXPECT_NEAR(o.debug.yaw_rate_deg_s, 1.5 * 0.2 * 180.0 / M_PI, 1e-6);
}

TEST(YawLock, UnlockedNeverMovesTheYawStick) {
  LowLevelController c(params(false));
  c.activate(drone(1.2), 0.0);
  for (double yaw : {1.2, 0.0, -2.5, 3.0}) {
    const auto o = c.update(drone(yaw), hover(0.0), 0.0, 0.02);
    EXPECT_EQ(o.command.yaw_us, STICK_CENTRE);
    EXPECT_EQ(o.debug.yaw_rate_deg_s, 0.0);
  }
}

TEST(YawLock, UnlockedKeepsRollPitchInTheHeadingFrame) {
  LowLevelParams p = params(true);
  Attitude a(p);
  const Vec3 accel(1.0, 0.0, 0.0);   // world +x
  const auto steer = a.update(accel, M_PI / 2, 0.3, true);
  const auto free = a.update(accel, M_PI / 2, 0.3, false);
  EXPECT_EQ(steer.roll_us, free.roll_us);
  EXPECT_EQ(steer.pitch_us, free.pitch_us);
  EXPECT_EQ(free.yaw_us, STICK_CENTRE);
}

// take-off below low_level.yaw_lock_start_height (DesiredState::yaw_hold, set by the node): no turn yet, the yaw stick stays centred
TEST(YawLock, NoTurnWhileTheTakeOffIsBelowTheStartHeight) {
  LowLevelController c(params(true));
  c.activate(drone(1.2), 0.0);                                    // 69 deg from +x
  DesiredState d = hover(0.0);
  d.yaw_hold = true;
  const auto held = c.update(drone(1.2), d, 0.0, 0.02);
  EXPECT_EQ(held.command.yaw_us, STICK_CENTRE);
  EXPECT_EQ(held.debug.yaw_rate_deg_s, 0.0);
  d.yaw_hold = false;                                             // above the start height: the turn to +x begins
  const auto turning = c.update(drone(1.2), d, 0.02, 0.02);
  EXPECT_GT(turning.command.yaw_us, STICK_CENTRE);
}
