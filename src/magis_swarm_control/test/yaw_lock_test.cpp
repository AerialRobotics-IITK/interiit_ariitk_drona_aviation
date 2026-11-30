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

TEST(YawLock, LockedHoldsTheHeadingOfActivateNotRefYaw) {
  LowLevelController c(params(true));
  c.activate(drone(1.2), 0.0);
  EXPECT_NEAR(c.lockedYaw(), 1.2, 1e-12);
  const auto o = c.update(drone(1.2), hover(0.0), 0.0, 0.02);   // the high level asks for 0 rad: ignored
  EXPECT_EQ(o.command.yaw_us, STICK_CENTRE);                     // already on the locked heading: no turn
  EXPECT_NEAR(o.debug.yaw_deg, 1.2 * 180.0 / M_PI, 1e-9);
}

TEST(YawLock, LockedCorrectsDriftBackToTheLockedHeading) {
  LowLevelController c(params(true));
  c.activate(drone(1.2), 0.0);
  const auto o = c.update(drone(1.0), hover(0.0), 0.0, 0.02);   // drifted 0.2 rad clockwise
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
