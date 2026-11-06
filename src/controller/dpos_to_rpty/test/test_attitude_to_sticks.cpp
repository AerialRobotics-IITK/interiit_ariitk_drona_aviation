// Tests hardcode values ON PURPOSE: a test pins known inputs to known outputs.
#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include "dpos_to_rpty/attitude_to_sticks.hpp"

namespace ctl = drone::control;
using Eigen::Matrix3d;
using Eigen::Vector3d;

namespace
{
ctl::StickConfig cfg()
{
  ctl::StickConfig c{};
  c.center_us = 1500.0;
  c.min_us = 1000.0;
  c.max_us = 2000.0;
  c.tilt_us_per_deg = 14.0;
  c.max_tilt_deg = 12.0;
  c.yaw_us_per_radps = 375.0;
  c.yaw_kp = 1.0;
  c.max_yaw_rate_radps = 1.0;
  c.climb_us_per_mps = 430.0;
  c.climb_min_offset_us = 50.0;
  c.climb_deadband_mps = 0.03;
  c.z_kp = 1.0;
  c.max_climb_mps = 0.5;
  return c;
}

Matrix3d tilt(double deg, const Vector3d & axis)
{
  return Eigen::AngleAxisd(deg * ctl::kPi / 180.0, axis).toRotationMatrix();
}

ctl::Sticks run(const Matrix3d & R_d, double yaw_now = 0.0, double z = 1.0, double z_d = 1.0,
  double yaw_d = 0.0, double vz_d = 0.0)
{
  return ctl::compute_sticks(R_d, yaw_now, z, z_d, vz_d, yaw_d, cfg());
}
}  // namespace

TEST(Sticks, LevelHoverIsCentre) {
  const auto s = run(Matrix3d::Identity());
  EXPECT_NEAR(s.roll_us, 1500.0, 1e-6);
  EXPECT_NEAR(s.pitch_us, 1500.0, 1e-6);
  EXPECT_NEAR(s.throttle_us, 1500.0, 1e-6);
  EXPECT_NEAR(s.yaw_us, 1500.0, 1e-6);
}

TEST(Sticks, TiltForwardIsPositivePitch) {   // nose down 10 deg -> 1500 + 140
  const auto s = run(tilt(10.0, Vector3d::UnitY()));
  EXPECT_NEAR(s.pitch_us, 1640.0, 1e-6);
  EXPECT_NEAR(s.roll_us, 1500.0, 1e-6);
}

TEST(Sticks, TiltLeftIsNegativeRoll) {       // left side down 10 deg -> 1500 - 140
  const auto s = run(tilt(-10.0, Vector3d::UnitX()));
  EXPECT_NEAR(s.roll_us, 1360.0, 1e-6);
  EXPECT_NEAR(s.pitch_us, 1500.0, 1e-6);
}

TEST(Sticks, TiltIsRelativeToCurrentNose) {  // world tilt toward +x while facing +y = to the right
  const auto s = run(tilt(10.0, Vector3d::UnitY()), ctl::kPi / 2);
  EXPECT_NEAR(s.roll_us, 1640.0, 1e-6);
  EXPECT_NEAR(s.pitch_us, 1500.0, 1e-6);
}

TEST(Sticks, TiltIsClamped) {               // 20 deg asked, 12 deg max -> 1500 + 168
  EXPECT_NEAR(run(tilt(20.0, Vector3d::UnitY())).pitch_us, 1668.0, 1e-6);
}

TEST(Sticks, ClimbRateAndDeadband) {
  const Matrix3d I = Matrix3d::Identity();
  EXPECT_NEAR(run(I, 0.0, 1.0, 1.5).throttle_us, 1715.0, 1e-6);   // 0.5 m/s -> +215
  EXPECT_NEAR(run(I, 0.0, 1.0, 1.02).throttle_us, 1500.0, 1e-6);  // inside deadband
  EXPECT_NEAR(run(I, 0.0, 1.0, 1.05).throttle_us, 1550.0, 1e-6);  // min offset 50
  EXPECT_NEAR(run(I, 0.0, 1.0, 0.5).throttle_us, 1285.0, 1e-6);   // -0.5 m/s -> -215
}

TEST(Sticks, YawRateSignAndWrap) {
  const Matrix3d I = Matrix3d::Identity();
  EXPECT_NEAR(run(I, 0.0, 1.0, 1.0, 0.5).yaw_us, 1312.5, 1e-6);   // turn CCW -> stick < 1500
  EXPECT_NEAR(run(I, -3.0, 1.0, 1.0, 3.0).yaw_us, 1606.2, 0.1);   // shortest way round
}

TEST(Sticks, ClimbFeedforward) {
  const Matrix3d I = Matrix3d::Identity();
  EXPECT_NEAR(run(I, 0.0, 1.0, 1.0, 0.0, 0.2).throttle_us, 1586.0, 1e-6);  // on height, climbing 0.2
  EXPECT_NEAR(run(I, 0.0, 1.0, 1.1, 0.0, -0.1).throttle_us, 1500.0, 1e-6); // ff cancels error
  EXPECT_NEAR(run(I, 0.0, 1.0, 1.4, 0.0, 0.3).throttle_us, 1715.0, 1e-6);  // 0.7 clamped to 0.5
}

TEST(Sticks, ValidateRejectsBadConfig) {
  auto c = cfg();
  c.center_us = 2500.0;
  EXPECT_THROW(ctl::validate(c), std::invalid_argument);
  c = cfg();
  c.min_us = 0.0;   // would collide with rpty's "release"
  EXPECT_THROW(ctl::validate(c), std::invalid_argument);
  EXPECT_NO_THROW(ctl::validate(cfg()));
}
