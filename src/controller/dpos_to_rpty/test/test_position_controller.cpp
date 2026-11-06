// Tests hardcode values ON PURPOSE: a test pins known inputs to known outputs.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>

#include "dpos_to_rpty/position_controller.hpp"

namespace ctl = drone::control;
using Eigen::Matrix3d;
using Eigen::Vector3d;

namespace
{
constexpr double kDeg = 180.0 / ctl::kPi;
const Vector3d Z = Vector3d::Zero();

ctl::Config test_config(double max_tilt_deg = 35.0)
{
  ctl::Config c{};
  c.mass_kg = 1.5;
  c.gravity_mps2 = 9.81;
  c.kp = Vector3d::Constant(6.0);
  c.kv = Vector3d::Constant(4.8);
  c.ka = Vector3d::Zero();
  c.min_thrust_n = 0.0;
  c.max_thrust_n = 30.0;
  c.max_tilt_rad = max_tilt_deg / kDeg;
  return c;
}

ctl::Command run(
  const Vector3d & p, const Vector3d & p_d, const Vector3d & a_d, double yaw_d,
  const Matrix3d & R = Matrix3d::Identity(), const ctl::Config & c = test_config())
{
  return ctl::compute(ctl::State{p, Z, R}, ctl::Setpoint{p_d, Z, a_d, yaw_d}, c);
}

void expect(const ctl::Command & c, double thrust_n, double roll, double pitch, double yaw)
{
  EXPECT_NEAR(c.thrust_n, thrust_n, 1e-3);
  EXPECT_NEAR(c.euler_rpy.x() * kDeg, roll, 1e-2);
  EXPECT_NEAR(c.euler_rpy.y() * kDeg, pitch, 1e-2);
  EXPECT_NEAR(c.euler_rpy.z() * kDeg, yaw, 1e-2);
  EXPECT_TRUE((c.attitude.transpose() * c.attitude).isApprox(Matrix3d::Identity(), 1e-9));
  EXPECT_NEAR(c.attitude.determinant(), 1.0, 1e-9);
}
}  // namespace

TEST(PositionController, Hover) {expect(run(Z, Z, Z, 0.0), 14.715, 0.0, 0.0, 0.0);}

TEST(PositionController, AccelerateForwardPitches) {
  expect(run(Z, Z, Vector3d(1, 0, 0), 0.0), 14.715, 0.0, 5.820, 0.0);
}

TEST(PositionController, FacingNorthAcceleratingEastRolls) {
  expect(run(Z, Z, Vector3d(1, 0, 0), ctl::kPi / 2), 14.715, 5.820, 0.0, 90.0);
}

TEST(PositionController, BelowTargetAddsThrust) {
  expect(run(Z, Vector3d(0, 0, 1), Z, 0.0), 20.715, 0.0, 0.0, 0.0);
}

TEST(PositionController, AheadOfTargetTiltsBack) {
  const auto c = run(Vector3d(1, 0, 0), Z, Z, 0.0);
  expect(c, 14.715, 0.0, -22.183, 0.0);
  EXPECT_FALSE(c.tilt_limited);
}

TEST(PositionController, ThrustProjectedOnCurrentAxis) {
  const Matrix3d rolled = Eigen::AngleAxisd(30.0 / kDeg, Vector3d::UnitX()).toRotationMatrix();
  expect(run(Z, Z, Z, 0.0, rolled), 12.7436, 0.0, 0.0, 0.0);
}

TEST(PositionController, TiltLimitApplied) {
  const auto c = run(Vector3d(1, 0, 0), Z, Z, 0.0, Matrix3d::Identity(), test_config(15.0));
  expect(c, 14.715, 0.0, -15.0, 0.0);
  EXPECT_TRUE(c.tilt_limited);
}

TEST(PositionController, FreeFallRequestThrows) {
  EXPECT_THROW(run(Z, Z, Vector3d(0, 0, -9.81), 0.0), std::runtime_error);
}

TEST(PositionController, RejectsNaN) {
  const Vector3d bad(std::numeric_limits<double>::quiet_NaN(), 0, 0);
  EXPECT_THROW(run(bad, Z, Z, 0.0), std::invalid_argument);
}

TEST(PositionController, ValidateRejectsBadConfig) {
  auto c = test_config();
  c.mass_kg = -1.0;
  EXPECT_THROW(ctl::validate(c), std::invalid_argument);
  c = test_config();
  c.max_thrust_n = 10.0;   // below hover thrust 14.715 N
  EXPECT_THROW(ctl::validate(c), std::invalid_argument);
  EXPECT_NO_THROW(ctl::validate(test_config()));
}

// ---------------- acceleration feedback (ka) ----------------
namespace
{
ctl::Command run_accel(const Vector3d & a_meas, const Vector3d & a_d, double ka)
{
  auto c = test_config();
  c.ka = Vector3d::Constant(ka);
  ctl::State s{Z, Z, Matrix3d::Identity()};
  s.acceleration = a_meas;
  return ctl::compute(s, ctl::Setpoint{Z, Z, a_d, 0.0}, c);
}
}  // namespace

TEST(PositionControllerAccel, ZeroGainIgnoresMeasuredAcceleration) {
  expect(run_accel(Vector3d(3, -2, 1), Z, 0.0), 14.715, 0.0, 0.0, 0.0);
}

TEST(PositionControllerAccel, TrackedAccelerationAddsNothing) {
  // measured == commanded: same result as the pure feedforward case
  expect(run_accel(Vector3d(1, 0, 0), Vector3d(1, 0, 0), 2.0), 14.715, 0.0, 5.820, 0.0);
}

TEST(PositionControllerAccel, OpposesUnrequestedForwardAcceleration) {
  // pushed forward at 1 m/s^2 with ka = 1.5 = m: tilts back exactly as far as a 1 m/s^2 request forward
  expect(run_accel(Vector3d(1, 0, 0), Z, 1.5), 14.715, 0.0, -5.820, 0.0);
}

TEST(PositionControllerAccel, OpposesUnrequestedClimb) {
  expect(run_accel(Vector3d(0, 0, 1), Z, 1.5), 13.215, 0.0, 0.0, 0.0);
}

TEST(PositionControllerAccel, RejectsNaNAcceleration) {
  EXPECT_THROW(
    run_accel(Vector3d(std::numeric_limits<double>::quiet_NaN(), 0, 0), Z, 1.0),
    std::invalid_argument);
}

TEST(PositionControllerAccel, ValidateRejectsNegativeKa) {
  auto c = test_config();
  c.ka = Vector3d(0.1, -0.1, 0.0);
  EXPECT_THROW(ctl::validate(c), std::invalid_argument);
}
