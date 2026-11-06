// Tests hardcode values ON PURPOSE: a test pins known inputs to known outputs.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>

#include "dpos_to_rpty/acceleration_estimator.hpp"

namespace ctl = drone::control;
using Eigen::Matrix3d;
using Eigen::Vector3d;

namespace
{
ctl::AccelEstimatorConfig cfg(double cutoff_hz = 5.0, double max_gap_s = 0.2)
{
  ctl::AccelEstimatorConfig c{};
  c.cutoff_hz = cutoff_hz;
  c.max_gap_s = max_gap_s;
  return c;
}
}  // namespace

TEST(AccelEstimator, NeedsTwoSamples) {
  ctl::VelocityDifferentiator d(cfg());
  EXPECT_FALSE(d.update(0.0, Vector3d::Zero()));
  EXPECT_FALSE(d.valid());
  EXPECT_TRUE(d.update(0.02, Vector3d(0.02, 0, 0)));
  EXPECT_NEAR(d.acceleration().x(), 1.0, 1e-9);   // first estimate is the raw derivative
}

TEST(AccelEstimator, ConstantVelocityGivesZero) {
  ctl::VelocityDifferentiator d(cfg());
  for (int i = 0; i < 100; ++i) {d.update(i * 0.02, Vector3d(1.0, -2.0, 0.5));}
  EXPECT_TRUE(d.acceleration().isZero(1e-12));
}

TEST(AccelEstimator, ConvergesToConstantAcceleration) {
  ctl::VelocityDifferentiator d(cfg());
  const Vector3d a(0.5, -1.0, 2.0);
  for (int i = 0; i < 200; ++i) {d.update(i * 0.02, a * (i * 0.02));}
  EXPECT_TRUE(d.acceleration().isApprox(a, 1e-9));
}

TEST(AccelEstimator, IrregularRateStillConverges) {
  ctl::VelocityDifferentiator d(cfg());
  const Vector3d a(0.0, 0.0, -0.3);
  double t = 0.0;
  for (int i = 0; i < 300; ++i) {
    t += (i % 3 == 0) ? 0.01 : 0.03;
    d.update(t, a * t);
  }
  EXPECT_TRUE(d.acceleration().isApprox(a, 1e-9));
}

TEST(AccelEstimator, LowPassSmoothsAStep) {
  ctl::VelocityDifferentiator d(cfg(1.0));          // slow filter
  d.update(0.00, Vector3d::Zero());
  d.update(0.02, Vector3d::Zero());                 // valid, a = 0
  d.update(0.04, Vector3d(0.02, 0, 0));             // raw jump to 1 m/s^2
  EXPECT_GT(d.acceleration().x(), 0.0);
  EXPECT_LT(d.acceleration().x(), 0.2);             // alpha ~ 0.11 at 1 Hz, 50 Hz sampling
}

TEST(AccelEstimator, DuplicateStampIgnored) {
  ctl::VelocityDifferentiator d(cfg());
  d.update(0.00, Vector3d::Zero());
  d.update(0.02, Vector3d(0.02, 0, 0));
  const Vector3d before = d.acceleration();
  EXPECT_TRUE(d.update(0.02, Vector3d(100, 0, 0)));  // same stamp, absurd value
  EXPECT_TRUE(d.update(0.01, Vector3d(100, 0, 0)));  // older stamp
  EXPECT_TRUE(d.acceleration().isApprox(before));
}

TEST(AccelEstimator, GapRestarts) {
  ctl::VelocityDifferentiator d(cfg());
  d.update(0.00, Vector3d::Zero());
  d.update(0.02, Vector3d(0.02, 0, 0));
  EXPECT_FALSE(d.update(1.00, Vector3d(5, 0, 0)));  // 0.98 s gap > 0.2 s
  EXPECT_FALSE(d.valid());
  EXPECT_TRUE(d.update(1.02, Vector3d(5, 0, 0)));
  EXPECT_TRUE(d.acceleration().isZero(1e-12));
}

TEST(AccelEstimator, NaNResets) {
  ctl::VelocityDifferentiator d(cfg());
  d.update(0.00, Vector3d::Zero());
  d.update(0.02, Vector3d(0.02, 0, 0));
  EXPECT_FALSE(d.update(0.04, Vector3d(std::numeric_limits<double>::quiet_NaN(), 0, 0)));
  EXPECT_FALSE(d.valid());
}

TEST(AccelEstimator, BodyTwistRotatedToWorld) {
  const Matrix3d yaw90 = Eigen::AngleAxisd(ctl::kPi / 2, Vector3d::UnitZ()).toRotationMatrix();
  // flying forward along body x while facing world +y
  EXPECT_TRUE(ctl::world_velocity(yaw90, Vector3d(1, 0, 0), true).isApprox(Vector3d(0, 1, 0)));
  EXPECT_TRUE(ctl::world_velocity(yaw90, Vector3d(1, 0, 0), false).isApprox(Vector3d(1, 0, 0)));
}

TEST(AccelEstimator, RejectsBadConfig) {
  EXPECT_THROW(ctl::VelocityDifferentiator(cfg(0.0)), std::invalid_argument);
  EXPECT_THROW(ctl::VelocityDifferentiator(cfg(5.0, -1.0)), std::invalid_argument);
}
