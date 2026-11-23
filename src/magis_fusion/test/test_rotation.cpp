// Rotation helpers: round trips and the tilt initialisation.
#include <gtest/gtest.h>

#include <random>

#include "magis_fusion/utils/rotation.hpp"

using namespace magis_fusion;

TEST(Rotation, EulerAndExpLogRoundTrip) {
  std::mt19937 rng(0);
  std::uniform_real_distribution<double> u(-1.2, 1.2), uy(-3.0, 3.0);
  std::normal_distribution<double> n(0.0, 0.5);
  for (int k = 0; k < 200; ++k) {
    const double r = u(rng), p = u(rng), y = uy(rng);
    const Vec3 rpy = eulerFromQuat(quatFromEuler(r, p, y));
    EXPECT_NEAR(rpy(0), r, 1e-9);
    EXPECT_NEAR(rpy(1), p, 1e-9);
    EXPECT_NEAR(rpy(2), y, 1e-9);
    const Vec3 rv(n(rng), n(rng), n(rng));
    EXPECT_LT((quatLog(quatExp(rv)) - rv).norm(), 1e-9);
  }
}

TEST(Rotation, AccelTiltInitMatchesAttitude) {
  const Quat q = quatFromEuler(0.2, -0.15, 1.0);
  const Vec3 f_body = q.toRotationMatrix().transpose() * Vec3(0.0, 0.0, kGravity);  // accelerometer at rest
  const Vec3 rpy = eulerFromQuat(quatFromAccelYaw(f_body, 1.0));
  EXPECT_NEAR(rpy(0), 0.2, 1e-9);
  EXPECT_NEAR(rpy(1), -0.15, 1e-9);
  EXPECT_NEAR(rpy(2), 1.0, 1e-9);
}

TEST(Rotation, WrapPi) {
  EXPECT_NEAR(wrapPi(3.0 * M_PI), -M_PI, 1e-12);
  EXPECT_NEAR(wrapPi(-0.5), -0.5, 1e-12);
  EXPECT_NEAR(wrapPi(2.0 * M_PI + 0.1), 0.1, 1e-12);
}
