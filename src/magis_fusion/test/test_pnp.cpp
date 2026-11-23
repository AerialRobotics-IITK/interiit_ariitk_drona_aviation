// PnP: a marker projected with a known pose through the roof camera is recovered (centre and yaw), and the reported
// covariance is consistent with pixel noise.
#include <gtest/gtest.h>

#include <random>

#include "magis_fusion/camera/pnp_camera.hpp"
#include "magis_fusion/utils/rotation.hpp"

using namespace magis_fusion;

namespace {
// roof camera at (0, 0, 3) looking down; optical x = world x, optical y = world -y, optical z = world -z
PnpParams roofCamera() {
  PnpParams p;
  p.marker_size = 0.05;
  p.r_px = 0.8;
  p.camera_indices = {1};
  p.camera_R_wc = {1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, -1.0};
  p.camera_c = {0.0, 0.0, 3.0};
  return p;
}

// pixel corners of a marker whose body pose is (centre, yaw, roll, pitch); marker frame = body via R_BM
void project(const Vec3& centre, double roll, double pitch, double yaw, const double k[4], double uv[8],
             std::mt19937* rng = nullptr, double sigma = 0.0) {
  const Mat3 R_BM = (Mat3() << 0.0, 1.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 1.0).finished();
  const Mat3 R_wb = quatFromEuler(roll, pitch, yaw).toRotationMatrix();
  const Mat3 R_wm = R_wb * R_BM;
  const Mat3 R_wc = (Mat3() << 1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, -1.0).finished();
  const double hs = 0.025;
  const Vec3 obj[4] = {{-hs, hs, 0.0}, {hs, hs, 0.0}, {hs, -hs, 0.0}, {-hs, -hs, 0.0}};
  for (int i = 0; i < 4; ++i) {
    const Vec3 pw = centre + R_wm * obj[i];
    const Vec3 pc = R_wc.transpose() * (pw - Vec3(0.0, 0.0, 3.0));
    double nu = 0.0, nv = 0.0;
    if (rng) {
      std::normal_distribution<double> n(0.0, sigma);
      nu = n(*rng);
      nv = n(*rng);
    }
    uv[2 * i] = k[0] * pc.x() / pc.z() + k[2] + nu;
    uv[2 * i + 1] = k[1] * pc.y() / pc.z() + k[3] + nv;
  }
}
}  // namespace

TEST(Pnp, RecoversCentreAndYaw) {
  PnpCamera cam(roofCamera());
  const double k[4] = {1360.9, 1360.9, 960.0, 540.0};
  for (double yaw : {0.0, 0.7, -2.5}) {
    const Vec3 centre(0.4, -0.3, 1.032);
    double uv[8];
    project(centre, 0.05, -0.03, yaw, k, uv);
    const auto r = cam.solve(1, k, uv);
    ASSERT_TRUE(r.has_value());
    EXPECT_LT((r->marker_centre - centre).norm(), 1e-6);
    EXPECT_NEAR(wrapPi(r->yaw - yaw), 0.0, 1e-6);
  }
  EXPECT_FALSE(cam.solve(2, k, nullptr).has_value());  // unknown camera index
}

TEST(Pnp, CovarianceMatchesPixelNoise) {
  PnpCamera cam(roofCamera());
  const double k[4] = {1360.9, 1360.9, 960.0, 540.0};
  std::mt19937 rng(3);
  const Vec3 centre(0.2, 0.1, 1.032);
  Vec3 sum = Vec3::Zero(), sum2 = Vec3::Zero();
  Mat3 cov_reported = Mat3::Zero();
  const int n = 400;
  for (int i = 0; i < n; ++i) {
    double uv[8];
    project(centre, 0.0, 0.0, 0.3, k, uv, &rng, 0.8);
    const auto r = cam.solve(1, k, uv);
    ASSERT_TRUE(r.has_value());
    const Vec3 e = r->marker_centre - centre;
    sum += e;
    sum2 += e.cwiseProduct(e);
    cov_reported = r->cov;
  }
  const Vec3 std_measured = (sum2 / n - (sum / n).cwiseProduct(sum / n)).cwiseSqrt();
  for (int a = 0; a < 3; ++a) {
    const double s = std::sqrt(cov_reported(a, a));
    EXPECT_GT(std_measured(a), 0.6 * s) << "axis " << a;
    EXPECT_LT(std_measured(a), 1.6 * s) << "axis " << a;
  }
}
