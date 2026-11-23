#include "magis_fusion/camera/pnp_camera.hpp"

#include <algorithm>
#include <cmath>
#include <functional>

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

#include "magis_fusion/utils/rotation.hpp"

namespace magis_fusion {

namespace {

using Vec6 = Eigen::Matrix<double, 6, 1>;

Mat3 rodrigues(const Vec3& r) {
  cv::Mat rv = (cv::Mat_<double>(3, 1) << r.x(), r.y(), r.z());
  cv::Mat R;
  cv::Rodrigues(rv, R);
  Mat3 out;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) out(i, j) = R.at<double>(i, j);
  return out;
}

// marker frame -> body frame (magis_aruco geometry.R_BM)
const Mat3& rBM() {
  static const Mat3 m = (Mat3() << 0.0, 1.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 1.0).finished();
  return m;
}

// central-difference Jacobian of a vector function of the 6 PnP parameters (rvec, tvec)
Eigen::MatrixXd jacobian(const std::function<Eigen::VectorXd(const Vec6&)>& f, const Vec6& x) {
  constexpr double eps = 1e-6;
  const Eigen::VectorXd f0 = f(x);
  Eigen::MatrixXd J(f0.size(), 6);
  for (int i = 0; i < 6; ++i) {
    Vec6 d = Vec6::Zero();
    d(i) = eps;
    J.col(i) = (f(x + d) - f(x - d)) / (2.0 * eps);
  }
  return J;
}

}  // namespace

PnpCamera::PnpCamera(const PnpParams& p) : marker_size_(p.marker_size), r_px_(p.r_px) {
  for (size_t i = 0; i < p.camera_indices.size(); ++i) {
    CameraPose c;
    c.index = p.camera_indices[i];
    for (int r = 0; r < 3; ++r)
      for (int k = 0; k < 3; ++k) c.R_wc(r, k) = p.camera_R_wc[9 * i + 3 * r + k];
    c.c = Vec3(p.camera_c[3 * i], p.camera_c[3 * i + 1], p.camera_c[3 * i + 2]);
    cams_.push_back(c);
  }
}

bool PnpCamera::hasCamera(int camera_index) const {
  for (const CameraPose& c : cams_)
    if (c.index == camera_index) return true;
  return false;
}

std::optional<PnpResult> PnpCamera::solve(int camera_index, const double k[4], const double corners[8]) const {
  const CameraPose* cam = nullptr;
  for (const CameraPose& c : cams_)
    if (c.index == camera_index) cam = &c;
  if (!cam) return std::nullopt;

  const double hs = marker_size_ / 2.0;
  const std::vector<cv::Point3d> obj = {{-hs, hs, 0.0}, {hs, hs, 0.0}, {hs, -hs, 0.0}, {-hs, -hs, 0.0}};
  std::vector<cv::Point2d> img;
  for (int i = 0; i < 4; ++i) img.emplace_back(corners[2 * i], corners[2 * i + 1]);
  const cv::Mat K = (cv::Mat_<double>(3, 3) << k[0], 0.0, k[2], 0.0, k[1], k[3], 0.0, 0.0, 1.0);

  std::vector<cv::Mat> rvecs, tvecs;
  std::vector<double> errs;  // OpenCV 4.2 (Foxy) needs a typed reprojection-error output
  int n = 0;
  try {
    n = cv::solvePnPGeneric(obj, img, K, cv::noArray(), rvecs, tvecs, false, cv::SOLVEPNP_IPPE_SQUARE, cv::noArray(),
                            cv::noArray(), errs);
  } catch (const cv::Exception&) {
    return std::nullopt;
  }
  if (n <= 0) return std::nullopt;

  // of the planar solutions keep the one whose marker normal is closest to world up
  double best_err = 1e18;
  for (int i = 0; i < n; ++i) best_err = std::min(best_err, i < static_cast<int>(errs.size()) ? errs[i] : 0.0);
  int best = -1;
  double best_tilt = 1e18;
  for (int i = 0; i < n; ++i) {
    const double err = i < static_cast<int>(errs.size()) ? errs[i] : 0.0;
    if (err > 3.0 * best_err + 1.0) continue;
    const Vec3 rv(rvecs[i].at<double>(0), rvecs[i].at<double>(1), rvecs[i].at<double>(2));
    const Vec3 up = (cam->R_wc * rodrigues(rv)).col(2);
    const double tilt = std::acos(std::clamp(up.z(), -1.0, 1.0));
    if (tilt < best_tilt) {
      best_tilt = tilt;
      best = i;
    }
  }
  if (best < 0) return std::nullopt;
  Vec6 x6;
  x6 << rvecs[best].at<double>(0), rvecs[best].at<double>(1), rvecs[best].at<double>(2), tvecs[best].at<double>(0),
      tvecs[best].at<double>(1), tvecs[best].at<double>(2);

  // world measurement (marker centre, yaw) of the PnP parameters
  const Mat3 R_wc = cam->R_wc;
  const Vec3 c = cam->c;
  auto to_world = [&R_wc, &c](const Vec6& x) {
    Eigen::Vector4d out;
    out.head<3>() = R_wc * x.tail<3>() + c;
    const Mat3 R_wb = R_wc * rodrigues(x.head<3>()) * rBM().transpose();
    out(3) = std::atan2(R_wb(1, 0), R_wb(0, 0));
    return out;
  };
  const Eigen::Vector4d z = to_world(x6);

  // pixel projection of the four corners, for the PnP covariance S6 = r_px^2 (J'J)^-1
  auto project = [&obj, &K](const Vec6& x) {
    const Mat3 R = rodrigues(x.head<3>());
    Eigen::VectorXd uv(8);
    for (int i = 0; i < 4; ++i) {
      const Vec3 pc = R * Vec3(obj[i].x, obj[i].y, obj[i].z) + x.tail<3>();
      uv(2 * i) = pc.x() / pc.z() * K.at<double>(0, 0) + K.at<double>(0, 2);
      uv(2 * i + 1) = pc.y() / pc.z() * K.at<double>(1, 1) + K.at<double>(1, 2);
    }
    return uv;
  };
  const Eigen::MatrixXd J = jacobian(project, x6);
  const Eigen::MatrixXd JtJ = J.transpose() * J;
  Eigen::FullPivLU<Eigen::MatrixXd> lu(JtJ);
  if (!lu.isInvertible()) return std::nullopt;
  const Eigen::MatrixXd S6 = r_px_ * r_px_ * lu.inverse();
  // yaw relative to the solution so the Jacobian never sees a +-pi wrap
  auto rel = [&to_world, &z](const Vec6& x) {
    Eigen::VectorXd w = to_world(x);
    w(3) = wrapPi(w(3) - z(3));
    return w;
  };
  const Eigen::MatrixXd G = jacobian(rel, x6);
  const Eigen::MatrixXd C = G * S6 * G.transpose();
  if (!C.allFinite()) return std::nullopt;

  PnpResult r;
  r.marker_centre = z.head<3>();
  r.cov = C.topLeftCorner<3, 3>() + Mat3::Identity() * 1e-8;
  r.yaw = z(3);
  r.var_yaw = C(3, 3) + 1e-8;
  r.reprojection_error = best < static_cast<int>(errs.size()) ? errs[best] : 0.0;
  return r;
}

}  // namespace magis_fusion
