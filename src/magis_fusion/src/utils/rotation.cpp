#include "magis_fusion/utils/rotation.hpp"

#include <algorithm>
#include <cmath>

namespace magis_fusion {

Mat3 skew(const Vec3& v) {
  Mat3 m;
  m << 0.0, -v.z(), v.y(),
       v.z(), 0.0, -v.x(),
       -v.y(), v.x(), 0.0;
  return m;
}

Quat quatExp(const Vec3& rv) {
  const double angle = rv.norm();
  if (angle < 1e-9) {  // first order, then normalised
    Quat q(1.0, 0.5 * rv.x(), 0.5 * rv.y(), 0.5 * rv.z());
    return q.normalized();
  }
  const double s = std::sin(0.5 * angle) / angle;
  return Quat(std::cos(0.5 * angle), rv.x() * s, rv.y() * s, rv.z() * s);
}

Vec3 quatLog(const Quat& q_in) {
  Quat q = q_in.normalized();
  if (q.w() < 0.0) q.coeffs() *= -1.0;  // same rotation, shortest vector
  const Vec3 v = q.vec();
  const double n = v.norm();
  if (n < 1e-12) return 2.0 * v;
  return 2.0 * std::atan2(n, q.w()) * v / n;
}

Vec3 eulerFromQuat(const Quat& q) {
  const double w = q.w(), x = q.x(), y = q.y(), z = q.z();
  const double roll = std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
  const double pitch = std::asin(std::clamp(2.0 * (w * y - z * x), -1.0, 1.0));
  const double yaw = std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
  return Vec3(roll, pitch, yaw);
}

double yawFromQuat(const Quat& q) {
  return std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()), 1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
}

Quat quatFromEuler(double roll, double pitch, double yaw) {
  const double cr = std::cos(roll / 2), sr = std::sin(roll / 2);
  const double cp = std::cos(pitch / 2), sp = std::sin(pitch / 2);
  const double cy = std::cos(yaw / 2), sy = std::sin(yaw / 2);
  return Quat(cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
              cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy);
}

Quat quatFromAccelYaw(const Vec3& f_body, double yaw) {
  const Vec3 f = f_body / std::max(f_body.norm(), 1e-6);
  const double roll = std::atan2(f.y(), f.z());                    // right side down moves the up-reading to +y
  const double pitch = std::atan2(-f.x(), std::hypot(f.y(), f.z()));  // nose down moves it to -x
  return quatFromEuler(roll, pitch, yaw);
}

double wrapPi(double a) {
  a = std::fmod(a + M_PI, 2.0 * M_PI);
  if (a < 0.0) a += 2.0 * M_PI;
  return a - M_PI;
}

const char* toString(Status s) {
  switch (s) {
    case Status::kInit: return "INIT";
    case Status::kTracking: return "TRACKING";
    case Status::kCoasting: return "COASTING";
    case Status::kLost: return "LOST";
  }
  return "?";
}

}  // namespace magis_fusion
