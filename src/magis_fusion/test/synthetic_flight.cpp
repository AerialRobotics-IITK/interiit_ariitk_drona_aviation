#include "synthetic_flight.hpp"

#include <algorithm>
#include <cmath>
#include <random>

#include "magis_fusion/io/yaml_params.hpp"
#include "magis_fusion/utils/rotation.hpp"

namespace magis_fusion {
namespace test {

namespace {
constexpr double kDt = 0.001;  // truth resolution

void pathAt(double t, bool still, Vec3& p, Vec3& v, Vec3& a) {
  if (still) {
    p = Vec3(0.3, -0.2, 1.0);
    v.setZero();
    a.setZero();
    return;
  }
  const Vec3 A(0.8, 0.6, 0.15), W(0.6, 0.9, 0.5), ph(0.0, 0.5, 1.0);
  for (int i = 0; i < 3; ++i) {
    p(i) = A(i) * std::sin(W(i) * t + ph(i));
    v(i) = A(i) * W(i) * std::cos(W(i) * t + ph(i));
    a(i) = -A(i) * W(i) * W(i) * std::sin(W(i) * t + ph(i));
  }
  p.z() += 1.0;
}

// body z along a - g, given yaw
Quat attitudeFor(const Vec3& a, double yaw) {
  const Vec3 zb = (a - gravityWorld()).normalized();
  const Vec3 xc(std::cos(yaw), std::sin(yaw), 0.0);
  const Vec3 yb = zb.cross(xc).normalized();
  const Vec3 xb = yb.cross(zb);
  Mat3 R;
  R.col(0) = xb;
  R.col(1) = yb;
  R.col(2) = zb;
  return Quat(R).normalized();
}
}  // namespace

size_t Truth::index(double time) const {
  const long i = std::lround(time / kDt);
  return static_cast<size_t>(std::clamp<long>(i, 0, static_cast<long>(t.size()) - 1));
}

Flight makeFlight(const FlightOptions& o) {
  Flight f;
  Truth& tr = f.truth;
  const size_t n = static_cast<size_t>(o.duration / kDt) + 1;
  std::vector<Vec3> acc(n);
  for (size_t i = 0; i < n; ++i) {
    const double t = i * kDt;
    Vec3 p, v, a;
    pathAt(t, o.still, p, v, a);
    const double yaw = o.still ? 0.0 : 0.4 * std::sin(0.2 * t);
    tr.t.push_back(t);
    tr.p.push_back(p);
    tr.v.push_back(v);
    tr.q.push_back(attitudeFor(a, yaw));
    acc[i] = a;
  }
  tr.w.resize(n);
  for (size_t i = 0; i + 1 < n; ++i) tr.w[i] = quatLog(tr.q[i].conjugate() * tr.q[i + 1]) / kDt;  // body rates
  tr.w[n - 1] = tr.w[n - 2];

  std::mt19937 rng(o.seed);
  auto g = [&rng](double s) { return s > 0.0 ? std::normal_distribution<double>(0.0, s)(rng) : 0.0; };
  const Vec3 ez(0.0, 0.0, 1.0);

  for (double t = 0.0; t < o.duration; t += 1.0 / o.imu_rate) {
    const size_t i = tr.index(t);
    const Mat3 R = tr.q[i].toRotationMatrix();
    Sample s{Sample::Kind::kImu, t + 0.002, {}, {}, {}, {}};
    s.imu.t = t;
    s.imu.arrival = t + 0.002;
    s.imu.gyro = tr.w[i] + o.gyro_bias + Vec3(g(o.gyro_noise), g(o.gyro_noise), g(o.gyro_noise));
    s.imu.accel = R.transpose() * (acc[i] - gravityWorld()) + o.accel_bias +
                  Vec3(g(o.accel_noise), g(o.accel_noise), g(o.accel_noise));
    f.samples.push_back(s);
  }
  for (double t = 0.05; t < o.duration; t += 1.0 / o.cam_rate) {
    const size_t i = tr.index(t);
    const Mat3 R = tr.q[i].toRotationMatrix();
    Sample s{Sample::Kind::kCamera, t + o.cam_delay, {}, {}, {}, {}};
    CameraSample& c = s.camera;
    c.t = t;
    c.arrival = t + o.cam_delay;
    c.position = tr.p[i] + R * ez * o.marker_dz + Vec3(g(o.cam_noise.x()), g(o.cam_noise.y()), g(o.cam_noise.z())) +
                 Vec3(0.0, 0.0, o.cam_z_bias);
    c.cov = o.cam_noise.cwiseProduct(o.cam_noise).asDiagonal();
    c.has_cov = true;
    c.yaw = yawFromQuat(tr.q[i]) + g(o.yaw_noise);
    c.var_yaw = o.yaw_noise * o.yaw_noise;
    c.has_yaw = true;
    if (o.cam_velocity) {
      c.velocity = tr.v[i];
      c.var_velocity = 0.01;
      c.has_velocity = true;
    }
    f.samples.push_back(s);
  }
  for (double t = 0.01; t < o.duration; t += 1.0 / o.tof_rate) {
    const size_t i = tr.index(t);
    Sample s{Sample::Kind::kRange, t + 0.03, {}, {}, {}, {}};
    s.range.t = t;
    s.range.arrival = t + 0.03;
    s.range.range = tr.p[i].z() / tr.q[i].toRotationMatrix()(2, 2) + g(o.tof_noise);
    f.samples.push_back(s);
  }
  for (double t = 0.02; t < o.duration; t += 1.0 / o.att_rate) {
    const Vec3 rpy = eulerFromQuat(tr.q[tr.index(t)]);
    Sample s{Sample::Kind::kAttitude, t + 0.005, {}, {}, {}, {}};
    s.attitude.t = t;
    s.attitude.arrival = t + 0.005;
    s.attitude.roll = rpy(0) + g(o.att_noise);
    s.attitude.pitch = rpy(1) + g(o.att_noise);
    f.samples.push_back(s);
  }
  std::stable_sort(f.samples.begin(), f.samples.end(),
                   [](const Sample& a, const Sample& b) { return a.arrival < b.arrival; });
  return f;
}

std::vector<Output> run(Ekf2& ekf, const Flight& f, FaultInjector* faults,
                        const std::function<void(double, Ekf2&)>& on_tick) {
  std::vector<Output> out;
  FaultParams off{};
  off.enabled = false;
  FaultInjector passthrough(off);
  FaultInjector& inj = faults ? *faults : passthrough;
  auto drain = [&](double now) {
    for (const ImuSample& s : inj.takeImu(now)) ekf.addImu(s);
    for (const AttitudeSample& s : inj.takeAttitude(now)) ekf.addAttitude(s);
    for (const RangeSample& s : inj.takeRange(now)) ekf.addRange(s);
    for (const CameraSample& s : inj.takeCamera(now)) ekf.addCamera(s);
    ekf.update(now);
  };
  double next = 0.0;
  for (const Sample& s : f.samples) {
    while (next < s.arrival) {
      drain(next);
      if (on_tick) on_tick(next, ekf);
      if (auto o = ekf.output(next)) out.push_back(*o);
      next += 0.01;
    }
    switch (s.kind) {
      case Sample::Kind::kImu: inj.feedImu(s.imu); break;
      case Sample::Kind::kCamera: inj.feedCamera(s.camera); break;
      case Sample::Kind::kRange: inj.feedRange(s.range); break;
      case Sample::Kind::kAttitude: inj.feedAttitude(s.attitude); break;
    }
    drain(s.arrival);
  }
  return out;
}

Errors errors(const Truth& truth, const std::vector<Output>& out, double t_from, double t_to) {
  Errors e;
  Vec3 sp = Vec3::Zero(), sv = Vec3::Zero(), sa = Vec3::Zero();
  for (const Output& o : out) {
    if (o.t < t_from || o.t > t_to) continue;
    const size_t i = truth.index(o.t);
    const Vec3 dp = o.p - truth.p[i], dv = o.v - truth.v[i];
    const Vec3 rt = eulerFromQuat(truth.q[i]);
    const Vec3 da(wrapPi(o.roll - rt(0)), wrapPi(o.pitch - rt(1)), wrapPi(o.yaw - rt(2)));
    sp += dp.cwiseProduct(dp);
    sv += dv.cwiseProduct(dv);
    sa += da.cwiseProduct(da);
    e.max_pos = std::max(e.max_pos, dp.norm());
    e.n++;
  }
  if (e.n) {
    e.pos = (sp / e.n).cwiseSqrt();
    e.vel = (sv / e.n).cwiseSqrt();
    e.rpy = (sa / e.n).cwiseSqrt();
  }
  return e;
}

Ekf2Params loadParams(const std::string& mode, const std::vector<std::string>& overrides) {
  const std::string dir = MAGIS_FUSION_CONFIG_DIR;
  FlatParams flat = loadYamlFiles({dir + "/ekf2.yaml", dir + "/modes.yaml"});
  applyMode(flat, mode);
  for (const std::string& s : overrides) applyOverride(flat, s);
  ParamReader r(flat);
  Ekf2Params p = readEkf2Params(r);
  r.finish(ekf2Sections());
  return p;
}

FaultParams loadFaults(const std::vector<std::string>& overrides) {
  const std::string dir = MAGIS_FUSION_CONFIG_DIR;
  FlatParams flat = loadYamlFiles({dir + "/faults.yaml"});
  for (const std::string& s : overrides) applyOverride(flat, s);
  ParamReader r(flat);
  FaultParams p = readFaultParams(r);
  r.finish({"faults"});
  return p;
}

}  // namespace test
}  // namespace magis_fusion
