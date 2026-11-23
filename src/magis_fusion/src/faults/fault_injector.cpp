#include "magis_fusion/faults/fault_injector.hpp"

#include <cmath>

namespace magis_fusion {

FaultInjector::FaultInjector(const FaultParams& params) : p_(params), rng_(static_cast<unsigned>(params.seed)) {}

void FaultInjector::start(double t0) {
  started_ = true;
  t0_ = t0;
}

bool FaultInjector::silent(const SensorFaultParams& f, double tau) const {
  if (f.off_after >= 0.0 && tau >= f.off_after) return true;
  for (size_t i = 0; i + 1 < f.dropouts.size(); i += 2)
    if (f.dropouts[i + 1] > f.dropouts[i] && tau >= f.dropouts[i] && tau < f.dropouts[i + 1]) return true;
  return false;
}

bool FaultInjector::outlier(const SensorFaultParams& f) {
  if (f.outlier_rate <= 0.0) return false;
  return std::uniform_real_distribution<double>(0.0, 1.0)(rng_) < f.outlier_rate;
}

double FaultInjector::gauss(double sigma) {
  if (sigma <= 0.0) return 0.0;
  return std::normal_distribution<double>(0.0, sigma)(rng_);
}

Vec3 FaultInjector::randomDirection() {
  Vec3 d(gauss(1.0), gauss(1.0), gauss(1.0));
  return d.norm() > 1e-9 ? Vec3(d.normalized()) : Vec3(1.0, 0.0, 0.0);
}

template <typename T>
void FaultInjector::insertSorted(std::deque<T>& q, const T& s) {
  auto it = q.end();
  while (it != q.begin() && (it - 1)->arrival > s.arrival) --it;  // arrival order (delays can reorder)
  q.insert(it, s);
}

template <typename T>
std::vector<T> FaultInjector::takeDue(std::deque<T>& q, double now) {
  std::vector<T> out;
  while (!q.empty() && q.front().arrival <= now) {
    out.push_back(q.front());
    q.pop_front();
  }
  return out;
}

// ---------------------------------------------------------------------------------------------- camera
void FaultInjector::feedCamera(const CameraSample& s_in) {
  CameraSample s = s_in;
  if (p_.enabled && started_) {
    const SensorFaultParams& f = p_.camera;
    const double tau = s.t - t0_;
    if (silent(f, tau)) {
      dropped_++;
      return;
    }
    bool changed = false;
    if (f.noise[0] > 0.0 || f.noise[1] > 0.0 || f.noise[2] > 0.0) {
      s.position += Vec3(gauss(f.noise[0]), gauss(f.noise[1]), gauss(f.noise[2]));
      changed = true;
    }
    if (s.has_yaw && f.noise[3] > 0.0) {
      s.yaw += gauss(f.noise[3]);
      changed = true;
    }
    if (biasOn(f, tau)) {
      s.position += Vec3(f.bias[0], f.bias[1], f.bias[2]);
      changed = true;
    }
    if (outlier(f)) {
      s.position += randomDirection() * f.outlier_size;
      changed = true;
    }
    if (s.has_yaw && p_.camera_yaw_flip_rate > 0.0 &&
        std::uniform_real_distribution<double>(0.0, 1.0)(rng_) < p_.camera_yaw_flip_rate) {
      s.yaw += M_PI;
      changed = true;
    }
    if (changed) altered_++;
    s.arrival += f.extra_delay;  // exposure stamp unchanged: a known (measured) latency
  }
  insertSorted(camera_q_, s);
}

// ---------------------------------------------------------------------------------------------- IMU
void FaultInjector::feedImu(const ImuSample& s_in) {
  ImuSample s = s_in;
  if (p_.enabled && started_) {
    const SensorFaultParams& f = p_.imu;
    const double tau = s.t - t0_;
    if (silent(f, tau) || (p_.imu_decimate > 1 && (imu_count_++ % p_.imu_decimate) != 0)) {
      dropped_++;
      return;
    }
    bool changed = false;
    if (f.noise[0] > 0.0) {
      s.gyro += Vec3(gauss(f.noise[0]), gauss(f.noise[0]), gauss(f.noise[0]));
      changed = true;
    }
    if (f.noise[1] > 0.0) {
      s.accel += Vec3(gauss(f.noise[1]), gauss(f.noise[1]), gauss(f.noise[1]));
      changed = true;
    }
    if (biasOn(f, tau)) {
      s.gyro += Vec3(f.bias[0], f.bias[1], f.bias[2]);
      s.accel += Vec3(f.bias[3], f.bias[4], f.bias[5]);
      changed = true;
    }
    if (outlier(f)) {
      s.accel += randomDirection() * f.outlier_size;
      changed = true;
    }
    if (changed) altered_++;
    s.arrival += f.extra_delay;  // stamped on arrival: the measurement time moves too (unmodelled delay)
    s.t += f.extra_delay;
  }
  insertSorted(imu_q_, s);
}

// ---------------------------------------------------------------------------------------------- FC attitude
void FaultInjector::feedAttitude(const AttitudeSample& s_in) {
  AttitudeSample s = s_in;
  if (p_.enabled && started_) {
    const SensorFaultParams& f = p_.fc_attitude;
    const double tau = s.t - t0_;
    if (silent(f, tau)) {
      dropped_++;
      return;
    }
    bool changed = false;
    if (f.noise[0] > 0.0) {
      s.roll += gauss(f.noise[0]);
      s.pitch += gauss(f.noise[0]);
      changed = true;
    }
    if (biasOn(f, tau)) {
      s.roll += f.bias[0];
      s.pitch += f.bias[1];
      changed = true;
    }
    if (outlier(f)) {
      s.roll += f.outlier_size;
      changed = true;
    }
    if (changed) altered_++;
    s.arrival += f.extra_delay;
    s.t += f.extra_delay;
  }
  insertSorted(attitude_q_, s);
}

// ---------------------------------------------------------------------------------------------- ToF
void FaultInjector::feedRange(const RangeSample& s_in) {
  RangeSample s = s_in;
  if (p_.enabled && started_) {
    const SensorFaultParams& f = p_.tof;
    const double tau = s.t - t0_;
    if (silent(f, tau)) {
      dropped_++;
      return;
    }
    bool changed = false;
    if (f.noise[0] > 0.0) {
      s.range += gauss(f.noise[0]);
      changed = true;
    }
    if (biasOn(f, tau)) {
      s.range += f.bias[0];
      changed = true;
    }
    if (outlier(f)) {  // e.g. outlier_size -0.5: another drone under the sensor
      s.range += f.outlier_size;
      changed = true;
    }
    if (changed) altered_++;
    s.arrival += f.extra_delay;
    s.t += f.extra_delay;
  }
  insertSorted(range_q_, s);
}

std::vector<CameraSample> FaultInjector::takeCamera(double now) { return takeDue(camera_q_, now); }
std::vector<ImuSample> FaultInjector::takeImu(double now) { return takeDue(imu_q_, now); }
std::vector<AttitudeSample> FaultInjector::takeAttitude(double now) { return takeDue(attitude_q_, now); }
std::vector<RangeSample> FaultInjector::takeRange(double now) { return takeDue(range_q_, now); }

}  // namespace magis_fusion
