// FaultInjector: makes the sensors misbehave on purpose, to test the filter (plain C++, no ROS).
//
// It sits between the sensor inputs and the filter, identically in the ROS node (faults.yaml, triggered by a message
// on node.fault_start_topic) and in the offline replay (--faults, --fault-t0). With faults.enabled false every
// sample passes through unchanged and at once.
//
// Per sensor (camera, imu, tof, fc_attitude), times in seconds after the fault clock starts:
//   dropouts     [start, end, ...] windows without samples            -> coasting, re-acquisition
//   off_after    the sensor dies for good                             -> LOST / degraded mode
//   noise        extra white noise per channel                        -> robustness to a worse sensor
//   outlier_*    a share of the samples replaced by outliers          -> innovation gates
//   bias         constant offset from bias_at on (calibration error)  -> bias states / gates
//   extra_delay  later arrival. camera: the exposure stamp stays right (tests the fusion horizon);
//                telemetry (stamped on arrival by magisros): the stamp moves too, i.e. an UNMODELLED delay
//                (tests a wrong imu.delay / tof.delay)
// plus camera_yaw_flip_rate (180 deg ArUco flips) and imu_decimate (a slower link).
#pragma once

#include <deque>
#include <random>
#include <vector>

#include "magis_fusion/utils/types.hpp"

namespace magis_fusion {

class FaultInjector {
 public:
  explicit FaultInjector(const FaultParams& params);

  // starts the fault clock (times in faults.yaml are relative to it); before that every sample passes unchanged
  void start(double t0);
  bool started() const { return started_; }
  bool enabled() const { return p_.enabled; }

  // feed*: apply drops / noise / outliers / bias and queue the sample until its (possibly delayed) arrival.
  // take*: every queued sample whose arrival time is <= now, in order.
  void feedCamera(const CameraSample& s);
  void feedImu(const ImuSample& s);
  void feedAttitude(const AttitudeSample& s);
  void feedRange(const RangeSample& s);
  std::vector<CameraSample> takeCamera(double now);
  std::vector<ImuSample> takeImu(double now);
  std::vector<AttitudeSample> takeAttitude(double now);
  std::vector<RangeSample> takeRange(double now);

  long dropped() const { return dropped_; }  // samples removed (dropouts, off, decimation)
  long altered() const { return altered_; }  // samples changed (noise, outliers, bias, flips)

 private:
  // true if the sensor gives nothing at fault time tau
  bool silent(const SensorFaultParams& f, double tau) const;
  bool outlier(const SensorFaultParams& f);
  bool biasOn(const SensorFaultParams& f, double tau) const { return f.bias_at >= 0.0 && tau >= f.bias_at; }
  double gauss(double sigma);
  Vec3 randomDirection();

  template <typename T>
  static std::vector<T> takeDue(std::deque<T>& q, double now);
  template <typename T>
  static void insertSorted(std::deque<T>& q, const T& s);

  FaultParams p_;
  bool started_ = false;
  double t0_ = 0.0;
  long imu_count_ = 0, dropped_ = 0, altered_ = 0;
  std::mt19937 rng_;
  std::deque<CameraSample> camera_q_;
  std::deque<ImuSample> imu_q_;
  std::deque<AttitudeSample> attitude_q_;
  std::deque<RangeSample> range_q_;
};

}  // namespace magis_fusion
