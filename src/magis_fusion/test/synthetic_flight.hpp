// Synthetic quadrotor flight + sensor streams for the tests (no ROS, no Gazebo).
// Truth: a smooth Lissajous path (~0.5 m/s) with a slow yaw sweep; the attitude is the physically consistent one of a
// quadrotor (body z along the thrust a - g, plus the yaw), so IMU, camera, ToF and FC attitude agree as on the drone.
// Sensor samples are returned in ARRIVAL order and fed through a FaultInjector into Ekf2 by run().
#pragma once

#include <functional>
#include <vector>

#include "magis_fusion/estimator/ekf2.hpp"
#include "magis_fusion/faults/fault_injector.hpp"

namespace magis_fusion {
namespace test {

struct FlightOptions {
  double duration = 30.0;
  unsigned seed = 1;
  bool still = false;          // hover at one point
  double imu_rate = 100.0, cam_rate = 30.0, cam_delay = 0.10, tof_rate = 30.0, att_rate = 25.0;
  Vec3 gyro_bias = Vec3(0.004, -0.003, 0.002), accel_bias = Vec3(0.04, -0.03, 0.02);
  double gyro_noise = 0.01, accel_noise = 0.08, yaw_noise = 0.01, tof_noise = 0.005, att_noise = 0.005;
  Vec3 cam_noise = Vec3(0.003, 0.003, 0.01);
  double cam_z_bias = 0.0;
  double marker_dz = 0.032;    // the camera measures the marker centre
  bool cam_velocity = false;   // also give the true velocity (an input with velocity)
};

struct Truth {
  std::vector<double> t;
  std::vector<Vec3> p, v, w;
  std::vector<Quat> q;
  size_t index(double time) const;
};

struct Sample {  // one sensor sample, any kind
  enum class Kind { kImu, kCamera, kRange, kAttitude } kind;
  double arrival;
  ImuSample imu;
  CameraSample camera;
  RangeSample range;
  AttitudeSample attitude;
};

struct Flight {
  Truth truth;
  std::vector<Sample> samples;  // arrival order
};

Flight makeFlight(const FlightOptions& o);

struct Errors {  // RMS over the outputs after t_from
  Vec3 pos = Vec3::Zero(), vel = Vec3::Zero(), rpy = Vec3::Zero();  // m, m/s, rad
  double max_pos = 0.0;
  size_t n = 0;
};

// feeds the samples (through `faults`, if given) into the filter, samples the output at 100 Hz;
// on_output is called for every published output
std::vector<Output> run(Ekf2& ekf, const Flight& f, FaultInjector* faults = nullptr,
                        const std::function<void(double, Ekf2&)>& on_tick = nullptr);

Errors errors(const Truth& truth, const std::vector<Output>& out, double t_from, double t_to = 1e9);

// ekf2.yaml + modes.yaml (mode) + faults.yaml of the source tree, with overrides "key=value"
Ekf2Params loadParams(const std::string& mode, const std::vector<std::string>& overrides = {});
FaultParams loadFaults(const std::vector<std::string>& overrides = {});

}  // namespace test
}  // namespace magis_fusion
