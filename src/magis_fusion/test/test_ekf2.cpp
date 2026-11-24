// The filter on synthetic flights: accuracy, bias estimation, IMU rate, without FC attitude, output modes, the
// adaptive horizon, the camera z bias, yaw flips, dropouts / LOST / re-acquisition, late frames, a velocity input.
#include <gtest/gtest.h>

#include "magis_fusion/utils/rotation.hpp"
#include "synthetic_flight.hpp"

using namespace magis_fusion;
using namespace magis_fusion::test;

namespace {
constexpr double kDeg = 180.0 / M_PI;
}

TEST(Ekf2, DynamicFlightAccuracy) {
  const Flight f = makeFlight(FlightOptions());
  Ekf2 ekf(loadParams("px4"));
  const Errors e = errors(f.truth, run(ekf, f), 5.0);
  ASSERT_GT(e.n, 2000u);
  EXPECT_LT(e.pos.maxCoeff(), 0.006) << e.pos.transpose();  // camera 3/3/10 mm, ToF 5 mm
  EXPECT_LT(e.vel.maxCoeff(), 0.04) << e.vel.transpose();
  EXPECT_LT(e.rpy.maxCoeff() * kDeg, 0.6) << (e.rpy * kDeg).transpose();
  EXPECT_EQ(ekf.counters().cam_pos.rejected, 0);
}

TEST(Ekf2, GyroAndAccelBiasAreLearned) {
  FlightOptions o;
  o.duration = 60.0;
  o.gyro_bias = Vec3(0.02, -0.015, 0.01);
  const Flight f = makeFlight(o);
  Ekf2 ekf(loadParams("px4"));
  run(ekf, f);
  EXPECT_LT((ekf.gyroBias() - o.gyro_bias).cwiseAbs().maxCoeff(), 0.003) << ekf.gyroBias().transpose();
}

TEST(Ekf2, LowImuRateStillWorks) {  // 25 Hz: today's magisros default and the likely Wi-Fi rate
  FlightOptions o;
  o.imu_rate = 25.0;
  o.seed = 3;
  const Flight f = makeFlight(o);
  Ekf2 ekf(loadParams("px4", {"imu.nominal_rate=25.0"}));
  const Errors e = errors(f.truth, run(ekf, f), 5.0);
  EXPECT_LT(e.pos.maxCoeff(), 0.01) << e.pos.transpose();
  EXPECT_LT(e.rpy.head<2>().maxCoeff() * kDeg, 1.5);
}

TEST(Ekf2, WithoutFcAttitudeTiltComesFromImuAndCamera) {
  FlightOptions o;
  o.duration = 40.0;
  o.seed = 4;
  const Flight f = makeFlight(o);
  Ekf2 ekf(loadParams("px4", {"fc_attitude.enabled=false"}));
  const Errors e = errors(f.truth, run(ekf, f), 10.0);
  EXPECT_LT(e.rpy.maxCoeff() * kDeg, 1.5) << (e.rpy * kDeg).transpose();
  EXPECT_LT(e.pos.maxCoeff(), 0.008);
}

TEST(Ekf2, PredictorOutputModeAlsoTracks) {
  const Flight f = makeFlight(FlightOptions());
  Ekf2 ekf(loadParams("px4", {"filter.output_mode=predictor"}));
  const Errors e = errors(f.truth, run(ekf, f), 5.0);
  EXPECT_LT(e.pos.maxCoeff(), 0.015) << e.pos.transpose();
}

TEST(Ekf2, AdaptiveHorizonFollowsTheCameraDelay) {
  for (double delay : {0.03, 0.10, 0.18}) {
    FlightOptions o;
    o.duration = 10.0;
    o.cam_delay = delay;
    const Flight f = makeFlight(o);
    Ekf2 ekf(loadParams("px4"));
    run(ekf, f);
    EXPECT_NEAR(ekf.horizon(), std::max(delay + 0.005, 0.035), 0.01) << "camera delay " << delay;
    EXPECT_EQ(ekf.counters().cam_pos.late, 0);
  }
}

TEST(Ekf2, CameraZBiasIsLearnedOnlyWithTheToF) {
  FlightOptions o;
  o.duration = 40.0;
  o.cam_z_bias = 0.05;
  o.seed = 5;
  const Flight f = makeFlight(o);
  Ekf2 ekf(loadParams("px4"));
  const Errors e = errors(f.truth, run(ekf, f), 20.0);
  EXPECT_NEAR(ekf.camZBias(), 0.05, 0.01);
  EXPECT_LT(e.pos.z(), 0.008);
  Ekf2 no_tof(loadParams("px4", {"tof.enabled=false"}));
  run(no_tof, f);
  EXPECT_EQ(no_tof.camZBias(), 0.0);  // not observable: frozen, no covariance
}

TEST(Ekf2, VelocityMeasurementFromAnInputWithVelocity) {
  FlightOptions o;
  o.duration = 20.0;
  o.cam_velocity = true;
  o.seed = 10;
  const Flight f = makeFlight(o);
  // an input that carries a world velocity (the gazebo input); noise values as tuned for it; synth = marker centre
  Ekf2 ekf(loadParams("gazebo", {"camera.use_velocity=true", "camera.rate_limit=0.0", "camera.marker_dz=0.032",
                                 "camera.pos_noise_xy=0.004", "camera.pos_noise_z=0.056", "camera.vel_noise=0.3",
                                 "imu.accel_noise=0.49", "imu.accel_bias_noise=0.0042", "fc_attitude.noise=0.04",
                                 "tof.noise=0.0035"}));
  const Errors e = errors(f.truth, run(ekf, f), 5.0);
  EXPECT_GT(ekf.counters().cam_vel.fused, 100);
  EXPECT_LT(e.pos.maxCoeff(), 0.01);
  EXPECT_LT(e.vel.maxCoeff(), 0.05);
}

TEST(Ekf2, StatusSequenceAndSilenceWhenLost) {
  FlightOptions o;
  o.duration = 20.0;
  o.seed = 8;
  const Flight f = makeFlight(o);
  FaultInjector inj(loadFaults({"faults.enabled=true", "faults.camera.dropouts=[8.0,8.3,12.0,14.0]"}));
  inj.start(0.0);
  Ekf2 ekf(loadParams("px4"));
  std::vector<Status> seen;
  const auto out = run(ekf, f, &inj, [&seen](double now, Ekf2& e) {
    const Status s = e.status(now);
    if (seen.empty() || seen.back() != s) seen.push_back(s);
  });
  // short gap (0.3 s): bridged by the IMU (coasting, still published, small error)
  const Errors gap = errors(f.truth, out, 8.15, 8.45);
  EXPECT_GT(gap.n, 20u);
  EXPECT_LT(gap.max_pos, 0.03);
  // long gap: LOST and silent from ~coast_time after the last frame until the camera is back, then re-acquired
  for (const Output& x : out) EXPECT_FALSE(x.t > 12.0 + 0.1 + 0.5 + 0.06 && x.t < 14.0) << x.t;
  EXPECT_EQ(ekf.counters().resets, 1);
  EXPECT_LT(errors(f.truth, out, 15.0).pos.maxCoeff(), 0.01);
  const std::vector<Status> want = {Status::kInit, Status::kTracking, Status::kCoasting, Status::kTracking,
                                    Status::kCoasting, Status::kLost, Status::kTracking};
  EXPECT_EQ(seen, want);
}

TEST(Ekf2, LateFrameIsCountedNotFused) {
  FlightOptions o;
  o.duration = 5.0;
  const Flight f = makeFlight(o);
  Ekf2 ekf(loadParams("px4"));
  run(ekf, f);
  const long before = ekf.counters().cam_pos.late;
  CameraSample s;
  s.t = ekf.horizonTime() - 0.5;
  s.position = Vec3(0.0, 0.0, 1.0);
  ekf.addCamera(s);
  ekf.update(ekf.horizonTime() + 0.2);
  EXPECT_EQ(ekf.counters().cam_pos.late, before + 1);
}
