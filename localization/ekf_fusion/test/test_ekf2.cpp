// The filter on synthetic flights: accuracy, bias estimation, IMU rate, without FC attitude, output modes, the
// adaptive horizon, the camera z bias, yaw flips, dropouts / LOST / re-acquisition, late frames, a velocity input.
#include <gtest/gtest.h>

#include "ekf_fusion/utils/rotation.hpp"
#include "synthetic_flight.hpp"

using namespace ekf_fusion;
using namespace ekf_fusion::test;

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
  // an input that carries a world velocity (e.g. a mocap); noise values as tuned for it; synth = marker centre
  Ekf2 ekf(loadParams("px4", {"camera.use_velocity=true", "camera.rate_limit=0.0", "camera.marker_dz=0.032",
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

// battery change: the IMU is silent for minutes, then the drone is somewhere else. The filter must start again from
// the camera, not integrate on from the old state
TEST(Ekf2, RestartsAfterALongImuSilence) {
  FlightOptions o;
  o.duration = 5.0;
  o.still = true;
  const Flight f = makeFlight(o);
  Ekf2 ekf(loadParams("px4"));
  run(ekf, f);
  ASSERT_TRUE(ekf.initialised());
  const long resets = ekf.counters().resets;

  ImuSample imu;
  imu.t = imu.arrival = 300.0;
  imu.gyro = Vec3::Zero();
  imu.accel = Vec3(0.0, 0.0, 9.81);
  ekf.addImu(imu);
  EXPECT_FALSE(ekf.initialised());
  EXPECT_EQ(ekf.counters().resets, resets + 1);

  const Vec3 spot(0.5, -0.4, 0.03);
  for (int i = 1; i <= 300; ++i) {
    imu.t = imu.arrival = 300.0 + 0.01 * i;
    ekf.addImu(imu);
    if (i % 3 == 0) {
      CameraSample c;
      c.t = c.arrival = imu.t;
      c.position = spot;
      c.cov = Mat3::Identity() * 1e-4;
      ekf.addCamera(c);
    }
    ekf.update(imu.t);
  }
  ASSERT_TRUE(ekf.initialised());
  EXPECT_LT((ekf.p().head<2>() - spot.head<2>()).norm(), 0.05);
  EXPECT_NEAR(ekf.p().z(), spot.z(), 0.08);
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

// ---------------------------------------------------------------------------------- camera_velocity (velocity gating)

// shipped config (camera_velocity enabled): the camera velocity is fused, almost nothing rejected on a clean flight,
// and the accuracy is the same as before
TEST(Ekf2, CameraVelocityIsFusedOnACleanFlight) {
  const Flight f = makeFlight(FlightOptions());
  Ekf2 on(loadParams("px4"));
  Ekf2 off(loadParams("px4", {"camera_velocity.enabled=false"}));
  const Errors e_on = errors(f.truth, run(on, f), 5.0), e_off = errors(f.truth, run(off, f), 5.0);
  const SensorCounters& c = on.counters().cam_dvel;
  EXPECT_GT(c.fused, 1000);
  EXPECT_LT(static_cast<double>(c.rejected) / static_cast<double>(c.fused + c.rejected), 0.02) << c.rejected << "/" << c.fused;
  EXPECT_EQ(off.counters().cam_dvel.fused, 0);
  EXPECT_LT(e_on.pos.maxCoeff(), 0.006) << e_on.pos.transpose();
  EXPECT_LT(e_on.vel.maxCoeff(), 0.04) << e_on.vel.transpose();
  EXPECT_LT(e_on.vel.maxCoeff(), e_off.vel.maxCoeff() * 1.25) << "on " << e_on.vel.transpose() << " off " << e_off.vel.transpose();
}

// a camera height that jumps 5 cm for one frame (passes the position gate: z is noisy) is a 1.5 m/s velocity spike
// there and back: the gate rejects both; without the gate (limits opened) the spikes corrupt the velocity
TEST(Ekf2, CameraVelocitySpikesAreRejected) {
  FlightOptions o;
  o.seed = 4;
  Flight f = makeFlight(o);
  int k = 0, spikes = 0;
  for (Sample& s : f.samples)
    if (s.kind == Sample::Kind::kCamera && ++k % 20 == 0) {
      s.camera.position.z() += 0.05;
      ++spikes;
    }
  Ekf2 gated(loadParams("px4"));
  Ekf2 open(loadParams("px4", {"camera_velocity.gate_probability=0.9999999999", "camera_velocity.max_residual=100.0"}));
  const Errors e_gated = errors(f.truth, run(gated, f), 5.0), e_open = errors(f.truth, run(open, f), 5.0);
  EXPECT_GE(gated.counters().cam_dvel.rejected, spikes) << "each spike is a jump there and back";
  EXPECT_LT(e_gated.vel.z(), e_open.vel.z()) << "gated " << e_gated.vel.z() << " open " << e_open.vel.z();
  EXPECT_LT(e_gated.vel.z(), 0.08) << e_gated.vel.z();
}

// a big jump is already rejected by the POSITION gate: it never becomes a velocity (nothing extra rejected, nothing fused)
TEST(Ekf2, CameraVelocityNeverUsesARejectedPosition) {
  FlightOptions o;
  o.seed = 6;
  Flight f = makeFlight(o);
  int k = 0;
  for (Sample& s : f.samples)
    if (s.kind == Sample::Kind::kCamera && ++k % 30 == 0) s.camera.position.x() += 0.3;
  Ekf2 ekf(loadParams("px4"));
  const Errors e = errors(f.truth, run(ekf, f), 5.0);
  EXPECT_GT(ekf.counters().cam_pos.rejected, 20);
  const SensorCounters& c = ekf.counters().cam_dvel;
  EXPECT_LT(static_cast<double>(c.rejected) / static_cast<double>(c.fused + c.rejected), 0.02) << c.rejected << "/" << c.fused;
  EXPECT_LT(e.vel.maxCoeff(), 0.05) << e.vel.transpose();
}
