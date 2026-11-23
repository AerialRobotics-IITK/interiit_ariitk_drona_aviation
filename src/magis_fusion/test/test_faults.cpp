// Sensor faults: the injector does what faults.yaml says, and the filter survives it.
//   sensor OFF (camera, ToF, FC attitude, IMU), extra NOISE, OUTLIERS (camera, ToF "drone underneath"), BIAS steps,
//   DELAYS (camera latency, unmodelled IMU delay), 180 deg yaw flips, a slower IMU link.
#include <gtest/gtest.h>

#include "magis_fusion/utils/rotation.hpp"
#include "synthetic_flight.hpp"

using namespace magis_fusion;
using namespace magis_fusion::test;

namespace {
constexpr double kDeg = 180.0 / M_PI;

struct FaultRun {
  std::vector<Output> out;
  Counters counters;
  Errors err;
};

FaultRun fly(const std::vector<std::string>& faults, const std::vector<std::string>& params = {}, double duration = 30.0,
        double t_from = 5.0, unsigned seed = 11) {
  FlightOptions o;
  o.duration = duration;
  o.seed = seed;
  const Flight f = makeFlight(o);
  std::vector<std::string> fo = {"faults.enabled=true"};
  fo.insert(fo.end(), faults.begin(), faults.end());
  FaultInjector inj(loadFaults(fo));
  inj.start(0.0);
  Ekf2 ekf(loadParams("px4", params));
  FaultRun r;
  r.out = run(ekf, f, &inj);
  r.counters = ekf.counters();
  r.err = errors(f.truth, r.out, t_from);
  return r;
}
}  // namespace

// ------------------------------------------------------------------------------------------- the injector itself

TEST(FaultInjector, DropoutsDelaysAndPassThrough) {
  FaultInjector inj(loadFaults({"faults.enabled=true", "faults.camera.dropouts=[1.0,2.0]",
                                "faults.camera.extra_delay=0.05"}));
  inj.start(10.0);
  CameraSample s;
  s.arrival = 0.0;
  for (double t : {10.5, 11.5, 12.5}) {
    s.t = t;
    s.arrival = t + 0.01;
    inj.feedCamera(s);
  }
  EXPECT_EQ(inj.dropped(), 1);                       // 11.5 is inside [1, 2] s after the start
  EXPECT_TRUE(inj.takeCamera(10.55).empty());        // delayed by 50 ms
  EXPECT_EQ(inj.takeCamera(10.57).size(), 1u);
  EXPECT_EQ(inj.takeCamera(20.0).size(), 1u);
  FaultInjector off(loadFaults());                   // disabled: unchanged, at once
  off.start(0.0);
  off.feedCamera(s);
  const auto out = off.takeCamera(s.arrival);
  ASSERT_EQ(out.size(), 1u);
  EXPECT_EQ(out[0].position, s.position);
}

// ------------------------------------------------------------------------------------------- sensor OFF

TEST(Faults, CameraOffForGoodStopsTheOutput) {
  const FaultRun r = fly({"faults.camera.off_after=10.0"}, {}, 20.0);
  ASSERT_FALSE(r.out.empty());
  EXPECT_LT(r.out.back().t, 10.0 + 0.1 + 0.5 + 0.1);  // silent ~coast_time after the last frame (MoM safety rule)
}

TEST(Faults, ImuOffStopsTheOutput) {
  const FaultRun r = fly({"faults.imu.off_after=10.0"}, {}, 20.0);
  EXPECT_LT(r.out.back().t, 10.0 + 0.5 + 0.1);  // imu.timeout
}

TEST(Faults, ToFOffFallsBackToCameraHeight) {
  const FaultRun r = fly({"faults.tof.off_after=0.0"});
  EXPECT_EQ(r.counters.tof.fused, 0);
  EXPECT_LT(r.err.pos.z(), 0.008) << r.err.pos.transpose();  // camera z (10 mm sigma) + IMU
}

TEST(Faults, FcAttitudeOffTiltFromImuAndCamera) {
  const FaultRun r = fly({"faults.fc_attitude.off_after=0.0"}, {}, 40.0, 10.0);
  EXPECT_EQ(r.counters.fc_att.fused, 0);
  EXPECT_LT(r.err.rpy.head<2>().maxCoeff() * kDeg, 1.5);
}

// ------------------------------------------------------------------------------------------- NOISE

TEST(Faults, ThreeTimesNoisierCameraDegradesGracefully) {
  const FaultRun r = fly({"faults.camera.noise=[0.006,0.006,0.02,0.02]"});
  EXPECT_LT(r.err.pos.maxCoeff(), 0.012) << r.err.pos.transpose();
}

TEST(Faults, NoisyImu) {
  const FaultRun r = fly({"faults.imu.noise=[0.05,0.5]"});
  EXPECT_LT(r.err.pos.maxCoeff(), 0.012) << r.err.pos.transpose();
  EXPECT_LT(r.err.rpy.maxCoeff() * kDeg, 1.5);
}

// ------------------------------------------------------------------------------------------- OUTLIERS

TEST(Faults, CameraOutliersAreRejected) {
  const FaultRun r = fly({"faults.camera.outlier_rate=0.05", "faults.camera.outlier_size=0.3"});
  EXPECT_GT(r.counters.cam_pos.rejected, 20);
  EXPECT_LT(r.err.pos.maxCoeff(), 0.008) << r.err.pos.transpose();
  EXPECT_LT(r.err.max_pos, 0.05);
}

TEST(Faults, ToFDroneUnderneathIsRejected) {
  const FaultRun r = fly({"faults.tof.outlier_rate=0.1", "faults.tof.outlier_size=-0.5"});
  EXPECT_GT(r.counters.tof.rejected, 50);
  EXPECT_LT(r.err.pos.z(), 0.008);
}

TEST(Faults, YawFlipsAreRejected) {
  const FaultRun r = fly({"faults.camera_yaw_flip_rate=0.05"});
  EXPECT_GT(r.counters.cam_yaw.rejected, 20);
  EXPECT_LT(r.err.rpy.z() * kDeg, 0.6);
}

// ------------------------------------------------------------------------------------------- BIAS steps

TEST(Faults, GyroBiasStepIsTracked) {
  const FaultRun r = fly({"faults.imu.bias=[0.03,-0.03,0.02,0.0,0.0,0.0]", "faults.imu.bias_at=10.0"}, {}, 40.0, 25.0);
  EXPECT_LT(r.err.rpy.maxCoeff() * kDeg, 1.0);
  EXPECT_LT(r.err.pos.maxCoeff(), 0.008);
}

TEST(Faults, CameraBiasShiftsThePositionButNothingDiverges) {
  // a calibration offset is not observable from the IMU: the estimate follows the camera, as it should
  const FaultRun r = fly({"faults.camera.bias=[0.02,0.0,0.0]", "faults.camera.bias_at=10.0"}, {}, 30.0, 15.0);
  EXPECT_LT(std::abs(r.err.pos.x() - 0.02), 0.006);
}

// ------------------------------------------------------------------------------------------- DELAYS

TEST(Faults, LargerCameraLatencyIsAbsorbedByTheAdaptiveHorizon) {
  const FaultRun r = fly({"faults.camera.extra_delay=0.1"});  // 0.1 -> 0.2 s total
  EXPECT_LT(r.counters.cam_pos.late, 10);
  EXPECT_LT(r.err.pos.maxCoeff(), 0.008) << r.err.pos.transpose();
}

TEST(Faults, CameraLatencyBeyondTheMaximumHorizonDropsFrames) {
  const FaultRun r = fly({"faults.camera.extra_delay=0.3"});  // 0.4 s > horizon_delay 0.25: every frame is late
  EXPECT_GT(r.counters.cam_pos.late, 500);
  EXPECT_TRUE(r.out.empty() || r.out.back().t < 6.0);   // never TRACKING for long: no output instead of a wrong one
}

TEST(Faults, UnmodelledImuDelay) {
  const FaultRun r = fly({"faults.imu.extra_delay=0.02"});  // IMU 20 ms older than the filter assumes
  EXPECT_LT(r.err.pos.maxCoeff(), 0.012) << r.err.pos.transpose();
}

TEST(Faults, SlowImuLink) {
  const FaultRun r = fly({"faults.imu_decimate=4"}, {"imu.nominal_rate=25.0"});  // 100 -> 25 Hz
  EXPECT_LT(r.err.pos.maxCoeff(), 0.01) << r.err.pos.transpose();
}

// ------------------------------------------------------------------------------------------- regressions found by
// the offline fault campaign (docs/RESULTS.md)

TEST(Faults, CameraJumpIsFollowedAfterTheRejectTimeout) {
  // the camera suddenly reports 0.3 m off for good (a wrong marker id / the camera was bumped): first rejected by the
  // gate, then, after lifecycle.reject_timeout, the position is reset to it instead of drifting on the IMU forever
  const FaultRun r = fly({"faults.camera.bias=[0.3,0.0,0.0]", "faults.camera.bias_at=10.0"}, {}, 20.0, 12.0);
  EXPECT_GE(r.counters.resets, 1);
  EXPECT_LT(std::abs(r.err.pos.x() - 0.3), 0.01) << r.err.pos.transpose();  // follows the (biased) camera
  EXPECT_LT(r.err.pos.y(), 0.01);
}

TEST(Faults, ImuDropoutIsBridgedWithConstantVelocity) {
  // 0.3 s without IMU: the horizon and the output go on with constant velocity, the camera keeps being fused.
  // Physical limit: the unknown acceleration (up to ~0.5 m/s^2 in this flight) over the gap + the 0.1 s camera delay,
  // 1/2 a T^2 ~ 4 cm. Before the fix (a held stale IMU sample, frozen horizon and output): 15 cm.
  const FaultRun r = fly({"faults.imu.dropouts=[10.0,10.3,20.0,20.3]"});
  EXPECT_LT(r.err.max_pos, 0.05) << r.err.max_pos;
  EXPECT_LT(r.err.pos.maxCoeff(), 0.008);
}
