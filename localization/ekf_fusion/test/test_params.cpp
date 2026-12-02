// The strict parameter contract: the shipped YAMLs load for every mode; a missing, unknown or mistyped key is refused.
#include <gtest/gtest.h>

#include "ekf_fusion/io/yaml_params.hpp"
#include "synthetic_flight.hpp"

using namespace ekf_fusion;

namespace {
FlatParams shipped(const std::string& mode) {
  const std::string dir = MAGIS_FUSION_CONFIG_DIR;
  FlatParams f = loadYamlFiles({dir + "/ekf2.yaml", dir + "/modes.yaml", dir + "/faults.yaml", dir + "/node.yaml"});
  applyMode(f, mode);
  return f;
}
}  // namespace

TEST(Params, ShippedConfigLoadsForEveryMode) {
  for (const std::string mode : {"px4"}) {
    FlatParams f = shipped(mode);
    ParamReader r(f);
    const Ekf2Params p = readEkf2Params(r);
    readFaultParams(r);
    readNodeParams(r);
    std::vector<std::string> owned = ekf2Sections();
    for (const char* s : {"node", "faults", "pnp"}) owned.push_back(s);
    EXPECT_NO_THROW(r.finish(owned)) << mode;
    EXPECT_FALSE(p.camera.use_velocity);
    EXPECT_TRUE(p.camera_velocity.enabled);
  }
}

TEST(Params, MissingUnknownAndWrongTypeAreAllReported) {
  FlatParams f = shipped("px4");
  f.erase("imu.gyro_noise");
  applyOverride(f, "imu.gyro_nosie=0.1");  // typo
  applyOverride(f, "tof.enabled=yes");     // wrong type (string)
  ParamReader r(f);
  readEkf2Params(r);
  try {
    r.finish(ekf2Sections());
    FAIL() << "should have thrown";
  } catch (const std::runtime_error& e) {
    const std::string msg = e.what();
    EXPECT_NE(msg.find("imu.gyro_noise"), std::string::npos);
    EXPECT_NE(msg.find("imu.gyro_nosie"), std::string::npos);
    EXPECT_NE(msg.find("tof.enabled"), std::string::npos);
  }
}

TEST(Params, ValidateCatchesNonsense) {
  FlatParams f = shipped("px4");
  applyOverride(f, "camera.use_velocity=true");  // a raw PnP frame has no velocity
  applyOverride(f, "lifecycle.coast_warn=1.0");  // > coast_time
  ParamReader r(f);
  readEkf2Params(r);
  EXPECT_THROW(r.finish(ekf2Sections()), std::runtime_error);
}

TEST(Params, CameraVelocityNonsenseIsRefused) {
  for (const char* bad : {"camera_velocity.gate_probability=1.5", "camera_velocity.max_dt=0.01", "camera_velocity.noise=0.0",
                          "camera_velocity.warn_reject_rate=0.0"}) {
    FlatParams f = shipped("px4");
    applyOverride(f, bad);
    ParamReader r(f);
    readEkf2Params(r);
    EXPECT_THROW(r.finish(ekf2Sections()), std::runtime_error) << bad;
  }
}

TEST(Params, UnknownModeIsRefused) {
  const std::string dir = MAGIS_FUSION_CONFIG_DIR;
  FlatParams f = loadYamlFiles({dir + "/ekf2.yaml", dir + "/modes.yaml"});
  EXPECT_THROW(applyMode(f, "px5"), std::runtime_error);
}
