// The strict parameter contract: the shipped YAMLs load for every mode; a missing, unknown or mistyped key is refused.
#include <gtest/gtest.h>

#include "magis_fusion/io/yaml_params.hpp"
#include "synthetic_flight.hpp"

using namespace magis_fusion;

namespace {
FlatParams shipped(const std::string& mode) {
  const std::string dir = MAGIS_FUSION_CONFIG_DIR;
  FlatParams f = loadYamlFiles({dir + "/ekf2.yaml", dir + "/modes.yaml", dir + "/faults.yaml", dir + "/node.yaml"});
  applyMode(f, mode);
  return f;
}
}  // namespace

TEST(Params, ShippedConfigLoadsForEveryMode) {
  for (const std::string mode : {"px4", "cascade", "gazebo"}) {
    FlatParams f = shipped(mode);
    ParamReader r(f);
    const Ekf2Params p = readEkf2Params(r);
    readFaultParams(r);
    readNodeParams(r);
    std::vector<std::string> owned = ekf2Sections();
    for (const char* s : {"node", "faults", "gazebo_camera", "pnp"}) owned.push_back(s);
    EXPECT_NO_THROW(r.finish(owned)) << mode;
    if (mode == "cascade") {
      EXPECT_EQ(p.camera.input, CameraInput::kCascade);
      EXPECT_TRUE(p.camera.use_velocity);
      EXPECT_DOUBLE_EQ(p.camera.marker_dz, 0.0);
    }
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

TEST(Params, UnknownModeIsRefused) {
  const std::string dir = MAGIS_FUSION_CONFIG_DIR;
  FlatParams f = loadYamlFiles({dir + "/ekf2.yaml", dir + "/modes.yaml"});
  EXPECT_THROW(applyMode(f, "px5"), std::runtime_error);
}
