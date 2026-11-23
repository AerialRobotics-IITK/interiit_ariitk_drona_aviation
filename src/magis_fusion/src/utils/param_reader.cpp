#include "magis_fusion/utils/param_reader.hpp"

namespace magis_fusion {

using Type = ParamValue::Type;

// ============================================================================================ ParamReader

const ParamValue* ParamReader::find(const std::string& key) {
  used_.insert(key);
  auto it = params_.find(key);
  if (it == params_.end()) {
    problems_.push_back("missing parameter: " + key);
    return nullptr;
  }
  return &it->second;
}

void ParamReader::get(const std::string& key, double& out) {
  const ParamValue* v = find(key);
  if (!v) return;
  if (v->type == Type::kDouble) out = v->d;
  else if (v->type == Type::kInt) out = static_cast<double>(v->i);
  else wrongType(key, "a number");
}

void ParamReader::get(const std::string& key, int& out) {
  const ParamValue* v = find(key);
  if (!v) return;
  if (v->type == Type::kInt) out = static_cast<int>(v->i);
  else wrongType(key, "an integer");
}

void ParamReader::get(const std::string& key, bool& out) {
  const ParamValue* v = find(key);
  if (!v) return;
  if (v->type == Type::kBool) out = v->b;
  else wrongType(key, "true / false");
}

void ParamReader::get(const std::string& key, std::string& out) {
  const ParamValue* v = find(key);
  if (!v) return;
  if (v->type == Type::kString) out = v->s;
  else wrongType(key, "a string");
}

void ParamReader::get(const std::string& key, std::vector<double>& out) {
  const ParamValue* v = find(key);
  if (!v) return;
  if (v->type == Type::kDoubleArray) {
    out = v->da;
  } else if (v->type == Type::kIntArray) {
    out.assign(v->ia.begin(), v->ia.end());
  } else {
    wrongType(key, "a list of numbers");
  }
}

void ParamReader::get(const std::string& key, std::vector<int>& out) {
  const ParamValue* v = find(key);
  if (!v) return;
  if (v->type == Type::kIntArray) {
    out.clear();
    for (int64_t i : v->ia) out.push_back(static_cast<int>(i));
  } else {
    wrongType(key, "a list of integers");
  }
}

void ParamReader::get(const std::string& key, std::vector<std::string>& out) {
  const ParamValue* v = find(key);
  if (!v) return;
  if (v->type == Type::kStringArray) out = v->sa;
  else wrongType(key, "a list of strings");
}

void ParamReader::get(const std::string& key, Vec3& out) {
  std::vector<double> values;
  const size_t before = problems_.size();
  get(key, values);
  if (problems_.size() != before) return;
  if (values.size() != 3) {
    problems_.push_back(key + ": expected 3 numbers, got " + std::to_string(values.size()));
    return;
  }
  out = Vec3(values[0], values[1], values[2]);
}

void ParamReader::addProblems(const std::vector<std::string>& problems, const std::string& prefix) {
  for (const std::string& p : problems) problems_.push_back(prefix + p);
}

void ParamReader::finish(const std::vector<std::string>& owned_prefixes) {
  for (const auto& kv : params_) {
    if (used_.count(kv.first)) continue;
    for (const std::string& prefix : owned_prefixes) {
      if (kv.first.compare(0, prefix.size() + 1, prefix + ".") == 0) {
        problems_.push_back("unknown parameter (typo?): " + kv.first);
        break;
      }
    }
  }
  if (problems_.empty()) return;
  std::string text;
  for (const std::string& p : problems_) text += (text.empty() ? "" : "\n") + p;
  throw std::runtime_error(text);
}

// ============================================================================================ ekf2.yaml

const std::vector<std::string>& ekf2Sections() {
  static const std::vector<std::string> s = {"imu", "camera", "fc_attitude", "gravity", "tof", "baro", "filter",
                                             "lifecycle"};
  return s;
}

Ekf2Params readEkf2Params(ParamReader& r) {
  Ekf2Params p{};
  ImuParams& imu = p.imu;
  r.get("imu.delay", imu.delay);
  r.get("imu.gyro_noise", imu.gyro_noise);
  r.get("imu.accel_noise", imu.accel_noise);
  r.get("imu.gyro_bias_noise", imu.gyro_bias_noise);
  r.get("imu.accel_bias_noise", imu.accel_bias_noise);
  r.get("imu.gyro_bias_limit", imu.gyro_bias_limit);
  r.get("imu.accel_bias_limit", imu.accel_bias_limit);
  r.get("imu.nominal_rate", imu.nominal_rate);
  r.get("imu.timeout", imu.timeout);
  r.get("imu.max_gap", imu.max_gap);

  CameraParams& c = p.camera;
  r.getEnum<CameraInput>("camera.input", c.input,
                         {{"raw", CameraInput::kRaw}, {"cascade", CameraInput::kCascade},
                          {"gazebo", CameraInput::kGazebo}});
  r.get("camera.rate_limit", c.rate_limit);
  r.get("camera.pos_noise_xy", c.pos_noise_xy);
  r.get("camera.pos_noise_z", c.pos_noise_z);
  r.get("camera.cov_scale", c.cov_scale);
  r.get("camera.pos_gate", c.pos_gate);
  r.get("camera.use_yaw", c.use_yaw);
  r.get("camera.yaw_noise", c.yaw_noise);
  r.get("camera.yaw_gate", c.yaw_gate);
  r.get("camera.use_velocity", c.use_velocity);
  r.get("camera.vel_noise", c.vel_noise);
  r.get("camera.vel_gate", c.vel_gate);
  r.get("camera.marker_dz", c.marker_dz);
  r.get("camera.use_z_bias", c.use_z_bias);
  r.get("camera.z_bias_noise", c.z_bias_noise);
  r.get("camera.z_bias_init", c.z_bias_init);

  r.get("fc_attitude.enabled", p.fc_attitude.enabled);
  r.get("fc_attitude.delay", p.fc_attitude.delay);
  r.get("fc_attitude.noise", p.fc_attitude.noise);
  r.get("fc_attitude.gate", p.fc_attitude.gate);

  r.get("gravity.enabled", p.gravity.enabled);
  r.get("gravity.noise", p.gravity.noise);
  r.get("gravity.accel_tolerance", p.gravity.accel_tolerance);
  r.get("gravity.gate", p.gravity.gate);

  TofParams& t = p.tof;
  r.get("tof.enabled", t.enabled);
  r.get("tof.delay", t.delay);
  r.get("tof.noise", t.noise);
  r.get("tof.noise_scale", t.noise_scale);
  r.get("tof.gate", t.gate);
  r.get("tof.min_range", t.min_range);
  r.get("tof.max_range", t.max_range);
  r.get("tof.max_tilt", t.max_tilt);
  r.get("tof.mount", t.mount);
  r.get("tof.z_floor", t.z_floor);
  r.get("tof.valid_timeout", t.valid_timeout);

  r.get("baro.enabled", p.baro.enabled);
  r.get("baro.delay", p.baro.delay);
  r.get("baro.noise", p.baro.noise);
  r.get("baro.gate", p.baro.gate);
  r.get("baro.bias_noise", p.baro.bias_noise);

  FilterParams& f = p.filter;
  r.get("filter.horizon_delay", f.horizon_delay);
  r.get("filter.horizon_adaptive", f.horizon_adaptive);
  r.get("filter.horizon_min", f.horizon_min);
  r.get("filter.horizon_quantile", f.horizon_quantile);
  r.get("filter.horizon_margin", f.horizon_margin);
  r.getEnum<OutputMode>("filter.output_mode", f.output_mode,
                        {{"reintegrate", OutputMode::kReintegrate}, {"predictor", OutputMode::kPredictor}});
  r.get("filter.output_tau_vel", f.output_tau_vel);
  r.get("filter.output_tau_pos", f.output_tau_pos);
  r.get("filter.init_att_sigma", f.init_att_sigma);
  r.get("filter.init_vel_sigma", f.init_vel_sigma);
  r.get("filter.init_pos_sigma", f.init_pos_sigma);
  r.get("filter.init_gyro_bias_sigma", f.init_gyro_bias_sigma);
  r.get("filter.init_accel_bias_sigma", f.init_accel_bias_sigma);
  r.get("filter.init_samples", f.init_samples);
  r.get("filter.vel_limit", f.vel_limit);
  r.get("filter.var_min", f.var_min);

  r.get("lifecycle.coast_warn", p.lifecycle.coast_warn);
  r.get("lifecycle.coast_time", p.lifecycle.coast_time);
  r.get("lifecycle.reacquire_reset", p.lifecycle.reacquire_reset);
  r.get("lifecycle.reject_timeout", p.lifecycle.reject_timeout);

  r.addProblems(validate(p), "ekf2: ");
  return p;
}

// ============================================================================================ faults.yaml

namespace {
void readSensorFault(ParamReader& r, const std::string& sec, SensorFaultParams& f) {
  r.get(sec + ".dropouts", f.dropouts);
  r.get(sec + ".off_after", f.off_after);
  r.get(sec + ".extra_delay", f.extra_delay);
  r.get(sec + ".noise", f.noise);
  r.get(sec + ".outlier_rate", f.outlier_rate);
  r.get(sec + ".outlier_size", f.outlier_size);
  r.get(sec + ".bias", f.bias);
  r.get(sec + ".bias_at", f.bias_at);
}
}  // namespace

FaultParams readFaultParams(ParamReader& r) {
  FaultParams p{};
  r.get("faults.enabled", p.enabled);
  r.get("faults.seed", p.seed);
  readSensorFault(r, "faults.camera", p.camera);
  readSensorFault(r, "faults.imu", p.imu);
  readSensorFault(r, "faults.tof", p.tof);
  readSensorFault(r, "faults.fc_attitude", p.fc_attitude);
  r.get("faults.camera_yaw_flip_rate", p.camera_yaw_flip_rate);
  r.get("faults.imu_decimate", p.imu_decimate);
  r.addProblems(validate(p), "faults: ");
  return p;
}

// ============================================================================================ node.yaml

NodeParams readNodeParams(ParamReader& r) {
  NodeParams p{};
  r.get("node.drones", p.drones);
  r.get("node.mode", p.mode);
  r.get("node.output_rate", p.output_rate);
  r.get("node.diag_rate", p.diag_rate);
  r.get("node.imu_topic", p.imu_topic);
  r.get("node.attitude_topic", p.attitude_topic);
  r.get("node.altitude_topic", p.altitude_topic);
  r.get("node.tof_topic", p.tof_topic);
  r.get("node.markers_topic", p.markers_topic);
  r.get("node.pnp_topic", p.pnp_topic);
  r.get("node.cascade_topic", p.cascade_topic);
  r.get("node.gazebo_topic", p.gazebo_topic);
  r.get("node.out_topic", p.out_topic);
  r.get("node.diag_topic", p.diag_topic);
  r.get("node.fault_start_topic", p.fault_start_topic);
  r.get("gazebo_camera.noise_xy", p.gazebo_camera.noise_xy);
  r.get("gazebo_camera.noise_z", p.gazebo_camera.noise_z);
  r.get("gazebo_camera.noise_yaw", p.gazebo_camera.noise_yaw);
  r.get("gazebo_camera.delay", p.gazebo_camera.delay);
  r.get("gazebo_camera.rate", p.gazebo_camera.rate);
  r.get("pnp.marker_size", p.pnp.marker_size);
  r.get("pnp.r_px", p.pnp.r_px);
  r.get("pnp.camera_indices", p.pnp.camera_indices);
  r.get("pnp.camera_R_wc", p.pnp.camera_R_wc);
  r.get("pnp.camera_c", p.pnp.camera_c);
  r.addProblems(validate(p), "node: ");
  return p;
}

// ============================================================================================ tof_sim.yaml

ToFSimParams readToFSimParams(ParamReader& r) {
  ToFSimParams p{};
  r.get("tof_sim.drones", p.drones);
  r.get("tof_sim.rate", p.rate);
  r.get("tof_sim.delay", p.delay);
  r.get("tof_sim.noise", p.noise);
  r.get("tof_sim.mount", p.mount);
  r.get("tof_sim.z_floor", p.z_floor);
  r.get("tof_sim.min_range", p.min_range);
  r.get("tof_sim.max_range", p.max_range);
  r.get("tof_sim.field_of_view", p.field_of_view);
  r.get("tof_sim.truth_topic", p.truth_topic);
  r.get("tof_sim.out_topic", p.out_topic);
  if (p.rate <= 0.0) r.addProblems({"tof_sim.rate must be > 0"}, "");
  return p;
}

// ============================================================================================ recorder.yaml

RecorderParams readRecorderParams(ParamReader& r) {
  RecorderParams p{};
  r.get("recorder.drones", p.drones);
  r.get("recorder.modes", p.modes);
  r.get("recorder.out_dir", p.out_dir);
  r.get("recorder.flush_period", p.flush_period);
  r.get("recorder.odom_streams", p.odom_streams);
  r.get("recorder.ekf2_topic", p.ekf2_topic);
  r.get("recorder.imu_topic", p.imu_topic);
  r.get("recorder.attitude_topic", p.attitude_topic);
  r.get("recorder.tof_topic", p.tof_topic);
  r.get("recorder.altitude_topic", p.altitude_topic);
  if (p.flush_period <= 0.0) r.addProblems({"recorder.flush_period must be > 0"}, "");
  return p;
}

}  // namespace magis_fusion
