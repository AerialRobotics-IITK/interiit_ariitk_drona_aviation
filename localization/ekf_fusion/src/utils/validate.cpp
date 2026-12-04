// validate(): physical sanity checks on the parameters (catch a unit or sign slip in the YAML).
#include <string>
#include <vector>

#include "ekf_fusion/utils/types.hpp"

namespace ekf_fusion {

namespace {
void need(std::vector<std::string>& out, bool ok, const std::string& what) {
  if (!ok) out.push_back(what);
}
}  // namespace

std::vector<std::string> validate(const Ekf2Params& p) {
  std::vector<std::string> v;
  need(v, p.imu.nominal_rate > 0.0, "imu.nominal_rate must be > 0");
  need(v, p.imu.gyro_noise > 0.0 && p.imu.accel_noise > 0.0, "imu noises must be > 0");
  need(v, p.imu.gyro_bias_noise >= 0.0 && p.imu.accel_bias_noise >= 0.0, "imu bias noises must be >= 0");
  need(v, p.imu.timeout > 0.0 && p.imu.max_gap > 0.0, "imu.timeout and imu.max_gap must be > 0");
  need(v, p.imu.restart_gap > p.imu.timeout, "imu.restart_gap must be above imu.timeout");
  need(v, p.imu.camera_only_time >= 0.0 && p.imu.camera_only_time < p.imu.restart_gap,
       "imu.camera_only_time must be >= 0 and below imu.restart_gap");
  need(v, p.camera.pos_noise_xy > 0.0 && p.camera.pos_noise_z > 0.0, "camera.pos_noise_* must be > 0");
  need(v, p.camera.yaw_noise > 0.0 && p.camera.vel_noise > 0.0, "camera.yaw_noise / vel_noise must be > 0");
  need(v, p.camera.pos_gate > 0.0 && p.camera.yaw_gate > 0.0 && p.camera.vel_gate > 0.0, "camera gates must be > 0");
  need(v, p.camera.rate_limit >= 0.0, "camera.rate_limit must be >= 0");
  const CameraVelocityParams& cv = p.camera_velocity;
  need(v, cv.min_dt > 0.0 && cv.max_dt > cv.min_dt, "need 0 < camera_velocity.min_dt < camera_velocity.max_dt");
  need(v, cv.noise > 0.0 && cv.noise_scale > 0.0, "camera_velocity.noise / noise_scale must be > 0");
  need(v, cv.gate_probability > 0.0 && cv.gate_probability < 1.0, "camera_velocity.gate_probability must be in (0, 1)");
  need(v, cv.max_residual > 0.0, "camera_velocity.max_residual must be > 0");
  need(v, cv.warn_reject_rate > 0.0 && cv.warn_reject_rate <= 1.0, "camera_velocity.warn_reject_rate must be in (0, 1]");
  need(v, p.fc_attitude.noise > 0.0 && p.fc_attitude.gate > 0.0, "fc_attitude noise / gate must be > 0");
  need(v, p.gravity.noise > 0.0 && p.gravity.gate > 0.0, "gravity noise / gate must be > 0");
  need(v, p.tof.noise > 0.0 && p.tof.gate > 0.0, "tof noise / gate must be > 0");
  need(v, p.tof.max_range > p.tof.min_range && p.tof.min_range >= 0.0, "need 0 <= tof.min_range < tof.max_range");
  need(v, p.baro.noise > 0.0 && p.baro.gate > 0.0, "baro noise / gate must be > 0");
  need(v, p.filter.horizon_delay >= 0.0, "filter.horizon_delay must be >= 0");
  need(v, p.filter.horizon_min >= 0.0 && p.filter.horizon_min <= p.filter.horizon_delay,
       "need 0 <= filter.horizon_min <= filter.horizon_delay");
  need(v, p.filter.horizon_quantile > 0.0 && p.filter.horizon_quantile <= 1.0,
       "filter.horizon_quantile must be in (0, 1]");
  need(v, p.filter.init_samples >= 1, "filter.init_samples must be >= 1");
  need(v, p.filter.var_min > 0.0, "filter.var_min must be > 0");
  need(v, p.lifecycle.coast_time > p.lifecycle.coast_warn && p.lifecycle.coast_warn > 0.0,
       "need 0 < lifecycle.coast_warn < lifecycle.coast_time");
  need(v, p.lifecycle.reject_timeout > 0.0, "lifecycle.reject_timeout must be > 0");
  need(v, p.lifecycle.yaw_reject_timeout > 0.0 && p.lifecycle.yaw_reset_spread > 0.0,
       "lifecycle.yaw_reject_timeout and yaw_reset_spread must be > 0");
  need(v, p.imu.gap_yaw_rate >= 0.0, "imu.gap_yaw_rate must be >= 0");
  return v;
}

std::vector<std::string> validate(const FaultParams& p) {
  std::vector<std::string> v;
  const struct {
    const char* name;
    const SensorFaultParams* f;
    size_t noise, bias;
  } sensors[] = {{"camera", &p.camera, 4, 3}, {"imu", &p.imu, 2, 6}, {"tof", &p.tof, 1, 1},
                 {"fc_attitude", &p.fc_attitude, 1, 2}};
  for (const auto& s : sensors) {
    const std::string n = std::string("faults.") + s.name;
    need(v, s.f->dropouts.size() % 2 == 0, n + ".dropouts needs [start, end] pairs");
    need(v, s.f->noise.size() == s.noise, n + ".noise needs " + std::to_string(s.noise) + " values");
    need(v, s.f->bias.size() == s.bias, n + ".bias needs " + std::to_string(s.bias) + " values");
    need(v, s.f->outlier_rate >= 0.0 && s.f->outlier_rate <= 1.0, n + ".outlier_rate must be in [0, 1]");
    need(v, s.f->extra_delay >= 0.0, n + ".extra_delay must be >= 0");
  }
  need(v, p.camera_yaw_flip_rate >= 0.0 && p.camera_yaw_flip_rate <= 1.0, "faults.camera_yaw_flip_rate in [0, 1]");
  need(v, p.imu_decimate >= 1, "faults.imu_decimate must be >= 1");
  return v;
}

std::vector<std::string> validate(const NodeParams& p) {
  std::vector<std::string> v;
  need(v, !p.drones.empty(), "node.drones must not be empty");
  need(v, p.mode == "px4", "node.mode must be px4");
  need(v, p.output_rate > 0.0 && p.diag_rate > 0.0, "node rates must be > 0");
  need(v, p.pnp.camera_R_wc.size() == 9 * p.pnp.camera_indices.size() &&
              p.pnp.camera_c.size() == 3 * p.pnp.camera_indices.size(),
       "pnp.camera_R_wc needs 9 and pnp.camera_c 3 numbers per camera index");
  return v;
}

}  // namespace ekf_fusion
