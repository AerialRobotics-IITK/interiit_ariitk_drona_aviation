#include "magis_fusion/replay/replay.hpp"

#include <algorithm>
#include <cmath>

#include "magis_fusion/estimator/ekf2.hpp"
#include "magis_fusion/faults/fault_injector.hpp"
#include "magis_fusion/utils/rotation.hpp"

namespace magis_fusion {

namespace {

enum class Src { kImu, kAtt, kTof, kBaro, kCamera };

struct Ev {
  double avail;  // when the node would have had it
  Src src;
  const Row* row;
};

// recorder lag at an arrival time, from the IMU stream (see the header)
class RecorderLag {
 public:
  explicit RecorderLag(const Table& imu) {
    if (imu.size() < 10) return;
    for (const Row& r : imu) {
      arr_.push_back(r[0]);
      lag_.push_back(std::max(r[0] - r[1], 0.0));
    }
    std::vector<double> m(lag_.size());
    size_t lo = 0;
    for (size_t i = 0; i < lag_.size(); ++i) {  // running minimum over +-0.2 s (plain, the tables are small)
      while (arr_[lo] < arr_[i] - 0.2) ++lo;
      double v = lag_[i];
      for (size_t j = lo; j < lag_.size() && arr_[j] <= arr_[i] + 0.2; ++j) v = std::min(v, lag_[j]);
      m[i] = v;
    }
    lag_ = m;
  }
  double at(double t) const {
    if (arr_.empty()) return 0.0;
    auto it = std::lower_bound(arr_.begin(), arr_.end(), t);
    if (it == arr_.end()) return lag_.back();
    return lag_[static_cast<size_t>(it - arr_.begin())];
  }

 private:
  std::vector<double> arr_, lag_;
};

}  // namespace

double airborneTime(const std::string& dir, int drone, double settle) {
  const Table truth = readCsv(recordingPath(dir, drone, "truth"));
  for (const Row& r : truth)
    if (r[4] > 0.5) return r[1] + settle;
  return -1.0;
}

ReplayResult replayDrone(const std::string& dir, int drone, const Ekf2Params& params, const FaultParams& faults,
                         const ReplayOptions& options) {
  ReplayResult res;
  const Table imu = readCsv(recordingPath(dir, drone, "imu"));
  const Table att = readCsv(recordingPath(dir, drone, "att"));
  const Table tof = readCsv(recordingPath(dir, drone, "tof"));
  const Table baro = readCsv(recordingPath(dir, drone, "baro"));
  const bool raw = params.camera.input == CameraInput::kRaw;
  if (params.camera.input == CameraInput::kGazebo) {
    res.message = "replay supports camera.input raw and cascade";
    return res;
  }
  const Table cam = readCsv(recordingPath(dir, drone, raw ? "pnp" : "aruco_ekf"));
  if (imu.size() < 100 || cam.size() < 10) {
    res.message = "recording has too few imu / camera rows for drone " + std::to_string(drone);
    return res;
  }
  res.t_first = imu.front()[1];
  const RecorderLag lag(imu);

  std::vector<Ev> ev;
  ev.reserve(imu.size() + att.size() + tof.size() + baro.size() + cam.size());
  for (const Row& r : imu) ev.push_back({r[1], Src::kImu, &r});
  for (const Row& r : att) ev.push_back({r[1], Src::kAtt, &r});
  for (const Row& r : tof) ev.push_back({r[1], Src::kTof, &r});
  for (const Row& r : baro) ev.push_back({r[1], Src::kBaro, &r});
  for (const Row& r : cam) ev.push_back({std::max(r[1], r[0] - lag.at(r[0])), Src::kCamera, &r});
  std::stable_sort(ev.begin(), ev.end(), [](const Ev& a, const Ev& b) { return a.avail < b.avail; });

  Ekf2 ekf(params);
  FaultInjector inj(faults);

  auto drain = [&](double now) {
    if (!inj.started() && options.fault_t0 >= 0.0 && now >= options.fault_t0) inj.start(options.fault_t0);
    for (const ImuSample& s : inj.takeImu(now)) ekf.addImu(s);
    for (const AttitudeSample& s : inj.takeAttitude(now)) ekf.addAttitude(s);
    for (const RangeSample& s : inj.takeRange(now)) ekf.addRange(s);
    for (const CameraSample& s : inj.takeCamera(now)) ekf.addCamera(s);
    ekf.update(now);
  };

  const double dt_out = 1.0 / options.out_rate;
  double t_out = ev.front().avail;
  for (const Ev& e : ev) {
    while (t_out < e.avail) {
      drain(t_out);
      if (auto o = ekf.output(t_out)) res.outputs.push_back(odomRow(*o));
      t_out += dt_out;
    }
    if (!inj.started() && options.fault_t0 >= 0.0 && e.avail >= options.fault_t0) inj.start(options.fault_t0);
    const Row& r = *e.row;
    switch (e.src) {
      case Src::kImu: {
        ImuSample s;
        s.arrival = r[1];  // magisros stamp = its arrival
        s.t = r[1] - params.imu.delay;
        s.gyro = Vec3(r[2], r[3], r[4]);
        s.accel = Vec3(r[5], r[6], r[7]);
        inj.feedImu(s);
        break;
      }
      case Src::kAtt: {
        AttitudeSample s;
        s.arrival = r[1];
        s.t = r[1] - params.fc_attitude.delay;
        s.roll = r[2];
        s.pitch = r[3];
        inj.feedAttitude(s);
        break;
      }
      case Src::kTof: {
        if (!(r[2] >= r[3] && r[2] <= r[4])) break;  // outside the sensor's range: no reading
        RangeSample s;
        s.arrival = r[1];
        s.t = r[1] - params.tof.delay;
        s.range = r[2];
        inj.feedRange(s);
        break;
      }
      case Src::kBaro: {
        BaroSample s;
        s.arrival = r[1];
        s.t = r[1] - params.baro.delay;
        s.altitude = r[2];
        ekf.addBaro(s);  // the baro is not part of the fault campaign
        break;
      }
      case Src::kCamera: {
        CameraSample s;
        s.t = r[1];
        s.arrival = e.avail;
        s.position = Vec3(r[2], r[3], r[4]);
        Mat3 c;
        c << r[15], r[16], r[17], r[18], r[19], r[20], r[21], r[22], r[23];
        s.has_cov = c.cwiseAbs().maxCoeff() > 0.0;
        s.cov = c;
        s.yaw = yawFromQuat(Quat(r[5], r[6], r[7], r[8]).normalized());
        s.has_yaw = true;
        s.var_yaw = r[24];
        if (!raw && params.camera.use_velocity) {
          s.has_velocity = true;
          s.velocity = Vec3(r[9], r[10], r[11]);
          s.var_velocity = std::max({r[25], r[26], r[27]});
        }
        inj.feedCamera(s);
        break;
      }
    }
    drain(e.avail);
  }
  res.counters = ekf.counters();
  res.fault_dropped = inj.dropped();
  res.fault_altered = inj.altered();
  res.horizon = ekf.horizon();
  res.ok = true;
  return res;
}

}  // namespace magis_fusion
