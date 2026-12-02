// ekf2_replay: re-run the filter offline on a recording (no ROS needed), optionally with injected sensor faults.
//
//   ekf2_replay --recording DIR --drone K --mode px4 --config CONFIG_DIR
//               [--set key=value ...] [--faults FAULTS_YAML] [--fault-t0 none|auto|SECONDS] [--out FILE.csv]
//
//   CONFIG_DIR     the package's config/ (ekf2.yaml, modes.yaml, faults.yaml are read from it)
//   --set          parameter overrides on top of the mode (tuning), e.g. --set imu.accel_noise=0.5
//   --faults       another faults YAML instead of CONFIG_DIR/faults.yaml (fault campaigns)
//   --fault-t0     when the fault clock starts: none (default), auto (first truth z > 0.5 m + 5 s), or seconds after
//                  the first IMU sample of the recording
//   --out          output rows (ODOM columns, io/recording.hpp); default: no file
// Prints one JSON line with the counters (fused / rejected / late per sensor, resets, horizon, fault counts).
#include <cstdio>
#include <iostream>
#include <string>
#include <vector>

#include "ekf_fusion/io/yaml_params.hpp"
#include "ekf_fusion/replay/replay.hpp"

using namespace ekf_fusion;

namespace {

void usage() {
  std::cerr << "usage: ekf2_replay --recording DIR --drone K --mode px4 --config CONFIG_DIR\n"
               "                   [--set key=value ...] [--faults FILE] [--fault-t0 none|auto|SECONDS] [--out FILE]\n";
}

std::string counterJson(const char* name, const SensorCounters& c) {
  char buf[160];
  std::snprintf(buf, sizeof(buf), "\"%s\":{\"fused\":%ld,\"rejected\":%ld,\"late\":%ld}", name, c.fused, c.rejected,
                c.late);
  return buf;
}

}  // namespace

int main(int argc, char** argv) {
  std::string recording, mode, config, faults_file, fault_t0 = "none", out;
  int drone = -1;
  std::vector<std::string> sets;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc) {
        usage();
        std::exit(2);
      }
      return argv[++i];
    };
    if (a == "--recording") recording = next();
    else if (a == "--drone") drone = std::stoi(next());
    else if (a == "--mode") mode = next();
    else if (a == "--config") config = next();
    else if (a == "--faults") faults_file = next();
    else if (a == "--fault-t0") fault_t0 = next();
    else if (a == "--out") out = next();
    else if (a == "--set") {
      while (i + 1 < argc && std::string(argv[i + 1]).rfind("--", 0) != 0) sets.push_back(argv[++i]);
    } else {
      usage();
      return 2;
    }
  }
  if (recording.empty() || mode.empty() || config.empty() || drone < 0) {
    usage();
    return 2;
  }

  Ekf2Params params;
  FaultParams faults;
  try {
    FlatParams flat = loadYamlFiles({config + "/ekf2.yaml", config + "/modes.yaml",
                                     faults_file.empty() ? config + "/faults.yaml" : faults_file});
    applyMode(flat, mode);
    for (const std::string& s : sets) applyOverride(flat, s);
    ParamReader reader(flat);
    params = readEkf2Params(reader);
    faults = readFaultParams(reader);
    std::vector<std::string> owned = ekf2Sections();
    owned.push_back("faults");
    reader.finish(owned);
  } catch (const std::exception& e) {
    std::cerr << "ekf2_replay: bad parameters:\n" << e.what() << std::endl;
    return 1;
  }

  ReplayOptions opt;
  if (fault_t0 == "auto") {
    opt.fault_t0 = airborneTime(recording, drone, 5.0);
  } else if (fault_t0 != "none") {
    const Table imu = readCsv(recordingPath(recording, drone, "imu"));
    if (!imu.empty()) opt.fault_t0 = imu.front()[1] + std::stod(fault_t0);
  }
  const ReplayResult r = replayDrone(recording, drone, params, faults, opt);
  if (!r.ok) {
    std::cerr << "ekf2_replay: " << r.message << std::endl;
    return 1;
  }
  if (!out.empty()) {
    CsvWriter w;
    if (!w.open(out, odomColumns())) {
      std::cerr << "ekf2_replay: cannot write " << out << std::endl;
      return 1;
    }
    for (const Row& row : r.outputs) w.write(row);
  }
  const Counters& c = r.counters;
  std::cout << "{" << counterJson("cam_pos", c.cam_pos) << "," << counterJson("cam_yaw", c.cam_yaw) << ","
            << counterJson("cam_vel", c.cam_vel) << "," << counterJson("cam_vel_diff", c.cam_dvel) << ","
            << counterJson("fc_att", c.fc_att) << ","
            << counterJson("tof", c.tof) << "," << counterJson("gravity", c.gravity) << ","
            << "\"imu\":{\"samples\":" << c.imu_samples << ",\"restamped\":" << c.imu_restamped
            << ",\"out_of_order\":" << c.imu_out_of_order << ",\"gaps\":" << c.imu_gaps << "},"
            << "\"resets\":" << c.resets << ",\"horizon\":" << r.horizon << ",\"fault_t0\":" << opt.fault_t0
            << ",\"fault_dropped\":" << r.fault_dropped << ",\"fault_altered\":" << r.fault_altered
            << ",\"outputs\":" << r.outputs.size() << "}" << std::endl;
  return 0;
}
