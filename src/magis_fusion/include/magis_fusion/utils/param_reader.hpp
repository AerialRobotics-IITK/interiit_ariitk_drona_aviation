// Strict parameter reading without ROS: the ONE place that knows every key name of config/*.yaml.
//
// The ROS node (ros/params.cpp) turns its parameter overrides into FlatParams, the offline replay (replay/) turns the
// YAML files (read with yaml-cpp) into FlatParams; both then call the read*() functions below. There are no defaults:
// a missing key, a key of the wrong type, or an UNKNOWN key inside a section this program owns (a typo) is collected,
// and ParamReader::finish() throws ONE std::runtime_error listing all of them (as magis_swarm_control's ros/params).
#pragma once

#include <cstdint>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "magis_fusion/utils/types.hpp"

namespace magis_fusion {

struct ParamValue {
  enum class Type { kBool, kInt, kDouble, kString, kBoolArray, kIntArray, kDoubleArray, kStringArray };
  Type type = Type::kDouble;
  bool b = false;
  int64_t i = 0;
  double d = 0.0;
  std::string s;
  std::vector<int64_t> ia;
  std::vector<double> da;
  std::vector<std::string> sa;
};

using FlatParams = std::map<std::string, ParamValue>;  // "imu.gyro_noise" -> value

class ParamReader {
 public:
  explicit ParamReader(FlatParams params) : params_(std::move(params)) {}  // owns a copy: no dangling reference

  void get(const std::string& key, double& out);
  void get(const std::string& key, int& out);
  void get(const std::string& key, bool& out);
  void get(const std::string& key, std::string& out);
  void get(const std::string& key, std::vector<double>& out);
  void get(const std::string& key, std::vector<int>& out);
  void get(const std::string& key, std::vector<std::string>& out);
  void get(const std::string& key, Vec3& out);  // a list of exactly 3 numbers

  // a string that must be one of a few words
  template <typename E>
  void getEnum(const std::string& key, E& out, const std::vector<std::pair<std::string, E>>& allowed) {
    std::string text;
    const size_t before = problems_.size();
    get(key, text);
    if (problems_.size() != before) return;
    for (const auto& item : allowed) {
      if (item.first == text) {
        out = item.second;
        return;
      }
    }
    std::string list;
    for (const auto& item : allowed) list += (list.empty() ? "" : " | ") + item.first;
    problems_.push_back(key + ": '" + text + "' is not one of " + list);
  }

  void addProblems(const std::vector<std::string>& problems, const std::string& prefix);

  // Throws if anything was missing / wrong, or if a key under one of `owned_prefixes` was never read (unknown key).
  void finish(const std::vector<std::string>& owned_prefixes);

  const std::set<std::string>& used() const { return used_; }

 private:
  const ParamValue* find(const std::string& key);
  void wrongType(const std::string& key, const char* want) { problems_.push_back(key + ": expected " + want); }

  const FlatParams params_;
  std::set<std::string> used_;
  std::vector<std::string> problems_;
};

// The key sets of each config file. Each read*() reads its section and validates it.
Ekf2Params readEkf2Params(ParamReader& r);         // ekf2.yaml (after the mode's overrides from modes.yaml)
FaultParams readFaultParams(ParamReader& r);       // faults.yaml
NodeParams readNodeParams(ParamReader& r);         // node.yaml (+ launch: node.drones, node.mode, pnp.camera_*)
ToFSimParams readToFSimParams(ParamReader& r);     // tof_sim.yaml
RecorderParams readRecorderParams(ParamReader& r); // recorder.yaml

// The sections each program owns (unknown keys there are errors).
const std::vector<std::string>& ekf2Sections();    // imu, camera, fc_attitude, gravity, tof, baro, filter, lifecycle

}  // namespace magis_fusion
