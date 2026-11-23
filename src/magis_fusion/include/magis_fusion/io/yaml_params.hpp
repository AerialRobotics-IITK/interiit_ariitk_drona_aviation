// config/*.yaml -> FlatParams without ROS (yaml-cpp), for the offline replay and the tests.
//
// A file holds `<any node name>: ros__parameters: {...}` (the ROS 2 parameter-file layout used by every config file
// of this package); nested maps become dotted keys, exactly like the launch file's _flatten().
// Mode overrides (config/modes.yaml): keys "modes.<mode>.<key>" replace "<key>" for that mode; the launch file
// (launch/ekf2.launch.py, applyMode there) does the same, so the node and the replay see identical parameters.
#pragma once

#include <string>
#include <vector>

#include "magis_fusion/utils/param_reader.hpp"

namespace magis_fusion {

// all ros__parameters of the files, flattened, later files win; throws std::runtime_error on unreadable files
FlatParams loadYamlFiles(const std::vector<std::string>& paths);

// "a.b=1.5" style overrides (numbers, true / false, [1, 2, 3] lists, otherwise strings)
void applyOverride(FlatParams& params, const std::string& assignment);

// applies modes.<mode>.* on top and removes every modes.* key; throws if the mode has no section
void applyMode(FlatParams& params, const std::string& mode);

// parses one YAML scalar / flow sequence text into a ParamValue (used by applyOverride)
ParamValue parseValue(const std::string& text);

}  // namespace magis_fusion
