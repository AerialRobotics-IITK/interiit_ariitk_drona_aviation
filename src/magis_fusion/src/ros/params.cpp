#include "magis_fusion/ros/params.hpp"

namespace magis_fusion {

FlatParams flatParamsFromNode(rclcpp::Node& node) {
  using rclcpp::ParameterType;
  FlatParams out;
  const auto& overrides = node.get_node_parameters_interface()->get_parameter_overrides();
  for (const auto& kv : overrides) {
    const rclcpp::ParameterValue& v = kv.second;
    ParamValue p;
    switch (v.get_type()) {
      case ParameterType::PARAMETER_BOOL: p.type = ParamValue::Type::kBool; p.b = v.get<bool>(); break;
      case ParameterType::PARAMETER_INTEGER: p.type = ParamValue::Type::kInt; p.i = v.get<int64_t>(); break;
      case ParameterType::PARAMETER_DOUBLE: p.type = ParamValue::Type::kDouble; p.d = v.get<double>(); break;
      case ParameterType::PARAMETER_STRING: p.type = ParamValue::Type::kString; p.s = v.get<std::string>(); break;
      case ParameterType::PARAMETER_INTEGER_ARRAY:
        p.type = ParamValue::Type::kIntArray;
        p.ia = v.get<std::vector<int64_t>>();
        break;
      case ParameterType::PARAMETER_DOUBLE_ARRAY:
        p.type = ParamValue::Type::kDoubleArray;
        p.da = v.get<std::vector<double>>();
        break;
      case ParameterType::PARAMETER_STRING_ARRAY:
        p.type = ParamValue::Type::kStringArray;
        p.sa = v.get<std::vector<std::string>>();
        break;
      default:
        continue;  // byte / bool arrays: not used by this package
    }
    out[kv.first] = p;
  }
  return out;
}

void declareUsed(rclcpp::Node& node, const ParamReader& reader) {
  const auto& overrides = node.get_node_parameters_interface()->get_parameter_overrides();
  for (const std::string& key : reader.used()) {
    auto it = overrides.find(key);
    if (it != overrides.end() && !node.has_parameter(key)) node.declare_parameter(key, it->second);
  }
}

std::string formatTopic(std::string pattern, int k, const std::string& mode, int c) {
  auto replace = [&pattern](const std::string& key, const std::string& value) {
    for (size_t pos = pattern.find(key); pos != std::string::npos; pos = pattern.find(key, pos + value.size()))
      pattern.replace(pos, key.size(), value);
  };
  replace("{k}", std::to_string(k));
  if (!mode.empty()) replace("{mode}", mode);
  if (c >= 0) replace("{c}", std::to_string(c));
  return pattern;
}

}  // namespace magis_fusion
