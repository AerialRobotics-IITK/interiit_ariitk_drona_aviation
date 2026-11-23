#include "magis_fusion/io/yaml_params.hpp"

#include <yaml-cpp/yaml.h>

#include <stdexcept>

namespace magis_fusion {

namespace {

using Type = ParamValue::Type;

bool isInt(const std::string& s) {
  if (s.empty()) return false;
  size_t i = (s[0] == '-' || s[0] == '+') ? 1 : 0;
  if (i == s.size()) return false;
  for (; i < s.size(); ++i)
    if (!std::isdigit(static_cast<unsigned char>(s[i]))) return false;
  return true;
}

bool isDouble(const std::string& s, double& out) {
  if (s.empty()) return false;
  char* end = nullptr;
  out = std::strtod(s.c_str(), &end);
  return end && *end == '\0';
}

ParamValue scalar(const std::string& s) {
  ParamValue v;
  double d = 0.0;
  if (s == "true" || s == "True") {
    v.type = Type::kBool;
    v.b = true;
  } else if (s == "false" || s == "False") {
    v.type = Type::kBool;
    v.b = false;
  } else if (isInt(s)) {
    v.type = Type::kInt;
    v.i = std::stoll(s);
  } else if (isDouble(s, d)) {
    v.type = Type::kDouble;
    v.d = d;
  } else {
    v.type = Type::kString;
    v.s = s;
  }
  return v;
}

// a YAML sequence -> int / double / string array (ints are promoted when any element is a double)
ParamValue sequence(const std::vector<std::string>& items) {
  ParamValue v;
  bool all_int = true, all_num = true;
  for (const std::string& s : items) {
    const ParamValue e = scalar(s);
    all_int = all_int && e.type == Type::kInt;
    all_num = all_num && (e.type == Type::kInt || e.type == Type::kDouble);
  }
  if (all_int) {
    v.type = Type::kIntArray;
    for (const std::string& s : items) v.ia.push_back(std::stoll(s));
  } else if (all_num) {
    v.type = Type::kDoubleArray;
    for (const std::string& s : items) v.da.push_back(std::strtod(s.c_str(), nullptr));
  } else {
    v.type = Type::kStringArray;
    v.sa = items;
  }
  return v;
}

void flatten(const YAML::Node& node, const std::string& prefix, FlatParams& out) {
  if (node.IsMap()) {
    for (const auto& kv : node) flatten(kv.second, prefix.empty() ? kv.first.as<std::string>()
                                                                   : prefix + "." + kv.first.as<std::string>(), out);
  } else if (node.IsSequence()) {
    std::vector<std::string> items;
    for (const auto& e : node) items.push_back(e.as<std::string>());
    out[prefix] = sequence(items);
  } else if (node.IsScalar()) {
    out[prefix] = scalar(node.as<std::string>());
  }
}

}  // namespace

ParamValue parseValue(const std::string& text) {
  if (text.size() >= 2 && text.front() == '[' && text.back() == ']') {
    std::vector<std::string> items;
    std::string cur;
    for (size_t i = 1; i + 1 < text.size(); ++i) {
      if (text[i] == ',') {
        items.push_back(cur);
        cur.clear();
      } else if (text[i] != ' ') {
        cur += text[i];
      }
    }
    if (!cur.empty()) items.push_back(cur);
    return sequence(items);
  }
  return scalar(text);
}

FlatParams loadYamlFiles(const std::vector<std::string>& paths) {
  FlatParams out;
  for (const std::string& path : paths) {
    YAML::Node doc;
    try {
      doc = YAML::LoadFile(path);
    } catch (const std::exception& e) {
      throw std::runtime_error("cannot read " + path + ": " + e.what());
    }
    for (const auto& node_entry : doc) {
      const YAML::Node params = node_entry.second["ros__parameters"];
      if (params) flatten(params, "", out);
    }
  }
  return out;
}

void applyOverride(FlatParams& params, const std::string& assignment) {
  const size_t eq = assignment.find('=');
  if (eq == std::string::npos) throw std::runtime_error("override must be key=value: " + assignment);
  params[assignment.substr(0, eq)] = parseValue(assignment.substr(eq + 1));
}

void applyMode(FlatParams& params, const std::string& mode) {
  const std::string own = "modes." + mode + ".";
  FlatParams out;
  bool found = false;
  for (const auto& kv : params)
    if (kv.first.compare(0, 6, "modes.") != 0) out[kv.first] = kv.second;
  for (const auto& kv : params) {
    if (kv.first.compare(0, own.size(), own) == 0) {
      out[kv.first.substr(own.size())] = kv.second;
      found = true;
    }
  }
  if (!found) throw std::runtime_error("config/modes.yaml has no section for mode '" + mode + "'");
  params = out;
}

}  // namespace magis_fusion
