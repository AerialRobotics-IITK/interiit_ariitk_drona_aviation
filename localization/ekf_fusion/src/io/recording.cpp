#include "ekf_fusion/io/recording.hpp"

#include <cstdio>
#include <sstream>

namespace ekf_fusion {

std::string recordingPath(const std::string& dir, int drone, const std::string& label) {
  return dir + "/d" + std::to_string(drone) + "_" + label + ".csv";
}

const std::vector<std::string>& odomColumns() {
  static const std::vector<std::string> c = {
      "arrival", "stamp", "px", "py", "pz", "qw", "qx", "qy", "qz", "vx", "vy", "vz", "wx", "wy", "wz",
      "c00", "c01", "c02", "c10", "c11", "c12", "c20", "c21", "c22", "var_yaw", "tvx", "tvy", "tvz"};
  return c;
}

Row odomRow(const Output& o) {
  Row r = {o.t, o.t, o.p.x(), o.p.y(), o.p.z(), o.q.w(), o.q.x(), o.q.y(), o.q.z(),
           o.v.x(), o.v.y(), o.v.z(), o.w.x(), o.w.y(), o.w.z()};
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) r.push_back(o.cov_p(i, j));
  r.push_back(o.cov_att(2, 2));
  for (int i = 0; i < 3; ++i) r.push_back(o.cov_v(i, i));
  return r;
}

bool CsvWriter::open(const std::string& path, const std::vector<std::string>& columns) {
  out_.open(path, std::ios::out | std::ios::trunc);
  if (!out_.is_open()) return false;
  for (size_t i = 0; i < columns.size(); ++i) out_ << (i ? "," : "") << columns[i];
  out_ << "\n";
  return true;
}

void CsvWriter::write(const Row& row) {
  char buf[32];
  for (size_t i = 0; i < row.size(); ++i) {
    // %.17g: a double round-trips. %.9g kept 9 digits, so a wall-clock stamp (1.8e9 s, the real drones) lost everything below 1 s.
    std::snprintf(buf, sizeof(buf), "%.17g", row[i]);
    if (i) out_ << ',';
    out_ << buf;
  }
  out_ << '\n';
}

void CsvWriter::flush() { out_.flush(); }

Table readCsv(const std::string& path) {
  Table t;
  std::ifstream in(path);
  if (!in.is_open()) return t;
  std::string line;
  std::getline(in, line);  // header
  while (std::getline(in, line)) {
    if (line.empty()) continue;
    Row r;
    std::stringstream ss(line);
    std::string cell;
    while (std::getline(ss, cell, ',')) r.push_back(std::strtod(cell.c_str(), nullptr));
    t.push_back(std::move(r));
  }
  return t;
}

}  // namespace ekf_fusion
