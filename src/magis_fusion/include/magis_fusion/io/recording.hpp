// Recordings for offline analysis and replay: plain CSV, one file per drone and stream (no ROS).
//
//   <dir>/d<K>_<label>.csv, first line = column names, column 0 = ARRIVAL time at the recorder (ROS clock),
//   column 1 = the message header stamp. Labels and the columns after [arrival, stamp]:
//     truth      /droneK/gz/odom                 ODOM  (Gazebo ground truth)
//     odom       /droneK/odom                    ODOM  (what the controller flew on)
//     aruco_ekf  /droneK/odom_in                 ODOM  (the magis_aruco EKF)
//     pnp        /droneK/ekf2/camera_pnp         ODOM  (raw per-frame PnP of the marker centre, stamp = exposure)
//     ekf2_<m>   /droneK/ekf2/<m>/odom           ODOM  (this filter, mode m)
//     imu        /droneK/magisros/imu/data       gx gy gz ax ay az
//     att        /droneK/magisros/attitude       roll pitch yaw
//     tof        /droneK/magisros/tof            range min_range max_range
//     baro       /droneK/magisros/altitude       altitude vario
//   ODOM = px py pz qw qx qy qz vx vy vz wx wy wz c00..c22 (pose cov, position block) var_yaw tvx tvy tvz
//          (twist cov diagonal) -> 28 columns in total.
#pragma once

#include <fstream>
#include <string>
#include <vector>

#include "magis_fusion/utils/types.hpp"

namespace magis_fusion {

using Row = std::vector<double>;
using Table = std::vector<Row>;

std::string recordingPath(const std::string& dir, int drone, const std::string& label);
const std::vector<std::string>& odomColumns();

// one ODOM row from an Output (stamp = arrival = o.t)
Row odomRow(const Output& o);

class CsvWriter {
 public:
  CsvWriter() = default;
  bool open(const std::string& path, const std::vector<std::string>& columns);
  void write(const Row& row);
  void flush();
  bool isOpen() const { return out_.is_open(); }

 private:
  std::ofstream out_;
};

// whole file, header skipped; empty table if the file is missing
Table readCsv(const std::string& path);

}  // namespace magis_fusion
