// Offline replay of one drone's recording through FaultInjector -> Ekf2, with the time conventions of the ROS node
// (no ROS). Used by the ekf2_replay program (tuning, fault campaigns) and the tests.
//
// Availability: when would the node have had each message?
//   telemetry (imu, att, tof, baro): magisros stamps them on reception, so at their stamp;
//   camera (pnp / aruco_ekf): at the recorder's arrival minus the recorder's OWN lag. That lag is measured on the IMU
//   stream (stamp = reception, so arrival - stamp is only DDS + recorder queueing): its running minimum over +-0.2 s.
//   Without this correction a recorder hiccup looks like a camera stall and the replay is pessimistic.
// Measurement times: imu / att / tof / baro = stamp - the configured delay; camera = its stamp (exposure, or "now" for
// the cascade input). The output is sampled on a fixed grid (out_rate) of "now" times.
#pragma once

#include <string>

#include "magis_fusion/io/recording.hpp"
#include "magis_fusion/utils/types.hpp"

namespace magis_fusion {

struct ReplayOptions {
  double out_rate = 100.0;  // Hz, output grid
  double fault_t0 = -1.0;   // s (absolute ROS time) when the fault clock starts; < 0: never
};

struct ReplayResult {
  Table outputs;            // ODOM rows (recording.hpp), one per grid time while the filter publishes
  Counters counters;        // filter counters at the end
  long fault_dropped = 0, fault_altered = 0;
  double horizon = 0.0;     // final fusion horizon [s]
  double t_first = 0.0;     // first IMU stamp of the recording
  bool ok = false;          // false: the recording lacks the streams this mode needs
  std::string message;
};

ReplayResult replayDrone(const std::string& dir, int drone, const Ekf2Params& params, const FaultParams& faults,
                         const ReplayOptions& options);

// absolute time of "airborne and settled": first truth z > 0.5 m, + settle seconds (fault campaigns start there)
double airborneTime(const std::string& dir, int drone, double settle);

}  // namespace magis_fusion
