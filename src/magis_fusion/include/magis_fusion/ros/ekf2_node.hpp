// Ekf2Node: one ekf2 filter per drone for ONE camera-input mode (the launch file starts one process per drone and
// mode, so the filters spread over the CPU cores).
//
//   inputs per drone K (measurement time used by the filter)
//     /droneK/magisros/imu/data   sensor_msgs/Imu               stamp - imu.delay   (magisros stamps on arrival)
//     /droneK/magisros/attitude   geometry_msgs/Vector3Stamped  stamp - fc_attitude.delay
//     /droneK/magisros/tof        sensor_msgs/Range             stamp - tof.delay
//     /droneK/magisros/altitude   magisros_msgs/Altitude        stamp - baro.delay
//     camera, by camera.input (modes.yaml):
//       raw      /camC/markers  magis_aruco_msgs/MarkerDetections -> per-frame PnP here (camera/pnp_camera)
//       cascade  /droneK/odom_in  the magis_aruco EKF (100 Hz, stamped "now", world velocity)
//       gazebo   /droneK/gz/odom  ground truth + gazebo_camera noise / rate / delay (no camera rendering needed)
//     node.fault_start_topic (std_msgs/Empty): starts the fault clock of faults.yaml
//   outputs
//     /droneK/ekf2/<mode>/odom    nav_msgs/Odometry at node.output_rate, ONLY while TRACKING / COASTING (silent when
//                                 LOST, so magis_swarm_control's odometry timeout lands the drone): pose + covariance,
//                                 twist.linear = WORLD-frame velocity (as magis_aruco's odom_in, which the controller
//                                 expects), twist.angular = body rates (gyro - estimated bias)
//     /droneK/ekf2/<mode>/diag    diagnostic_msgs/DiagnosticArray: status, biases, horizon, counters
//     /droneK/ekf2/camera_pnp     nav_msgs/Odometry, raw mode only: the per-frame PnP (marker centre, stamp = exposure)
#pragma once

#include <deque>
#include <map>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <magis_aruco_msgs/msg/marker_detections.hpp>
#include <magisros_msgs/msg/altitude.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/range.hpp>
#include <std_msgs/msg/empty.hpp>

#include "magis_fusion/camera/pnp_camera.hpp"
#include "magis_fusion/estimator/ekf2.hpp"
#include "magis_fusion/faults/fault_injector.hpp"

namespace magis_fusion {

class Ekf2Node : public rclcpp::Node {
 public:
  Ekf2Node();

 private:
  struct Drone {
    int id = 0;
    std::unique_ptr<Ekf2> ekf;
    std::unique_ptr<FaultInjector> faults;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub, pnp_pub;
    rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub;
    Status last_status = Status::kInit;
    long published = 0;
    std::deque<CameraSample> gazebo_pending;  // gazebo input: synthetic frames waiting for their delay
    double gazebo_last = -1e9;
  };

  double nowSec() { return now().seconds(); }
  Drone* drone(int id);

  void onImu(int id, const sensor_msgs::msg::Imu::SharedPtr m);
  void onAttitude(int id, const geometry_msgs::msg::Vector3Stamped::SharedPtr m);
  void onRange(int id, const sensor_msgs::msg::Range::SharedPtr m);
  void onAltitude(int id, const magisros_msgs::msg::Altitude::SharedPtr m);
  void onCascade(int id, const nav_msgs::msg::Odometry::SharedPtr m);
  void onTruth(int id, const nav_msgs::msg::Odometry::SharedPtr m);
  void onMarkers(const magis_aruco_msgs::msg::MarkerDetections::SharedPtr m);
  void onFaultStart();

  void drain(Drone& d, double now);  // fault injector -> filter
  void tick();                        // output timer
  void publishDiagnostics();
  void publishOdom(Drone& d, const Output& o);

  Ekf2Params ekf_params_;
  NodeParams node_params_;
  FaultParams fault_params_;
  std::unique_ptr<PnpCamera> pnp_;
  std::map<int, Drone> drones_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  rclcpp::TimerBase::SharedPtr output_timer_, diag_timer_;
  std::mt19937 rng_{12345};  // gazebo input noise (deterministic)
  double gaussian(double sigma);
};

}  // namespace magis_fusion
