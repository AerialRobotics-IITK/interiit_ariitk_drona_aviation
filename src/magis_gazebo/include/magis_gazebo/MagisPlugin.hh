/*
 * MagisPlugin: Gazebo Classic 11 model plugin connecting a vehicle to MagisV2
 * SITL over the ArduPilot JSON SITL protocol (lockstep).
 *
 *   SITL  --servo packet (UDP)-->  MagisPlugin  (apply rotor forces, step)
 *   SITL  <--JSON state (UDP)----  MagisPlugin  (after the physics step)
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#pragma once

#include <netinet/in.h>

#include <cstdint>
#include <random>
#include <string>
#include <vector>

#include <gazebo/common/common.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/transport/transport.hh>
#include <ignition/math/Vector3.hh>

namespace gazebo {

class MagisPlugin : public ModelPlugin {
 public:
  MagisPlugin ( );
  ~MagisPlugin ( ) override;
  void Load ( physics::ModelPtr model, sdf::ElementPtr sdf ) override;

 private:
  struct Rotor {
    int channel;
    ignition::math::Vector3d position;    // body FLU, m
    double direction;                     // +1: reaction torque +z (CCW from above)
    double command = 0.0;                 // normalized 0..1 after spin-up lag
    double thrustScale = 1.0;             // motor/prop mismatch (drift model)
  };

  void OnUpdateBegin ( );
  void OnUpdateEnd ( );
  bool ReceiveServo ( int timeout_ms );
  void ApplyRotorForces ( double dt );
  void SendState ( );
  void PublishRotors ( );
  void LoadDrift ( const sdf::ElementPtr &sdf );
  void StepWind ( double dt );

  physics::ModelPtr model_;
  physics::WorldPtr world_;
  physics::LinkPtr link_;
  event::ConnectionPtr updateBeginConn_;
  event::ConnectionPtr updateEndConn_;

  // link
  int sock_ = -1;
  std::string bindAddr_ = "127.0.0.1";
  int bindPort_         = 9002;
  bool lockStep_        = true;
  int timeoutMs_        = 1000;
  sockaddr_in peer_ { };
  bool havePeer_        = false;
  bool connected_       = false;
  bool replyPending_    = false;
  uint32_t lastFrame_   = 0;
  uint16_t pwm_ [ 16 ]  = { 0 };

  // airframe
  std::vector< Rotor > rotors_;
  double thrustMax_       = 0.59;    // N per rotor at full command (hover ~1500 us)
  double torquePerThrust_ = 0.01;    // m
  double motorTau_        = 0.03;    // s
  double linearDrag_      = 0.05;    // N per m/s

  // rotor commands for MagisPropVisual (~/<model>/rotor_<ch>, ~30 Hz sim time)
  transport::NodePtr node_;
  std::vector< transport::PublisherPtr > rotorPubs_;
  double lastRotorPub_ = -1.0;

  // Drift model: the imperfections that make a real Pluto drift in alt hold (no position
  // hold). Per drone random values from <drift_seed>; <drift>0</drift> turns it all off.
  bool drift_ = true;
  std::mt19937 rng_;
  std::normal_distribution< double > gauss_ { 0.0, 1.0 };
  ignition::math::Vector3d accelBias_;           // m/s², body FLU
  ignition::math::Vector3d gyroBias_;            // rad/s, body FLU
  double accelNoise_ = 0.0, gyroNoise_ = 0.0;    // white noise sigma per sample
  ignition::math::Vector3d windMean_;            // m/s, world ENU, horizontal
  ignition::math::Vector3d windGust_;            // m/s, Ornstein-Uhlenbeck state
  double gustSigma_ = 0.0, gustTau_ = 4.0;

  // state for the accelerometer (velocity differencing)
  ignition::math::Vector3d prevVel_;
  bool havePrevVel_ = false;
  ignition::math::Vector3d specificForceBody_ { 0, 0, 9.80665 };
};

}    // namespace gazebo
