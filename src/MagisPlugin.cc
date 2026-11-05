/*
 * MagisPlugin: Gazebo Classic 11 <-> MagisV2 SITL (ArduPilot JSON protocol).
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include "magis_gazebo/MagisPlugin.hh"

#include <arpa/inet.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <sstream>

#include <gazebo/msgs/any.pb.h>
#include <ignition/math/Pose3.hh>
#include <ignition/math/Quaternion.hh>

namespace gazebo {

GZ_REGISTER_MODEL_PLUGIN ( MagisPlugin )

namespace {

constexpr uint16_t kServoMagic16 = 18458;

#pragma pack( push, 1 )
struct ServoPacket {
  uint16_t magic;
  uint16_t frame_rate;
  uint32_t frame_count;
  uint16_t pwm [ 16 ];
};
#pragma pack( pop )

template < typename T >
T param ( const sdf::ElementPtr &sdf, const std::string &name, const T &def ) {
  return sdf->HasElement ( name ) ? sdf->Get< T > ( name ) : def;
}

}    // namespace

MagisPlugin::MagisPlugin ( ) = default;

MagisPlugin::~MagisPlugin ( ) {
  if ( sock_ >= 0 ) close ( sock_ );
}

void MagisPlugin::Load ( physics::ModelPtr model, sdf::ElementPtr sdf ) {
  model_ = model;
  world_ = model->GetWorld ( );

  const std::string linkName = param< std::string > ( sdf, "link_name", "base_link" );
  link_                      = model_->GetLink ( linkName );
  if ( ! link_ ) {
    gzerr << "[MagisPlugin] link '" << linkName << "' not found in model " << model_->GetName ( ) << "\n";
    return;
  }

  bindAddr_        = param< std::string > ( sdf, "fdm_addr", bindAddr_ );
  bindPort_        = param< int > ( sdf, "fdm_port_in", bindPort_ );
  lockStep_        = param< bool > ( sdf, "lock_step", lockStep_ );
  timeoutMs_       = param< int > ( sdf, "timeout_ms", timeoutMs_ );
  thrustMax_       = param< double > ( sdf, "thrust_max", thrustMax_ );
  torquePerThrust_ = param< double > ( sdf, "torque_per_thrust", torquePerThrust_ );
  motorTau_        = param< double > ( sdf, "motor_time_constant", motorTau_ );
  linearDrag_      = param< double > ( sdf, "linear_drag", linearDrag_ );

  for ( sdf::ElementPtr c = sdf->HasElement ( "control" ) ? sdf->GetElement ( "control" ) : nullptr; c;
        c = c->GetNextElement ( "control" ) ) {
    Rotor r;
    r.channel   = c->Get< int > ( "channel" );
    r.position  = param< ignition::math::Vector3d > ( c, "position", ignition::math::Vector3d::Zero );
    r.direction = param< double > ( c, "direction", 1.0 );
    if ( r.channel < 0 || r.channel >= 16 ) {
      gzerr << "[MagisPlugin] control channel " << r.channel << " out of range\n";
      continue;
    }
    rotors_.push_back ( r );
  }
  if ( rotors_.empty ( ) ) gzwarn << "[MagisPlugin] no <control> elements: vehicle has no rotors\n";

  // Rotor commands for the spinning-prop visuals (MagisPropVisual). Visual only.
  node_ = transport::NodePtr ( new transport::Node ( ) );
  node_->Init ( world_->Name ( ) );
  for ( const Rotor &r : rotors_ )
    rotorPubs_.push_back (
        node_->Advertise< msgs::Any > ( "~/" + model_->GetName ( ) + "/rotor_" + std::to_string ( r.channel ), 1, 30 ) );

  sock_ = socket ( AF_INET, SOCK_DGRAM, 0 );
  int one = 1;
  setsockopt ( sock_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof ( one ) );
  sockaddr_in addr { };
  addr.sin_family = AF_INET;
  addr.sin_port   = htons ( static_cast< uint16_t > ( bindPort_ ) );
  inet_pton ( AF_INET, bindAddr_.c_str ( ), &addr.sin_addr );
  if ( bind ( sock_, reinterpret_cast< sockaddr * > ( &addr ), sizeof ( addr ) ) < 0 ) {
    gzerr << "[MagisPlugin] cannot bind udp://" << bindAddr_ << ":" << bindPort_ << ": " << strerror ( errno ) << "\n";
    close ( sock_ );
    sock_ = -1;
    return;
  }
  fcntl ( sock_, F_SETFL, fcntl ( sock_, F_GETFL, 0 ) | O_NONBLOCK );

  updateBeginConn_ = event::Events::ConnectWorldUpdateBegin ( std::bind ( &MagisPlugin::OnUpdateBegin, this ) );
  updateEndConn_   = event::Events::ConnectWorldUpdateEnd ( std::bind ( &MagisPlugin::OnUpdateEnd, this ) );

  gzmsg << "[MagisPlugin] " << model_->GetName ( ) << ": " << rotors_.size ( ) << " rotors, waiting for MagisV2 SITL on udp://"
        << bindAddr_ << ":" << bindPort_ << ( lockStep_ ? " (lockstep)" : "" ) << "\n";
}

bool MagisPlugin::ReceiveServo ( int timeout_ms ) {
  pollfd pfd { sock_, POLLIN, 0 };
  if ( poll ( &pfd, 1, timeout_ms ) <= 0 ) return false;

  bool got = false;
  for ( ;; ) {    // drain; keep the newest packet
    ServoPacket pkt;
    sockaddr_in from { };
    socklen_t fromLen = sizeof ( from );
    ssize_t n = recvfrom ( sock_, &pkt, sizeof ( pkt ), 0, reinterpret_cast< sockaddr * > ( &from ), &fromLen );
    if ( n < 0 ) break;
    if ( n < static_cast< ssize_t > ( sizeof ( pkt ) ) || pkt.magic != kServoMagic16 ) continue;
    if ( havePeer_ && pkt.frame_count < lastFrame_ ) {
      gzmsg << "[MagisPlugin] " << model_->GetName ( ) << ": SITL restarted\n";
    }
    lastFrame_ = pkt.frame_count;
    std::memcpy ( pwm_, pkt.pwm, sizeof ( pwm_ ) );
    peer_     = from;
    havePeer_ = true;
    got       = true;
  }
  return got;
}

void MagisPlugin::ApplyRotorForces ( double dt ) {
  double yawTorque = 0.0;
  for ( Rotor &r : rotors_ ) {
    const uint16_t pwm = connected_ ? pwm_ [ r.channel ] : 0;
    const double u     = pwm >= 1000 ? std::min ( std::max ( ( pwm - 1000 ) / 1000.0, 0.0 ), 1.0 ) : 0.0;
    r.command += ( u - r.command ) * std::min ( dt / motorTau_, 1.0 );
    const double thrust = thrustMax_ * r.command * r.command;
    // Thrust along the body z axis. AddLinkForce takes force and offset in the link
    // frame (AddForceAtRelativePosition takes a WORLD-frame force: thrust would stay
    // vertical when the body tilts and the vehicle could never translate).
    link_->AddLinkForce ( ignition::math::Vector3d ( 0, 0, thrust ), r.position );
    yawTorque += r.direction * torquePerThrust_ * thrust;
  }
  link_->AddRelativeTorque ( ignition::math::Vector3d ( 0, 0, yawTorque ) );
  link_->AddForce ( -linearDrag_ * link_->WorldLinearVel ( ) );
}

void MagisPlugin::OnUpdateBegin ( ) {
  if ( sock_ < 0 ) return;
  const double dt = world_->Physics ( )->GetMaxStepSize ( );

  // Lockstep: once SITL is connected, every physics step waits for its motors.
  const bool got = ReceiveServo ( ( lockStep_ && connected_ ) ? timeoutMs_ : 0 );
  if ( got && ! connected_ ) {
    gzmsg << "[MagisPlugin] " << model_->GetName ( ) << ": MagisV2 SITL connected\n";
    connected_ = true;
  } else if ( ! got && connected_ && lockStep_ ) {
    gzwarn << "[MagisPlugin] " << model_->GetName ( ) << ": no motor packet for " << timeoutMs_
           << " ms, SITL disconnected; motors off\n";
    connected_ = false;
  }
  replyPending_ = got;
  ApplyRotorForces ( dt );
}

void MagisPlugin::OnUpdateEnd ( ) {
  const double dt = world_->Physics ( )->GetMaxStepSize ( );
  const ignition::math::Pose3d pose = link_->WorldPose ( );
  const ignition::math::Vector3d vel = link_->WorldLinearVel ( );

  // Accelerometer: specific force (a - g) in body frame, a from velocity differencing.
  ignition::math::Vector3d acc = havePrevVel_ ? ( vel - prevVel_ ) / dt : ignition::math::Vector3d::Zero;
  prevVel_            = vel;
  havePrevVel_        = true;
  specificForceBody_  = pose.Rot ( ).RotateVectorReverse ( acc - world_->Gravity ( ) );

  if ( replyPending_ && havePeer_ ) SendState ( );
  replyPending_ = false;
  PublishRotors ( );
}

void MagisPlugin::PublishRotors ( ) {
  const double t = world_->SimTime ( ).Double ( );
  if ( lastRotorPub_ >= 0.0 && t - lastRotorPub_ < 1.0 / 30.0 && t >= lastRotorPub_ ) return;
  lastRotorPub_ = t;
  for ( size_t i = 0; i < rotors_.size ( ) && i < rotorPubs_.size ( ); i++ ) {
    msgs::Any m;
    m.set_type ( msgs::Any::DOUBLE );
    m.set_double_value ( rotors_ [ i ].command );
    rotorPubs_ [ i ]->Publish ( m );
  }
}

void MagisPlugin::SendState ( ) {
  const ignition::math::Pose3d pose  = link_->WorldPose ( );
  const ignition::math::Vector3d vel = link_->WorldLinearVel ( );
  const ignition::math::Vector3d gyr = link_->RelativeAngularVel ( );    // body FLU
  const ignition::math::Vector3d &f  = specificForceBody_;

  // Gazebo: world ENU, body FLU.  ArduPilot JSON: world NED, body FRD.
  static const ignition::math::Quaterniond kNedFromEnu ( 0, M_SQRT1_2, M_SQRT1_2, 0 );
  static const ignition::math::Quaterniond kFluFromFrd ( 0, 1, 0, 0 );
  const ignition::math::Quaterniond q = kNedFromEnu * pose.Rot ( ) * kFluFromFrd;

  char json [ 768 ];
  const int n = std::snprintf (
      json, sizeof ( json ),
      "\n{\"timestamp\":%.6f,"
      "\"imu\":{\"gyro\":[%.6f,%.6f,%.6f],\"accel_body\":[%.6f,%.6f,%.6f]},"
      "\"position\":[%.6f,%.6f,%.6f],"
      "\"velocity\":[%.6f,%.6f,%.6f],"
      "\"quaternion\":[%.8f,%.8f,%.8f,%.8f]}\n",
      world_->SimTime ( ).Double ( ), gyr.X ( ), -gyr.Y ( ), -gyr.Z ( ), f.X ( ), -f.Y ( ), -f.Z ( ),
      pose.Pos ( ).Y ( ), pose.Pos ( ).X ( ), -pose.Pos ( ).Z ( ), vel.Y ( ), vel.X ( ), -vel.Z ( ), q.W ( ), q.X ( ),
      q.Y ( ), q.Z ( ) );
  sendto ( sock_, json, static_cast< size_t > ( n ), 0, reinterpret_cast< const sockaddr * > ( &peer_ ), sizeof ( peer_ ) );
}

}    // namespace gazebo
