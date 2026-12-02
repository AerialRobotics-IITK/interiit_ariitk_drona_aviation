/*
 * MagisPropVisual: spins a propeller mesh in the Gazebo window. Visual only.
 *
 * Put it inside a prop's <visual> element:
 *
 *   <visual name="front_right_prop">
 *     ...
 *     <plugin name="spin" filename="libMagisPropVisual.so">
 *       <channel>1</channel>            <!-- motor channel, as in MagisPlugin <control> -->
 *       <direction>-1</direction>       <!-- MagisPlugin <direction>: reaction torque sign -->
 *       <max_speed>80</max_speed>       <!-- visual rad/s at full command (optional) -->
 *     </plugin>
 *   </visual>
 *
 * MagisPlugin publishes each rotor's spun-up command (0..1) on
 * ~/<model>/rotor_<channel> (gazebo::msgs::Any, double) at ~30 Hz. This plugin
 * rotates the visual about its own z axis at command * max_speed. The prop
 * spins opposite to its reaction torque: direction +1 (torque +z) = prop
 * clockwise from above.
 *
 * Nothing here touches the physics: it moves the rendered mesh only, in
 * gzclient (and in gzserver when a camera renders the scene). Real rotor
 * speeds (~30000 rpm) would strobe at screen frame rates, so the visual speed
 * is scaled down.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include <algorithm>
#include <atomic>
#include <cmath>
#include <string>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/msgs/any.pb.h>
#include <gazebo/rendering/Scene.hh>
#include <gazebo/rendering/Visual.hh>
#include <gazebo/transport/transport.hh>
#include <ignition/math/Quaternion.hh>

namespace gazebo {

class MagisPropVisual : public VisualPlugin {
 public:
  void Load ( rendering::VisualPtr visual, sdf::ElementPtr sdf ) override {
    visual_   = visual;
    channel_  = sdf->HasElement ( "channel" ) ? sdf->Get< int > ( "channel" ) : 0;
    const double direction = sdf->HasElement ( "direction" ) ? sdf->Get< double > ( "direction" ) : 1.0;
    maxSpeed_ = sdf->HasElement ( "max_speed" ) ? sdf->Get< double > ( "max_speed" ) : 80.0;
    // reaction torque +z (direction +1) <=> prop turns clockwise from above = negative about +z
    spin_     = direction >= 0 ? -1.0 : 1.0;
    baseRot_  = visual_->Pose ( ).Rot ( );

    // the root visual is the model: "drone1"
    const std::string model = visual_->GetRootVisual ( ) ? visual_->GetRootVisual ( )->Name ( ) : visual_->Name ( );
    const std::string topic = "~/" + model + "/rotor_" + std::to_string ( channel_ );
    node_ = transport::NodePtr ( new transport::Node ( ) );
    node_->Init ( );
    sub_  = node_->Subscribe ( topic, &MagisPropVisual::OnCommand, this );
    conn_ = event::Events::ConnectPreRender ( std::bind ( &MagisPropVisual::OnPreRender, this ) );
  }

 private:
  void OnCommand ( ConstAnyPtr &msg ) {
    if ( msg->type ( ) == msgs::Any::DOUBLE ) command_ = msg->double_value ( );
  }

  void OnPreRender ( ) {
    rendering::ScenePtr scene = visual_->GetScene ( );
    if ( ! scene ) return;
    const double t = scene->SimTime ( ).Double ( );    // sim time: props freeze when paused
    if ( lastTime_ < 0.0 || t < lastTime_ ) {
      lastTime_ = t;
      return;
    }
    const double dt = std::min ( t - lastTime_, 0.1 );
    lastTime_       = t;
    angle_          = std::fmod ( angle_ + spin_ * command_.load ( ) * maxSpeed_ * dt, 2.0 * M_PI );
    visual_->SetRotation ( baseRot_ * ignition::math::Quaterniond ( 0.0, 0.0, angle_ ) );
  }

  rendering::VisualPtr visual_;
  transport::NodePtr node_;
  transport::SubscriberPtr sub_;
  event::ConnectionPtr conn_;
  ignition::math::Quaterniond baseRot_;
  std::atomic< double > command_ { 0.0 };
  int channel_       = 0;
  double maxSpeed_   = 80.0;
  double spin_       = 1.0;
  double angle_      = 0.0;
  double lastTime_   = -1.0;
};

GZ_REGISTER_VISUAL_PLUGIN ( MagisPropVisual )

}    // namespace gazebo
