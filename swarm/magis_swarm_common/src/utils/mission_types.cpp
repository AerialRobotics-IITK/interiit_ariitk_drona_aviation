#include "magis_swarm_control/utils/mission_types.hpp"

#include <cmath>

#include <sstream>

namespace magis_swarm_control {

// name of the swarm state for the log
const char* toString(SwarmState s) {
  switch (s) {
    case SwarmState::INIT: return "INIT";
    case SwarmState::PREFLIGHT: return "PREFLIGHT";
    case SwarmState::ARMING: return "ARMING";
    case SwarmState::ARMED: return "ARMED";
    case SwarmState::TAKING_OFF: return "TAKING_OFF";
    case SwarmState::HOVER: return "HOVER";
    case SwarmState::FORMATION_MAKING_CIRCLE: return "FORMATION_MAKING_CIRCLE";
    case SwarmState::FORMATION_MAKING_LINEAR: return "FORMATION_MAKING_LINEAR";
    case SwarmState::WAVE: return "WAVE";
    case SwarmState::LANDING: return "LANDING";
    case SwarmState::LANDED: return "LANDED";
  }
  return "?";
}

// name of a drone's state for the log
const char* toString(FlightState s) {
  switch (s) {
    case FlightState::DISCONNECTED: return "DISCONNECTED";
    case FlightState::NOT_READY: return "NOT_READY";
    case FlightState::READY_DISARMED: return "READY_DISARMED";
    case FlightState::READY_ARMED: return "READY_ARMED";
    case FlightState::TAKING_OFF: return "TAKING_OFF";
    case FlightState::HOVER: return "HOVER";
    case FlightState::FORMATION_MAKING_CIRCLE: return "FORMATION_MAKING_CIRCLE";
    case FlightState::FORMATION_MAKING_LINEAR: return "FORMATION_MAKING_LINEAR";
    case FlightState::WAVE: return "WAVE";
    case FlightState::LANDING: return "LANDING";
    case FlightState::LANDED: return "LANDED";
  }
  return "?";
}

// name of a fault state for the log (NONE, F1, F2)
const char* toString(FaultState s) {
  switch (s) {
    case FaultState::NONE: return "NONE";
    case FaultState::F1_FALLBACK: return "F1_FALLBACK";
    case FaultState::F2_EMERGENCY_STOP: return "F2_EMERGENCY_STOP";
  }
  return "?";
}

// name of the controller state for the log (IDLE, ACTIVE)
const char* toString(ControllerState s) {
  switch (s) {
    case ControllerState::IDLE: return "IDLE";
    case ControllerState::ACTIVE: return "ACTIVE";
  }
  return "?";
}

// name of a command for the log
const char* toString(OperatorCommandType t) {
  switch (t) {
    case OperatorCommandType::ARM: return "ARM";
    case OperatorCommandType::TAKEOFF: return "TAKEOFF";
    case OperatorCommandType::FORMATION: return "FORMATION";
    case OperatorCommandType::WAVE: return "WAVE";
    case OperatorCommandType::STOP: return "STOP";
    case OperatorCommandType::LAND: return "LAND";
    case OperatorCommandType::KILL: return "KILL";
    case OperatorCommandType::STATUS: return "STATUS";
    case OperatorCommandType::GOTO: return "GOTO";
  }
  return "?";
}

// name of a service request for the log
const char* toString(DroneAction a) {
  switch (a) {
    case DroneAction::ARM: return "ARM";
    case DroneAction::DISARM: return "DISARM";
    case DroneAction::TAKE_OFF: return "TAKE_OFF";
    case DroneAction::LAND: return "LAND";
    case DroneAction::RELEASE: return "RELEASE";
    case DroneAction::SET_MODE_ANGLE: return "SET_MODE_ANGLE";
    case DroneAction::SET_MODE_ALTHOLD: return "SET_MODE_ALTHOLD";
  }
  return "?";
}

// one line of a full command with its arguments
std::string toString(const OperatorCommand& c) {
  std::ostringstream o;
  o << toString(c.type);
  switch (c.type) {
    case OperatorCommandType::TAKEOFF:
      if (c.height > 0.0) o << ' ' << c.height;
      break;
    case OperatorCommandType::FORMATION:
      o << ' ' << c.num_drones << ' ' << c.shape;
      if (c.radius > 0.0 || !std::isnan(c.angle_deg)) o << ' ' << c.radius;
      if (!std::isnan(c.angle_deg)) o << ' ' << c.angle_deg;
      break;
    case OperatorCommandType::WAVE:
      if (c.spin) o << " spin " << c.speed;
      if (c.spin && c.spin_laps > 0) o << ' ' << c.spin_laps;
      if (!c.shape.empty()) o << ' ' << c.shape;
      for (double v : c.values) o << ' ' << v;
      break;
    case OperatorCommandType::KILL:
      if (c.target >= 0) o << ' ' << c.target;
      break;
    default: break;
  }
  return o.str();
}

bool sameCommand(const OperatorCommand& a, const OperatorCommand& b) {
  const bool same_angle = (std::isnan(a.angle_deg) && std::isnan(b.angle_deg)) || a.angle_deg == b.angle_deg;
  return a.type == b.type && a.num_drones == b.num_drones && a.radius == b.radius && same_angle && a.shape == b.shape &&
         a.values == b.values && a.z_k == b.z_k && a.speed == b.speed && a.height == b.height && a.target == b.target &&
         a.has_point == b.has_point && a.point == b.point;
}

}  // namespace magis_swarm_control
