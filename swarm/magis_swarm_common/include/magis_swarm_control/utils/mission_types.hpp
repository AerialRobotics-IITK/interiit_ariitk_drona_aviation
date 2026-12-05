#pragma once
// Mission vocabulary: final states and the messages between mission, safety, low level and ros.
// No ROS. toString() for every enum is in src/utils/mission_types.cpp (all log lines use it).

#include "magis_swarm_control/mission/touchdown.hpp"
#include <limits>
#include <string>
#include <vector>

#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

enum class SwarmState {
  INIT,                     // waiting until every drone is better than DISCONNECTED
  PREFLIGHT,                // waiting for every drone READY_DISARMED + ARM command
  ARMING,                   // arm all; any failure -> disarm all -> PREFLIGHT
  ARMED,                    // all armed, waiting for TAKEOFF
  TAKING_OFF,               // until every drone is steady at h
  HOVER,                    // hub: holding position, waiting for a command
  FORMATION_MAKING_CIRCLE,  // plan -> fly move groups -> in tolerance -> hold command_hold -> HOVER
  FORMATION_MAKING_LINEAR,  // same, for the line
  WAVE,                     // check geometry -> wave -> back at start -> hold command_hold -> HOVER
  LANDING,                  // landing drones one by one (only from HOVER)
  LANDED
};

enum class FlightState {
  DISCONNECTED,             // no fcu.connected yet
  NOT_READY,                // connected, but not ok_to_arm / outside arena / odom stale
  READY_DISARMED,           // ok_to_arm AND inside arena AND odom fresh
  READY_ARMED,              // ARM = true accepted
  TAKING_OFF,
  HOVER,                    // flying, no command running
  FORMATION_MAKING_CIRCLE,  // planning / flying to its slot / holding it
  FORMATION_MAKING_LINEAR,
  WAVE,
  LANDING,
  LANDED
};

enum class FaultState {
  NONE,
  F1_FALLBACK,        // rpty released, firmware level + altitude hold;
                      // still present after fault_persist_time -> LANDING
                      // (odom lost and link lost included)
  F2_EMERGENCY_STOP   // KILL: DISARM
};

enum class ControllerState { IDLE, ACTIVE };  // who sends rpty

enum class OperatorCommandType { ARM, TAKEOFF, FORMATION, WAVE, STOP, LAND, KILL, STATUS, GOTO };

struct OperatorCommand {
  OperatorCommandType type = OperatorCommandType::STATUS;
  int         num_drones = 0;   // FORMATION
  double      radius = 0.0;     // FORMATION circle: ring radius m; line: neighbour gap m (centre to centre); 0 = formation.spacing
  double      angle_deg = std::numeric_limits<double>::quiet_NaN();   // FORMATION line: direction of the line from +x, CCW deg; NaN = formation.theta
  std::string shape;            // FORMATION: circle | line; WAVE: empty (formation wave) | bob | circle (one drone)
  std::vector<double> values;   // WAVE bob: height m, s per cycle, cycles; WAVE circle: radius m, s per lap, laps (0 to 3 given)
  bool        spin = false;     // WAVE spin: the circle formation only turns, no up and down (speed = v)
  int         spin_laps = 0;    // WAVE spin v laps; 0 = wave.ring_laps
  double      z_k = 1.0;        // WAVE [k] (formation wave) circular: omega_z = k (N/2) omega; line: phase step k x; 1 = the yaml wave
  bool        k_given = false;     // WAVE k typed (else a circle wave takes wave.ring_default_k)
  bool        speed_given = false; // WAVE k v typed (else a circle wave takes wave.ring_default_speed)
  double      speed = 1.0;      // WAVE k [v]: ring speed factor on the fastest the drones can follow (wave.z_track_speed)
  double      height = 0.0;     // TAKEOFF, 0 = mission.yaml value
  DroneId     target = -1;      // KILL: one drone, -1 = all; GOTO: the drone that moves (number, then index)
  Vec3        point = Vec3::Zero();   // GOTO <drone> <x> <y> <z>
  bool        has_point = false;      // GOTO: a point (true) or the position of drone `num_drones` (false)
  double      stamp = 0.0;      // s
};                              // values not given come from wave_parameters.yaml

enum class DroneAction {
  ARM, DISARM, TAKE_OFF, LAND, RELEASE, SET_MODE_ANGLE, SET_MODE_ALTHOLD };

struct ActionRequest {
  DroneId     drone = 0;
  DroneAction action = DroneAction::ARM;
  double      value = 0.0;      // TAKE_OFF: altitude above start (h - z0), m
};

struct ActionResult {
  DroneId     drone = 0;
  DroneAction action = DroneAction::ARM;
  bool        success = false;
  std::string message;
  double      stamp = 0.0;      // s
};

struct DroneRecord {
  DroneId         id = 0;
  FlightState     flight   = FlightState::DISCONNECTED;
  FlightState     previous = FlightState::DISCONNECTED;  // state before a fault (log)
  FaultState      fault       = FaultState::NONE;
  FaultCode       fault_cause = FaultCode::NONE;
  double          fault_since = -1.0;   // s, for fault_persist_time
  Vec3            fault_hold = Vec3::Zero();   // the reference when the F1 fault started (resumed when it clears)
  bool            fault_hold_valid = false;
  ControllerState controller = ControllerState::IDLE;
  int             slot = -1;            // assigned slot index, -1 = none
  Vec3            start_position = Vec3::Zero();   // (x0, y0, z0) at take-off
  Vec3            takeoff_target = Vec3::Zero();   // the take-off hold point: (x0, y0, h) pulled into the clear camera view
  double          state_since = 0.0;    // s, last FlightState change
  double          condition_since = -1.0;          // s, hover / settle / hold timer
  double          arm_requested_at = -1.0;         // s, ARM timeout -> logged
  bool            land_controlled = false;         // LANDING flown by this controller (false = firmware LAND)
  LandStall       land_stall;                      // controlled landing: has it stopped going down (touchdown.hpp)
  double          disarm_sent_at = -1.0;           // s, controlled landing: DISARM sent at land_disarm_height (-1 = not yet)
};

struct MissionOutput {                  // what one MissionDecision::step() returns
  std::vector<ActionRequest> actions;   // -> publisher
  std::vector<std::string>   log_lines; // -> publisher / terminal
  std::vector<DroneId>       clear_xy_integrator;   // -> low level: forget the horizontal velocity integrator of these drones
};

const char* toString(SwarmState s);
const char* toString(FlightState s);
const char* toString(FaultState s);
const char* toString(ControllerState s);
const char* toString(OperatorCommandType t);
const char* toString(DroneAction a);
std::string toString(const OperatorCommand& c);  // e.g. "FORMATION 4 circle" (the log line: it does not list every field)

// true when two commands ask for exactly the same thing: every field except `stamp` (the time it was typed) is compared, a NaN angle equals a NaN angle.
// toString() cannot serve for this, it leaves out the drone and point of GOTO and the k and speed of WAVE.
bool sameCommand(const OperatorCommand& a, const OperatorCommand& b);

}  // namespace magis_swarm_control
