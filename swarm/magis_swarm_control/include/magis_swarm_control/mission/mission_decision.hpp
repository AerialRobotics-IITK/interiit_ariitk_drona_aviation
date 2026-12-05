#pragma once
// Runs the swarm and drone state machines. Decides; never computes references or sticks. No ROS.
// This step: INIT -> PREFLIGHT -> ARMING -> ARMED -> TAKING_OFF -> HOVER, and from HOVER the two formation
// states FORMATION_MAKING_CIRCLE / FORMATION_MAKING_LINEAR and the WAVE state (each returns to HOVER), STATUS,
// and the status blocks of every swarm state; LANDING -> LANDED; faults F1 (fallback, then land) and F2 (KILL).
// Every state change goes through changeState / changeFlight, which log the "[FSM] from -> to (caller)"
// line; changeState also prints the END block of the old state and the START block of the new one.

#include <set>
#include <deque>
#include <map>
#include <string>
#include <vector>

#include "magis_swarm_control/high_level_controller/formation_transition/formation_check.hpp"
#include "magis_swarm_control/high_level_controller/high_level_controller.hpp"
#include "magis_swarm_control/safety/camera_view.hpp"
#include "magis_swarm_control/safety/separation_checker.hpp"
#include "magis_swarm_control/safety/takeoff_stagger.hpp"
#include "magis_swarm_control/utils/mission_types.hpp"
#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

enum class FormationStage {   // inside FORMATION_MAKING_CIRCLE / FORMATION_MAKING_LINEAR
  SPREAD,          // starts too close for the planner: pushed apart (or one steps up/down), fly, settle, then PLANNING
  PLANNING,        // worker thread: slots + assignment + paths
  PRECHECK,        // next move group vs everyone's real position
  FLY_MOVE_GROUP,  // min-jerk, shared duration, freeze ramp
  SETTLE,          // the group's movers within settle_tol for hover_hold_time
  HOLD             // whole formation in tolerance: hold command_hold, then HOVER
};

enum class WaveStage {   // inside WAVE
  CHECK,     // drones in a line (linear) / on a circle (circular)? no -> error, HOVER
  RUNNING,   // the wave object produces the references, until it reports DONE
  HOLD       // back at the start points: hold command_hold, then HOVER
};

struct ActiveMove {   // a move group that was started and has not been settled yet
  int key = 0;        // HighLevelController key
  int phase = 0;
  int group = 0;
  bool done = false;  // its reference has arrived and the movers hold the end of their paths
};

struct PlanCursor {   // where execution is (group = the next group to start)
  int phase = 0;
  int group = 0;
  int replans = 0;
};

class MissionDecision {
 public:
  MissionDecision(const SwarmControlParams& params, HighLevelController& high_level,
                  const SeparationChecker& separation);

  // One decision pass. Order: fault events (S12), action results, drone FSMs, swarm FSM, operator commands.
  MissionOutput step(const SwarmSnapshot& snap, const std::vector<FaultEvent>& faults,
                     const std::vector<ActionResult>& results,
                     const std::vector<OperatorCommand>& commands, double now);

  SwarmState state() const { return state_; }
  const std::vector<DroneRecord>& records() const { return records_; }

 private:
  // Issues collected while one swarm state runs; printed on its END block and the next START block.
  struct StateReport {
    std::vector<std::string> issues;
    std::string stopped;   // set when the operator typed STOP: not an issue, shown as 'STOPPED by operator'
    void add(const std::string& issue) { issues.push_back(issue); }
    bool ok() const { return issues.empty(); }
    std::string text() const;  // "none" or "a; b; c"
  };

  void changeState(SwarmState to, const char* caller, double now, MissionOutput& out);
  void changeFlight(DroneRecord& drone, FlightState to, const char* caller, double now, MissionOutput& out);

  void applyResults(const std::vector<ActionResult>& results, double now, MissionOutput& out);
  void updateDrones(const SwarmSnapshot& snap, double now, MissionOutput& out);
  void updateSwarm(double now, MissionOutput& out);
  void operatorStop(const std::string& text, MissionOutput& out);   // logs a STOP typed by the operator (not an issue)
  void handleCommand(const OperatorCommand& cmd, double now, MissionOutput& out);

  void startTakeoff(const OperatorCommand& cmd, double now, MissionOutput& out);
  void updateTakeoff(double now, MissionOutput& out);
  void finishTakeoff(const char* caller, double now, MissionOutput& out);
  // take-off stagger (safety.takeoff_stagger, safety/takeoff_stagger.hpp): waves of drones that are not close to each other, one after the other
  void planTakeoffGroups(MissionOutput& out);                            // fills takeoff_groups_ (the waves); never refuses
  // take_off for the drones of wave `group`: wave 1 straight up (hold points that hide no floor drone), a later wave on the path built
  // for it right now from the live positions (a hovering drone may first move to make room: the launch then waits for it).
  // early = the wave before is still climbing (takeoff_stagger.release_height): when a drone of this wave has no path without making
  // room, nothing is changed and false is returned (the wave then waits until the one before it hovers). True otherwise.
  bool launchTakeoffGroup(size_t group, double now, MissionOutput& out, bool early = false);
  bool releaseNextWave(double now, MissionOutput& out);   // release_height reached: launch the next wave now (true = launched)
  bool releaseShiftWave(double now, MissionOutput& out);  // shift_early: every launched drone at its planned point -> next wave
  StaggerScene staggerScene(const std::vector<DroneId>& exclude) const;   // the live world of the take-off stagger
  void checkProximity(double now, MissionOutput& out);                   // two airborne drones closer than proximity_land.distance both land
  bool takeoffGroupsPending() const { return takeoff_group_ + 1 < takeoff_groups_.size(); }
  // formation states (S7/S8)
  void startFormation(const OperatorCommand& cmd, double now, MissionOutput& out);
  bool formationSlotsInView(const OperatorCommand& cmd, MissionOutput& out);   // false: a slot is too near the camera view edge (refused)
  void markParkSpotsInView(MissionOutput& out);   // request_.park_spot_usable: only the parking spots inside the clear camera view
  void updateFormation(double now, MissionOutput& out);
  void setStage(FormationStage stage, const char* why, double now, MissionOutput& out);
  bool startSpread(double now, MissionOutput& out);             // false: starts already clear (or spread off / impossible -> refused)
  void startPlanning(const char* why, double now, MissionOutput& out);
  std::vector<Vec3> participantPositions() const;
  bool enterNextGroup(double now, MissionOutput& out);          // false: no group left -> HOLD
  void replan(const std::string& why, double now, MissionOutput& out);
  void holdAirborneHere();                                             // every airborne drone with an active controller holds its position
  void endFormation(const char* caller, double now, MissionOutput& out);
  void stopCommand(double now, MissionOutput& out);
  const MoveGroup* currentGroup() const;
  const MoveGroup* groupAt(int phase, int group) const;
  void tryOverlap(double now, MissionOutput& out);   // starts the next group of the phase while the earlier ones still fly, if it may
  Vec3 slotOf(DroneId drone) const;                             // slot position of a participant
  bool inFormationState() const;
  void queueCommand(const OperatorCommand& cmd, MissionOutput& out);
  // wave state (S9/S10)
  void startWaveCommand(const OperatorCommand& cmd, double now, MissionOutput& out);
  void startSoloWaveCommand(const OperatorCommand& cmd, double now, MissionOutput& out);   // WAVE bob | circle: one drone alone
  void enterWave(double now, MissionOutput& out);   // swarm and participants to WAVE, stage CHECK
  void updateWave(double now, MissionOutput& out);
  void setWaveStage(WaveStage stage, const char* why, double now, MissionOutput& out);
  void endWave(const char* caller, double now, MissionOutput& out);
  bool inWaveState() const { return state_ == SwarmState::WAVE; }
  // the existing formation (set when a FORMATION completes OK, cleared when its geometry is gone)
  void setExistingFormation(const std::string& shape, const std::vector<DroneId>& drones);
  void clearExistingFormation(const std::string& why, MissionOutput& out);
  void validateExistingFormation(MissionOutput& out);   // a participant left HOVER / lost control / faulted -> cleared

  // landing and faults (S11/S12)
  void applyFaults(const std::vector<FaultEvent>& faults, double now, MissionOutput& out);
  void faultF1(const FaultEvent& ev, double now, MissionOutput& out);
  void clearF1(const FaultEvent& ev, double now, MissionOutput& out);
  void killDrone(DroneRecord& drone, const std::string& why, double now, MissionOutput& out);
  void killCommand(const OperatorCommand& cmd, double now, MissionOutput& out);
  void updateFaults(double now, MissionOutput& out);     // F1 persisted for fault_persist_time -> that drone lands
  void landCommand(double now, MissionOutput& out);
  void landDrone(DroneRecord& drone, const char* caller, double now, MissionOutput& out);
  void firmwareLand(DroneRecord& drone, const std::string& why, double now, MissionOutput& out);   // controller IDLE + land service
  static bool landable(FlightState s);                   // LAND can act on it right now (any flying state except LANDING)
  void updateLanding(double now, MissionOutput& out);    // LANDING drones -> LANDED
  void checkAllDown(double now, MissionOutput& out);     // nobody airborne any more -> swarm LANDED
  bool isParticipant(DroneId id) const;
  // close_abort (safety.yaml): a formation move / wave participant too close to a drone for too long aborts it; restarted once stable
  void checkCloseAbort(double now, MissionOutput& out);
  void abortForClose(const std::string& why, double now, MissionOutput& out);
  void scheduleCloseRestart(const OperatorCommand& cmd, bool wave, double now, MissionOutput& out,
                            const std::string& who = "close_abort");
  void followHoldPoints(double now, MissionOutput& out);   // waiting for a restart: a drone far from its hold point holds where it is now
  bool adaptRestartToFlyingDrones(MissionOutput& out);   // a FORMATION of the restart asks more drones than hover: fewer
  bool waveEndNeedsReform(std::string* why) const;   // wave_end_reform: a drone is far from its start point at the end of the wave
  void updateCloseRestart(double now, MissionOutput& out);   // runs the aborted command again once the swarm is stable
  bool swarmStableForRestart(std::string* why) const;
  void cancelCloseRestart(const std::string& why, MissionOutput& out);
  std::string restartText() const;   // "FORMATION 4 circle then WAVE spin 1"
  static bool isAirborne(FlightState s);

  void startArming(double now, MissionOutput& out);
  void abortArming(const std::string& reason, double now, MissionOutput& out);
  bool insideArena(const Vec3& p) const;
  bool readyToArm(const DroneState& d) const;

  std::string droneLine() const;           // "drone1 HOVER | drone2 HOVER"
  std::string openIssues() const;          // report of the running state + drones in a fault
  std::string statusTable(double now) const;
  void warn(const std::string& text, MissionOutput& out);  // log + add to the running state's report

  SwarmControlParams params_;
  HighLevelController& high_;
  const SeparationChecker& separation_;
  CameraView view_;   // the camera's usable view (safety.camera_view): take-off points, SPREAD targets and formation slots are kept
                      // field_width inside it, where the force field does not push (invalid = no camera pose: nothing checked)
  FormationChecker checker_;
  std::vector<std::string> names_;
  std::vector<DroneRecord> records_;
  SwarmSnapshot snap_;                     // the snapshot of this tick (for STATUS)

  SwarmState state_ = SwarmState::INIT;
  SwarmState previous_state_ = SwarmState::INIT;
  bool has_previous_ = false;              // false until the first state change
  bool previous_ok_ = true;
  std::string previous_issues_;
  double state_since_ = 0.0;
  double t0_ = -1.0;        // clock value of the first tick: printed times count from here
  double last_now_ = 0.0;   // detects a clock reset (Gazebo relaunched)
  bool started_ = false;                   // the START block of INIT is printed on the first step
  StateReport report_;
  std::string previous_stopped_;   // StateReport::stopped of the state that just ended
  bool arm_failed_ = false;
  std::string arm_failure_;
  double takeoff_height_ = 0.0;            // h of the running take-off, m
  double takeoff_started_ = -1.0;          // clock at the TAKEOFF command, or at the start of the latest take-off group (takeoff_timeout)
  std::vector<std::vector<DroneId>> takeoff_groups_;   // staggered take-off: the drones of each group (one group when nobody is close)
  size_t takeoff_group_ = 0;               // index of the group that is taking off now
  std::map<std::pair<DroneId, DroneId>, double> proximity_since_;   // pair (i < j) -> first tick closer than proximity_land.distance
  std::vector<std::pair<DroneId, DroneId>> takeoff_close_pairs_;   // (hovering, taking off) close pairs: exempt from proximity_land until they are apart
  std::vector<std::vector<Vec3>> stagger_path_;   // per drone: the take-off path of a later wave (empty: straight up to takeoff_target)
  std::vector<char> stagger_hold_;                // per drone: takeoff_target was set by the stagger (wave 1), use it at the hand-off
  std::vector<DroneId> room_movers_;              // hovering drones moving to make room; the wave takeoff_group_ waits for them
  bool room_tried_ = false;                       // make room is tried once per wave
  long release_noted_group_ = -1;                 // the "no path yet" of the early release was logged for the wave after this one
  double release_next_try_ = -1.0;                // s, the early release is not tried before this (release_retry_period)
  bool shift_plan_ = false;                        // shift_early: the whole take-off was planned at TAKEOFF (paths, hold points, order)
  std::vector<double> shift_side_above_;           // per drone: its side height above its spot (0 = last wave, straight up)
  double shift_wait_since_ = -1.0;                 // s, the next wave waits since (for the one log line)
  bool shift_wait_logged_ = false;
  std::vector<int> takeoff_retries_;               // per drone: take_off asked again this often after a stale-odometry refusal
  std::vector<double> takeoff_retry_at_;           // per drone: s, when to ask again (-1 = not pending)

  // formation state
  FormationStage stage_ = FormationStage::PLANNING;
  PlanCursor cursor_;
  std::vector<ActiveMove> active_;         // the groups flying or waiting to settle
  FormationRequest request_;
  FormationPlan plan_;
  std::vector<DroneId> participants_;
  double stage_since_ = 0.0;
  std::vector<Vec3> spread_targets_;       // SPREAD: the target of every participant (same order as participants_)
  double spread_clear_since_ = -1.0;       // SPREAD: first tick since which the starts are clear, -1 if not
  bool spread_refused_ = false;            // the spread could not separate the starts: the formation was refused
  double precheck_blocked_since_ = -1.0;   // first tick of the current precheck block, -1 if clear
  bool freeze_reported_ = false;           // the current freeze was already listed as an issue
  std::string existing_shape_;             // "" (no existing formation) | "circle" | "line"
  std::vector<DroneId> existing_drones_;   // the participants of the existing formation
  WaveKind wave_kind_ = WaveKind::LINEAR;  // kind of the running / starting wave (from the existing formation)
  WaveStage wave_stage_ = WaveStage::CHECK;
  bool wave_stop_requested_ = false;
  OperatorCommand wave_command_;           // the WAVE being run (shape empty = formation wave)
  std::deque<OperatorCommand> pending_;    // commands queued until the swarm is back in HOVER
  // close_abort
  OperatorCommand formation_command_;      // the FORMATION being run (for a restart)
  std::map<std::pair<DroneId, DroneId>, std::deque<std::pair<double, double>>> close_hist_;   // (participant, other) -> in-zone ticks (t, dt)
  double close_last_t_ = -1.0;             // s, previous tick of checkCloseAbort (dt)
  std::map<DroneId, double> wave_off_since_;   // wave drone -> first tick farther than wave_off_path.distance from its reference
  bool close_restart_counts_ = true;       // false: the pending run is the wave-end re-form (not a restart of an aborted command)
  bool close_restart_pending_ = false;     // an aborted command waits for a stable swarm
  std::vector<OperatorCommand> close_restart_cmds_;   // what runs again: [FORMATION, WAVE] for a formation wave, else the one command
  double close_restart_since_ = -1.0;      // s, when it was aborted
  double close_stable_since_ = -1.0;       // s, stable since (-1 not stable)
  std::string close_restart_who_ = "close_abort";   // log prefix of the pending restart: close_abort | fault restart
  std::set<DroneId> close_followed_;       // drones whose hold point followed them in this wait (logged once each)
  int close_restarts_ = 0;                 // restarts of the current command (reset by a FORMATION / WAVE typed by the operator)
};

}  // namespace magis_swarm_control
