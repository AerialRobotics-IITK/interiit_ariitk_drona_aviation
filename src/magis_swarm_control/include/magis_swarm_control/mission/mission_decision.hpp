#pragma once
// Runs the swarm and drone state machines. Decides; never computes references or sticks. No ROS.
// This step: INIT -> PREFLIGHT -> ARMING -> ARMED -> TAKING_OFF -> HOVER, and from HOVER the two formation
// states FORMATION_MAKING_CIRCLE / FORMATION_MAKING_LINEAR and the WAVE state (each returns to HOVER), STATUS,
// and the status blocks of every swarm state; LANDING -> LANDED; faults F1 (fallback, then land) and F2 (KILL).
// Every state change goes through changeState / changeFlight, which log the "[FSM] from -> to (caller)"
// line; changeState also prints the END block of the old state and the START block of the new one.

#include <deque>
#include <map>
#include <string>
#include <vector>

#include "magis_swarm_control/high_level_controller/formation_transition/formation_check.hpp"
#include "magis_swarm_control/high_level_controller/high_level_controller.hpp"
#include "magis_swarm_control/safety/camera_view.hpp"
#include "magis_swarm_control/safety/separation_checker.hpp"
#include "magis_swarm_control/safety/separation_guard.hpp"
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
  HOLD,            // whole formation in tolerance: hold command_hold, then HOVER
  GUARD_PAUSE      // the separation guard braked a drone: everyone holds; at rest -> re-plan from here (safety.separation_guard)
};

enum class WaveStage {   // inside WAVE
  CHECK,     // drones in a line (linear) / on a circle (circular)? no -> error, HOVER
  RUNNING,   // the wave object produces the references, until it reports DONE
  HOLD,      // back at the start points: hold command_hold, then HOVER
  GUARD_HOLD,    // the separation guard braked a drone: everyone holds where it is until at rest
  GUARD_RETURN   // back to the wave start points, then CHECK again (the wave restarts)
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
  // the separation guard's result of the last tick (per drone): a brake pauses a formation move / holds a wave (next step)
  void setGuardStatus(const std::vector<GuardDrone>& guard) { guard_ = guard; }
  // true while the guard holds a formation or a wave: the drones' hold points are their references (the node may push them apart)
  bool guardPaused() const;
  // true while drone id coasts after a guard brake (other: the drone it braked for, -1 unknown): the node flies it at its own
  // measured speed toward that drone only, under the brake
  bool guardCoasting(DroneId id, int* other) const;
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
  void checkProximity(double now, MissionOutput& out);                   // separation_guard emergency: two airborne drones too close both land
  // separation guard helpers: a participant braked this tick (who = "drone2 for drone3, 39.6 cm"); every airborne drone at rest and
  // every same-layer pair at least min_xy apart for settle_time (true once that holds; resets guard_rest_since_ otherwise)
  bool guardBraking(const std::vector<DroneId>& drones, std::string* who) const;
  // a participant held by the guard (braking, or stopped by it) and this close (XY) to the drone it brakes for
  bool guardTooClose(const std::vector<DroneId>& drones, double max_xy, std::string* who) const;
  bool guardSettled(double now);
  void guardPauseFormation(const std::string& who, double now, MissionOutput& out);
  // HOVER: a guard brake holds the whole swarm where it is (running GOTOs stopped); at rest and apart -> each stopped GOTO is started
  // again if its target is clear (goto_resumes), else cancelled
  void updateHoverGuard(double now, MissionOutput& out);
  // the swarm hold of the guard: every drone's task ends (GOTO, move group, wave, path) and it holds where it is; a drone still braking
  // COASTS instead (guardCoasting: it keeps only the speed it has toward the other drone, which the brake ramps to 0) and is held
  // where it comes to rest (guardHoldPending), so nothing pulls it back to where the brake began
  void guardHoldAll();
  void guardHoldPending();
  // where a drone is held by the guard: its measured x/y, its REFERENCE height (horizontal only: never the bobbing measured z)
  Vec3 guardHoldPoint(DroneId id) const;
  // holds drone id at guardHoldPoint; when that changes its height (wave hold: everyone to the wave's base height) it flies there on a
  // smooth minimum-jerk move instead of a step
  void guardPlace(DroneId id);
  bool takeoffGroupsPending() const { return takeoff_group_ + 1 < takeoff_groups_.size(); }
  // formation states (S7/S8)
  void startFormation(const OperatorCommand& cmd, double now, MissionOutput& out);
  bool formationSlotsInView(const OperatorCommand& cmd, MissionOutput& out);   // false: a slot is too near the camera view edge (refused)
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
  std::map<std::pair<DroneId, DroneId>, double> proximity_since_;   // pair (i < j) -> first tick closer than separation_guard.emergency.land_xy
  std::vector<std::pair<DroneId, DroneId>> takeoff_close_pairs_;   // (hovering, taking off) close pairs: exempt from the emergency landing until they are apart
  std::vector<GuardDrone> guard_;                 // the separation guard's last result (setGuardStatus)
  double guard_rest_since_ = -1.0;                // s, all at rest and apart since (-1 not)
  double guard_pause_since_ = -1.0;               // s, the formation / wave is held by the guard since
  int wave_restarts_used_ = 0;                    // restarts of the current WAVE command after a guard hold
  std::vector<std::pair<DroneId, Vec3>> wave_guard_starts_;
  std::vector<DroneId> guard_hold_pending_;      // braked drones that get their hold point where they stop (guardHoldPending)
  OperatorCommand formation_cmd_;                // the last FORMATION that started (a guard-stopped wave makes it again)
  bool guard_rewave_ = false;                    // the next WAVE is the guard's restart: its restart count goes on
  double guard_hold_z_ = -1.0;                    // m, wave hold: the common height every drone is held at (< 0: each keeps its own)
  bool hover_pause_ = false;                      // HOVER held by the separation guard
  std::map<DroneId, Vec3> goto_targets_;          // operator GOTOs running now (drone -> target)
  std::vector<std::pair<DroneId, Vec3>> paused_gotos_;   // GOTOs stopped by the guard hold (resumed or cancelled when it ends)
  std::map<DroneId, int> goto_resumes_used_;      // per drone, resumes of its current GOTO command   // start points of the held wave (its restart flies back to them)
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
};

}  // namespace magis_swarm_control
