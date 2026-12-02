#pragma once
// The high-level manager: purely mathematical, it only says where each drone should be (position,
// velocity feed-forward, yaw) and never applies feedback corrections. No ROS.
// Per drone, every tick: mover of the active move group -> transition sample; otherwise its hold point.
// A running wave (S9/S10) is the first choice in step(): its drones follow the wave reference.

#include <future>
#include <memory>
#include <string>
#include <vector>

#include "magis_swarm_control/high_level_controller/formation_transition/planning.hpp"
#include "magis_swarm_control/high_level_controller/formation_transition/trajectory.hpp"
#include "magis_swarm_control/high_level_controller/wave/circular_wave.hpp"
#include "magis_swarm_control/high_level_controller/wave/linear_wave.hpp"
#include "magis_swarm_control/high_level_controller/wave/solo_circle.hpp"
#include "magis_swarm_control/safety/separation_checker.hpp"
#include "magis_swarm_control/utils/mission_types.hpp"
#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

class HighLevelController {
 public:
  HighLevelController(const SwarmControlParams& params, const SeparationChecker& separation);

  // Hold points are set only by the mission: (x0, y0, h) after take-off; the slot when a move group ends;
  // the current position when a command is stopped or a fault occurs.
  void setHold(DroneId drone, const Vec3& point);   // also ends a GOTO of that drone
  // GOTO (test command): one drone in HOVER flies to `target` on a minimum-jerk move from where its reference is now; the duration is
  // the longest of 1.875 L / go_to.speed and sqrt(5.7735 L / go_to.accel) (never below T_MIN), so peak speed and acceleration stay
  // within go_to. Position, velocity and acceleration are sent every tick; at the end the target becomes the hold point.
  // "" = started (note = what is flown, for the log), otherwise the refusal (target outside the rest lines, GOTO already running, ...).
  std::string startGoto(DroneId drone, const Vec3& target, const SwarmSnapshot& snap, std::string& note);
  // TAKE-OFF climb: after magisros' hand-off the drone flies from `from` (its measured position) to `target` = (x0, y0, h) on a minimum-jerk
  // move: peak climb speed takeoff.speed_z, horizontal speed capped at takeoff.speed_xy (the caps go to the velocity loop with every
  // reference), peak accelerations takeoff.accel_z / accel_xy. The duration is the longest of the z and xy times (never below T_MIN).
  // Returns what is flown (for the log). At the end the target is the hold point.
  // Until the measured z is takeoff.floor_height above `from`.z the reference x/y is the target's x/y (no velocity, no acceleration) and
  // DesiredState::on_floor is set: the low level then pulls the drone back to it with an exponentially growing force (low_level.floor_hold).
  std::string startTakeoffClimb(DroneId drone, const Vec3& from, const Vec3& target);
  // TAKE-OFF PATH of a later take-off wave (safety.takeoff_stagger): straight lines through `waypoints` from `from`. The first one (the
  // climb at the spot to the side height) lifts off like wave 1: the side height is the hold point AT ONCE (a full climb request, so the
  // drone is through the low zone of the spin-up kick fast); when the measured z is within path_reach_tol of it, the next lines follow as
  // minimum-jerk moves with the take-off speed caps. At the end the last waypoint is the hold point. setHold / clearHold / setLanding /
  // a new path end it. Returns what is flown (for the log).
  std::string startTakeoffPath(DroneId drone, const Vec3& from, const std::vector<Vec3>& waypoints);
  bool gotoActive(DroneId drone) const;
  bool gotoTarget(DroneId drone, Vec3* target) const;   // the target of a running GOTO / move (false: none)
  // the same minimum-jerk move as GOTO with its own peak speed / acceleration; from_measured: it starts at the measured position
  // (not the hold point). Used by the separation guard to move two drones apart, arriving at rest.
  std::string startMove(DroneId drone, const Vec3& target, const SwarmSnapshot& snap, double speed, double accel, bool from_measured,
                        std::string& note);
  // from the collision filter (last tick): a mover with blocked[id] true freezes the move group like a TOO_CLOSE;
  // distance is the centre-to-centre distance of the closest pair, only for the log line
  void setCollisionBlocked(const std::vector<bool>& blocked, double distance);
  void holdAll(const SwarmSnapshot& snap);   // every drone holds its current measured position
  void clearHold(DroneId drone);             // no reference for this drone (DesiredState.valid = false); also ends a landing
  // the last valid reference position step() gave this drone (hold, move group, wave or landing); false if it never had one
  bool lastReference(DroneId drone, Vec3* position) const;
  // controlled landing (mission.land_mode controlled): x/y held at start, z reference start.z - land_speed * (t - now), never more than
  // land_max_lead below the measured z, velocity feed-forward (0, 0, -land_speed). Wins over every other reference until clearHold.
  void setLanding(DroneId drone, const Vec3& start, double now);

  // ---- formation planning: runs on a worker thread, the mission polls planReady() ----
  void requestPlan(const FormationRequest& request, const SwarmSnapshot& snap);
  bool planReady();                // a requested plan has finished
  FormationPlan takePlan();        // only after planReady(); an older unfinished plan is dropped by a new request

  // ---- the active move groups (more than one when a group starts while the one before it still flies; each has its own progress) ----
  int startMoveGroup(const MoveGroup& group, const SwarmSnapshot& snap);   // adds a group; returns its key
  void stopMoveGroup();            // every group ends, the movers hold their CURRENT measured position
  void finishMoveGroup(int key);   // this group ends, hold points stay as the mission set them
  bool moveGroupActive() const { return !groups_.empty(); }
  bool moveGroupFinished(int key) const;   // the reference of this group has reached its end (true also for a key that is not active)
  int activeMovers() const;                // movers of all active groups that have not finished
  // metres the drone has travelled along its path in the active group `key`: the smaller of the reference and the measured position
  // (the drone lags the reference). Infinity when the group is not active (finished), -1 if the drone is not a mover of it
  double travelled(int key, DroneId drone) const;
  FreezeDecision lastFreeze() const;       // of the first frozen group
  double frozenSince() const;              // clock value since which a group is frozen (the earliest), -1 if none

  // ---- the wave (one at a time; LinearWave or CircularWave, chosen by the mission from the existing formation) ----
  // checkWave: is this set of drones in the expected formation (line / circle)? "" = yes, otherwise the reason.
  // It builds the wave object and keeps it for startWave. Not const: it creates the wave.
  std::string checkWave(WaveKind kind, const std::vector<DroneId>& drones, const SwarmSnapshot& snap);
  // startWave: "" = started, otherwise the refusal text (e.g. the peak speed would exceed wave.max_speed).
  std::string startWave(const std::vector<DroneId>& drones, const SwarmSnapshot& snap, double now);
  // a copy of snap where every drone with a reference has its REFERENCE height instead of the measured one: the waves check and start
  // from it (the althold hover bobs 5-15 cm; the measured z put that bob into the start points and refused waves near z_max)
  SwarmSnapshot referenceHeights(const SwarmSnapshot& snap) const;
  // ONE drone alone, no formation: shape "bob" (the linear sine: size = height m, time = s per cycle, count = cycles) or
  // "circle" (size = radius m, time = s per lap, count = laps). Checks speed, limits and that the whole path stays in the
  // arena, then starts it. "" = started (note = what is flown, for the log), otherwise the refusal.
  std::string startSoloWave(const std::string& shape, DroneId drone, double size, double time, int count,
                            const SwarmSnapshot& snap, double now, std::string& note);
  void stopWave(double now);       // the wave ends the way it should: the amplitude ramps down to zero
  WavePhase wavePhase() const;     // IDLE when there is no started wave
  WaveKind waveKind() const { return wave_kind_; }       // kind of the checked / running wave
  double waveRadius() const { return wave_radius_; }   // fitted ring radius of a circular wave, m (log line)
  double waveDuration() const { return circular_ ? circular_->duration() : 0.0; }   // s, circular wave (log line)
  int waveDrones() const { return static_cast<int>(wave_order_.size()); }   // N of the checked / running wave
  // WAVE [k [v]] for the continuous circular wave of n drones, set before checkWave: the shape k (omega_z = k (N/2) omega) and the
  // ring speed omega = v min(ring_omega of the yaml, z_track_speed / (A k n/2)): the fastest the drones can follow, times v
  void setRingWave(double k, double v, int n);
  // WAVE k v on a line: phase step between neighbours = k x the yaml one (or 2 pi / n), period = wave.period / v (1 1 = the yaml wave)
  void setLineWave(double k, double v, int n);
  const WaveParams& waveParams() const { return params_.wave; }   // the wave values in use (after WAVE k v)
  double ringOmega() const { return params_.wave.ring_omega; }   // rad/s, the ring speed of the checked / running wave
  double ringOmegaFollowable(double k, int n) const;              // rad/s, z_track_speed / (A k n/2) (infinite when A is 0)
  bool waveActive() const { return wave_started_; }
  void finishWave();               // setHold at every wave drone's start point, drop the wave
  // separation guard: the wave is dropped AT ONCE without any hold point (the mission then holds every drone where it is);
  // returns each wave drone's start point, for the restart
  std::vector<std::pair<DroneId, Vec3>> abortWave();
  void dropWaveDrone(DroneId drone);   // a faulty / killed drone leaves the running wave: no reference for it any more;
                                       // the wave keeps running for the others (finishWave does not hold it either)

  // One target per drone, every tick. Index = DroneId.
  std::vector<DesiredState> step(const SwarmSnapshot& snap, const std::vector<DroneRecord>& records, double now);

 private:
  struct HoldReference {
    Vec3 point = Vec3::Zero();   // m; the velocity is always zero
    bool valid = false;
  };

  struct GotoReference {
    Vec3 start = Vec3::Zero();    // m, the reference when the GOTO began
    Vec3 target = Vec3::Zero();   // m
    double t0 = 0.0;              // s, clock of the first tick that sampled it (-1 = not yet)
    double T = 1.0;               // s, duration of the move
    double cap_xy = 0.0;          // m/s, horizontal speed cap sent with the reference while it runs (0 = none): the take-off climb
    double cap_z = 0.0;           // m/s, vertical speed cap (0 = none)
    bool climb = false;           // the take-off climb: x/y held at the start point until the drone is off the floor
    bool off_floor = false;       // latched once the measured z passed start.z + takeoff.floor_height
    bool valid = false;
  };

  struct LandingReference {
    Vec3 start = Vec3::Zero();   // m, where the descent began (x/y are held)
    double t0 = 0.0;             // s
    bool valid = false;
  };
  struct ActiveGroup {
    int key = 0;
    MoveGroup group;
    std::unique_ptr<SynchronisedTransition> transition;
    TransitionProgress progress;
    bool finished = false;
    FreezeDecision freeze;
    double frozen_since = -1.0;
  };
  void advanceGroup(ActiveGroup& g, const SwarmSnapshot& snap, double dt, double now);
  void rebuildMoverIndex();

  SwarmControlParams params_;
  const SeparationChecker& separation_;
  std::vector<HoldReference> holds_;
  std::vector<LandingReference> landings_;   // controlled landing, one per drone
  std::vector<GotoReference> gotos_;         // GOTO move, one per drone
  std::vector<std::vector<Vec3>> paths_;     // the waypoints still to fly after the current take-off segment (takeoff_stagger)
  std::vector<char> path_lift_;              // the drone holds its first waypoint (the lift-off) and waits to reach it
  static constexpr double kPathReachTol = 0.05;   // m, the lift-off counts as done this close to the side height (z)
  void startTakeoffSegment(DroneId drone, const Vec3& from, const Vec3& target, bool climb);   // one line of a take-off path
  std::vector<HoldReference> last_ref_;      // the last valid reference position of every drone (lastReference)

  std::future<FormationPlan> plan_;

  std::vector<ActiveGroup> groups_;
  int next_key_ = 0;
  std::vector<std::pair<int, int>> mover_loc_;   // per DroneId: (index into groups_, mover index in its transition), (-1, -1) if not a mover
  std::vector<bool> collision_blocked_;   // per drone, from the collision filter of the last tick
  double collision_distance_ = 0.0;       // m, centre-to-centre distance of the closest blocked pair

  // wave state: exactly one of linear_ / circular_ / solo_ exists between checkWave (startSoloWave) and finishWave
  void dropWave();
  std::unique_ptr<LinearWave> linear_;
  std::unique_ptr<CircularWave> circular_;
  std::unique_ptr<SoloCircle> solo_;     // WAVE circle of one drone
  std::string insideLimits(const Vec3& p) const;   // "" or why a drone may not be at p
  std::vector<DroneId> wave_drones_;     // the drones of the wave
  std::vector<DroneId> wave_order_;      // along the line / around the ring, from check()
  std::vector<Vec3> wave_start_;         // start point of each wave drone (same order as wave_drones_)
  double base_period_ = 0.0;             // wave.period of the yaml (the line wave flies period / v)
  double base_phase_step_ = 0.0;         // wave.phase_step of the yaml (0 = 2 pi / n; the line wave flies k times it)
  double base_ring_omega_ = 0.0;         // wave.ring_omega of the yaml: the ring speed never goes above it (times v)
  double wave_radius_ = 0.0;             // fitted radius of the ring (circular), for startRefusal
  Vec3 wave_centre_ = Vec3::Zero();      // fitted centre of the ring (circular), z = mean height
  bool wave_started_ = false;
  WaveKind wave_kind_ = WaveKind::LINEAR;

  SwarmSnapshot last_snap_;           // the snapshot of the last step(), for stopMoveGroup()
  double last_step_ = -1.0;
};

}  // namespace magis_swarm_control
