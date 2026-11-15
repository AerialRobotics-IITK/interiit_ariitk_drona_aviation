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
#include "magis_swarm_control/safety/separation_checker.hpp"
#include "magis_swarm_control/utils/mission_types.hpp"
#include "magis_swarm_control/utils/utils.hpp"

namespace magis_swarm_control {

class HighLevelController {
 public:
  HighLevelController(const SwarmControlParams& params, const SeparationChecker& separation);

  // Hold points are set only by the mission: (x0, y0, h) after take-off; the slot when a move group ends;
  // the current position when a command is stopped or a fault occurs.
  void setHold(DroneId drone, const Vec3& point);
  // from the collision filter (last tick): a mover with blocked[id] true freezes the move group like a TOO_CLOSE;
  // distance is the centre-to-centre distance of the closest pair, only for the log line
  void setCollisionBlocked(const std::vector<bool>& blocked, double distance);
  void holdAll(const SwarmSnapshot& snap);   // every drone holds its current measured position
  void clearHold(DroneId drone);             // no reference for this drone (DesiredState.valid = false)

  // ---- formation planning: runs on a worker thread, the mission polls planReady() ----
  void requestPlan(const FormationRequest& request, const SwarmSnapshot& snap);
  bool planReady();                // a requested plan has finished
  FormationPlan takePlan();        // only after planReady(); an older unfinished plan is dropped by a new request

  // ---- the active move group (one at a time) ----
  void startMoveGroup(const MoveGroup& group, const SwarmSnapshot& snap);
  void stopMoveGroup();            // movers hold their CURRENT measured position; the group ends
  void finishMoveGroup();          // the group ends, hold points stay as the mission set them
  bool moveGroupActive() const { return static_cast<bool>(transition_); }
  bool moveGroupFinished() const { return transition_ && finished_; }
  FreezeDecision lastFreeze() const { return last_freeze_; }
  double frozenSince() const { return frozen_since_; }   // clock value since which the movers are frozen, -1 if not

  // ---- the wave (one at a time; LinearWave or CircularWave, chosen by the mission from the existing formation) ----
  // checkWave: is this set of drones in the expected formation (line / circle)? "" = yes, otherwise the reason.
  // It builds the wave object and keeps it for startWave. Not const: it creates the wave.
  std::string checkWave(WaveKind kind, const std::vector<DroneId>& drones, const SwarmSnapshot& snap);
  // startWave: "" = started, otherwise the refusal text (e.g. the peak speed would exceed wave.max_speed).
  std::string startWave(const std::vector<DroneId>& drones, const SwarmSnapshot& snap, double now);
  void stopWave(double now);       // the wave ends the way it should: the amplitude ramps down to zero
  WavePhase wavePhase() const;     // IDLE when there is no started wave
  WaveKind waveKind() const { return wave_kind_; }       // kind of the checked / running wave
  double waveRadius() const { return wave_radius_; }   // fitted ring radius of a circular wave, m (log line)
  bool waveActive() const { return wave_started_; }
  void finishWave();               // setHold at every wave drone's start point, drop the wave
  void dropWaveDrone(DroneId drone);   // a faulty / killed drone leaves the running wave: no reference for it any more;
                                       // the wave keeps running for the others (finishWave does not hold it either)

  // One target per drone, every tick. Index = DroneId.
  std::vector<DesiredState> step(const SwarmSnapshot& snap, const std::vector<DroneRecord>& records, double now);

 private:
  struct HoldReference {
    Vec3 point = Vec3::Zero();   // m; the velocity is always zero
    bool valid = false;
  };

  void advanceGroup(const SwarmSnapshot& snap, double dt, double now);
  void resetGroup();

  SwarmControlParams params_;
  const SeparationChecker& separation_;
  std::vector<HoldReference> holds_;

  std::future<FormationPlan> plan_;

  MoveGroup group_;
  std::unique_ptr<SynchronisedTransition> transition_;
  TransitionProgress progress_;
  std::vector<int> mover_index_;      // per DroneId: index into transition_->movers(), -1 if not a mover
  bool finished_ = false;
  FreezeDecision last_freeze_;
  double frozen_since_ = -1.0;
  std::vector<bool> collision_blocked_;   // per drone, from the collision filter of the last tick
  double collision_distance_ = 0.0;       // m, centre-to-centre distance of the closest blocked pair

  // wave state: exactly one of linear_ / circular_ exists between checkWave and finishWave
  void dropWave();
  std::unique_ptr<LinearWave> linear_;
  std::unique_ptr<CircularWave> circular_;
  std::vector<DroneId> wave_drones_;     // the drones of the wave
  std::vector<DroneId> wave_order_;      // along the line / around the ring, from check()
  std::vector<Vec3> wave_start_;         // start point of each wave drone (same order as wave_drones_)
  double wave_radius_ = 0.0;             // fitted radius of the ring (circular), for startRefusal
  bool wave_started_ = false;
  WaveKind wave_kind_ = WaveKind::LINEAR;

  SwarmSnapshot last_snap_;           // the snapshot of the last step(), for stopMoveGroup()
  double last_step_ = -1.0;
};

}  // namespace magis_swarm_control
