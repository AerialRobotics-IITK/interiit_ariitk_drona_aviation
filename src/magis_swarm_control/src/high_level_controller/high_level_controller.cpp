#include "magis_swarm_control/high_level_controller/high_level_controller.hpp"

#include <algorithm>
#include <chrono>

namespace magis_swarm_control {

// one hold slot and one mover slot per drone
HighLevelController::HighLevelController(const SwarmControlParams& params, const SeparationChecker& separation)
    : params_(params),
      separation_(separation),
      holds_(static_cast<size_t>(params.swarm.num_drones)),
      mover_index_(static_cast<size_t>(params.swarm.num_drones), -1) {}

// ------------------------------------------------------------------------------ hold points

// gives a drone a point to hold: its reference stays there with zero velocity
void HighLevelController::setHold(DroneId drone, const Vec3& point) {
  if (drone < 0 || drone >= static_cast<int>(holds_.size())) return;
  holds_[drone].point = point;
  holds_[drone].valid = true;
}

// every drone holds where it is right now
void HighLevelController::holdAll(const SwarmSnapshot& snap) {
  for (size_t i = 0; i < holds_.size() && i < snap.drones.size(); ++i) setHold(static_cast<DroneId>(i), snap.drones[i].position);
}

// the drone has no hold point any more
void HighLevelController::clearHold(DroneId drone) {
  if (drone < 0 || drone >= static_cast<int>(holds_.size())) return;
  holds_[drone].valid = false;
}

// ------------------------------------------------------------------------------ planning

// starts formation planning on a background thread so the 50 Hz loop never waits
// drones that are not in the formation are passed in as standing obstacles
void HighLevelController::requestPlan(const FormationRequest& request, const SwarmSnapshot& snap) {
  std::vector<Vec3> positions;   // same order as request.participants
  for (DroneId id : request.participants)
    positions.push_back(id >= 0 && id < static_cast<int>(snap.drones.size()) ? snap.drones[id].position : Vec3::Zero());
  // drones that do not take part in the formation: the planner treats them as standing obstacles for parking
  FormationRequest req = request;
  req.other_positions.clear();
  for (const DroneState& d : snap.drones) {
    if (!d.odom_fresh) continue;
    if (std::find(request.participants.begin(), request.participants.end(), d.id) != request.participants.end()) continue;
    req.other_positions.push_back(d.position);
  }
  const PlannerParams planner = params_.high_level.planner;
  const SafetyParams safety = params_.safety;
  // a previous, unfinished plan is dropped (its future is replaced; the worker finishes on its own)
  plan_ = std::async(std::launch::async, [req, positions, planner, safety]() {
    return planFormation(req, positions, planner, safety);
  });
}

// true once the background plan has finished (does not wait)
bool HighLevelController::planReady() {
  return plan_.valid() && plan_.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
}

// returns the finished plan
FormationPlan HighLevelController::takePlan() {
  if (!plan_.valid()) return FormationPlan();
  return plan_.get();
}

// ------------------------------------------------------------------------------ move group

// forgets the current move group and the freeze
void HighLevelController::resetGroup() {
  transition_.reset();
  finished_ = false;
  group_ = MoveGroup();
  std::fill(mover_index_.begin(), mover_index_.end(), -1);
  frozen_since_ = -1.0;
  last_freeze_ = FreezeDecision();
}

// starts flying one move group: all its drones arrive together
void HighLevelController::startMoveGroup(const MoveGroup& group, const SwarmSnapshot& snap) {
  resetGroup();
  group_ = group;
  transition_ = std::make_unique<SynchronisedTransition>(group_, params_.high_level.transition);
  progress_ = makeProgress(*transition_, params_.high_level.transition);
  const auto& movers = transition_->movers();   // the real movers only (zero-length paths are dropped)
  for (size_t k = 0; k < movers.size(); ++k)
    if (movers[k] >= 0 && movers[k] < static_cast<int>(mover_index_.size())) mover_index_[movers[k]] = static_cast<int>(k);
  finished_ = movers.empty();   // nothing has to move
  last_snap_ = snap;
}

// remembers which drones the collision filter braked in the last tick (used by advanceGroup)
void HighLevelController::setCollisionBlocked(const std::vector<bool>& blocked, double distance) {
  collision_blocked_ = blocked;
  collision_distance_ = distance;
}

// stops the move group, every mover holds where it is now
void HighLevelController::stopMoveGroup() {
  if (!transition_) return;
  for (DroneId id : group_.movers)
    if (id >= 0 && id < static_cast<int>(last_snap_.drones.size())) setHold(id, last_snap_.drones[id].position);
  resetGroup();
}

// the move group has arrived: clears it (the mission sets the new hold points)
void HighLevelController::finishMoveGroup() { resetGroup(); }

// every tick of a move: asks the separation checker, moves the progress on or slows it to a stop (freeze), and marks the group finished at the end
void HighLevelController::advanceGroup(const SwarmSnapshot& snap, double dt, double now) {
  if (!transition_ || finished_) return;
  // current reference of every drone of the group, same order as group_.movers (dropped ones: start of path)
  std::vector<Vec3> refs;
  const auto& real = transition_->movers();
  for (size_t g = 0; g < group_.movers.size(); ++g) {
    const int k = group_.movers[g] >= 0 && group_.movers[g] < static_cast<int>(mover_index_.size()) ? mover_index_[group_.movers[g]] : -1;
    if (k >= 0 && k < static_cast<int>(real.size())) refs.push_back(transition_->sample(k, progress_.tau, progress_.scale).position);
    else refs.push_back(g < group_.paths.size() && !group_.paths[g].empty() ? group_.paths[g].front() : Vec3::Zero());
  }
  last_freeze_ = separation_.freezeDecision(group_, refs, snap);
  // the collision filter holds a mover back: stop the shared progress, or the reference would run away from the drone
  if (!last_freeze_.freeze) {
    for (DroneId id : group_.movers) {
      if (id >= 0 && id < static_cast<int>(collision_blocked_.size()) && collision_blocked_[id]) {
        last_freeze_.freeze = true;
        last_freeze_.reason = FaultCode::TOO_CLOSE;
        last_freeze_.a = id;
        last_freeze_.value = collision_distance_;
        break;
      }
    }
  }
  const bool go = !last_freeze_.freeze;
  if (go) frozen_since_ = -1.0;
  else if (frozen_since_ < 0.0) frozen_since_ = now;
  advance(progress_, dt, go);
  if (finished(progress_)) {
    finished_ = true;
    frozen_since_ = -1.0;
  }
}

// ------------------------------------------------------------------------------ wave

// forgets the wave and everything it stored
void HighLevelController::dropWave() {
  linear_.reset();
  circular_.reset();
  wave_drones_.clear();
  wave_order_.clear();
  wave_start_.clear();
  wave_radius_ = 0.0;
  wave_started_ = false;
}

// checks that the drones really are on a line (linear) or a circle (circular); returns the reason if not, empty text if ok
std::string HighLevelController::checkWave(WaveKind kind, const std::vector<DroneId>& drones, const SwarmSnapshot& snap) {
  dropWave();
  wave_kind_ = kind;
  if (kind == WaveKind::LINEAR) {
    linear_ = std::make_unique<LinearWave>(params_.wave);
    const auto r = linear_->check(drones, snap);
    if (!r.ok) {
      const std::string reason = r.reason;
      dropWave();
      return reason.empty() ? std::string("drones are not on a line") : reason;
    }
    wave_order_ = r.order;
  } else {
    circular_ = std::make_unique<CircularWave>(params_.wave);
    const auto r = circular_->check(drones, snap);
    if (!r.ok) {
      const std::string reason = r.reason;
      dropWave();
      return reason.empty() ? std::string("drones are not on a circle") : reason;
    }
    wave_order_ = r.order;
    wave_radius_ = r.radius;
  }
  wave_drones_ = drones;
  return "";
}

// refuses if the wave would be faster than max_speed, otherwise remembers every drone's start point and starts the wave
std::string HighLevelController::startWave(const std::vector<DroneId>& drones, const SwarmSnapshot& snap, double now) {
  if (!linear_ && !circular_) return "no wave was checked";
  // refuse to start when the wave would be faster than wave.max_speed
  const std::string refusal = linear_ ? linear_->startRefusal() : CircularWave::startRefusal(params_.wave, wave_radius_);
  if (!refusal.empty()) {
    dropWave();
    return refusal;
  }
  wave_drones_ = drones;
  wave_start_.clear();
  for (DroneId id : wave_drones_)
    wave_start_.push_back(id >= 0 && id < static_cast<int>(snap.drones.size()) ? snap.drones[id].position : Vec3::Zero());
  if (linear_) linear_->start(wave_order_, snap, now);
  else circular_->start(wave_order_, snap, now);
  wave_started_ = true;
  return "";
}

// asks the wave to finish smoothly
void HighLevelController::stopWave(double now) {
  if (!wave_started_) return;
  if (linear_) linear_->stop(now);
  else if (circular_) circular_->stop(now);
}

// which part the wave is in (idle, running, stopping, done)
WavePhase HighLevelController::wavePhase() const {
  if (!wave_started_) return WavePhase::IDLE;
  return linear_ ? linear_->phase() : circular_->phase();
}

// the wave is over: every drone holds its start point again
void HighLevelController::finishWave() {
  for (size_t i = 0; i < wave_drones_.size() && i < wave_start_.size(); ++i) setHold(wave_drones_[i], wave_start_[i]);
  dropWave();
}

// takes a faulty drone out of the wave, the others carry on
void HighLevelController::dropWaveDrone(DroneId drone) {
  if (!wave_started_) return;
  for (size_t i = 0; i < wave_drones_.size(); ++i) {
    if (wave_drones_[i] != drone) continue;
    wave_drones_.erase(wave_drones_.begin() + i);
    if (i < wave_start_.size()) wave_start_.erase(wave_start_.begin() + i);
    return;
  }
}

// ------------------------------------------------------------------------------ step

// every tick: one reference (position, velocity, yaw) per drone
// wave drone -> wave reference, mover -> move group sample, otherwise its hold point with zero velocity
std::vector<DesiredState> HighLevelController::step(const SwarmSnapshot& snap,
                                                    const std::vector<DroneRecord>& records, double now) {
  (void)records;
  last_snap_ = snap;
  double dt = 1.0 / params_.mission.control_rate;
  if (last_step_ >= 0.0 && now > last_step_ && now - last_step_ <= 0.5) dt = now - last_step_;
  last_step_ = now;
  advanceGroup(snap, dt, now);
  // The wave advances its own clock. The separation freeze is NOT applied to a wave: the vertical bob keeps the xy
  // distances fixed and the circular wave's rotation is rigid (all distances constant), and a stalled wave would
  // break its phases.
  if (wave_started_) {
    if (linear_) linear_->step(now);
    else if (circular_) circular_->step(now);
  }
  std::vector<char> in_wave(holds_.size(), 0);
  if (wave_started_)
    for (DroneId id : wave_drones_)
      if (id >= 0 && id < static_cast<int>(in_wave.size())) in_wave[id] = 1;

  std::vector<DesiredState> out(holds_.size());
  for (size_t i = 0; i < holds_.size(); ++i) {
    DesiredState& d = out[i];
    // Reference choice, in this order: wave running -> wave reference;
    // mover of the active move group -> transition sample; otherwise the hold point, zero velocity.
    const int k = i < mover_index_.size() ? mover_index_[i] : -1;
    if (in_wave[i]) {   // reference() keeps answering while the wave is STOPPING and after it is DONE (final point)
      const ReferencePoint r = linear_ ? linear_->reference(static_cast<DroneId>(i), now)
                                       : circular_->reference(static_cast<DroneId>(i), now);
      d.ref.position = r.position;
      d.ref.velocity = r.velocity;
    } else if (transition_ && k >= 0 && k < static_cast<int>(transition_->movers().size())) {
      const auto s = transition_->sample(k, progress_.tau, progress_.scale);
      d.ref.position = s.position;
      d.ref.velocity = s.velocity;
    } else if (holds_[i].valid) {
      d.ref.position = holds_[i].point;
      d.ref.velocity = Vec3::Zero();
    } else {
      continue;   // DesiredState{} has valid = false: the low level holds on its own
    }
    d.ref.yaw = params_.high_level.formation.yaw;   // acceleration and yaw rate stay 0
    d.stamp = now;
    d.valid = true;
  }
  return out;
}

}  // namespace magis_swarm_control
