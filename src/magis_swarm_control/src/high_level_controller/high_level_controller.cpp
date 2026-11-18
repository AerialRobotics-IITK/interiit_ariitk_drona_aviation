#include "magis_swarm_control/high_level_controller/high_level_controller.hpp"

#include <algorithm>
#include <chrono>
#include <limits>

#include "magis_swarm_control/utils/math_utils.hpp"

namespace magis_swarm_control {

// one hold slot and one mover slot per drone
HighLevelController::HighLevelController(const SwarmControlParams& params, const SeparationChecker& separation)
    : params_(params),
      separation_(separation),
      holds_(static_cast<size_t>(params.swarm.num_drones)),
      mover_loc_(static_cast<size_t>(params.swarm.num_drones), std::make_pair(-1, -1)) {}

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

// finds, for every drone, which active group moves it and as which mover
void HighLevelController::rebuildMoverIndex() {
  std::fill(mover_loc_.begin(), mover_loc_.end(), std::make_pair(-1, -1));
  for (size_t g = 0; g < groups_.size(); ++g) {
    const auto& movers = groups_[g].transition->movers();   // the real movers only (zero-length paths are dropped)
    for (size_t k = 0; k < movers.size(); ++k)
      if (movers[k] >= 0 && movers[k] < static_cast<int>(mover_loc_.size())) mover_loc_[movers[k]] = {static_cast<int>(g), static_cast<int>(k)};
  }
}

// starts flying one more move group: all its drones arrive together
int HighLevelController::startMoveGroup(const MoveGroup& group, const SwarmSnapshot& snap) {
  ActiveGroup a;
  a.key = next_key_++;
  a.group = group;
  a.transition = std::make_unique<SynchronisedTransition>(a.group, params_.high_level.transition);
  a.progress = makeProgress(*a.transition, params_.high_level.transition);
  a.finished = a.transition->movers().empty();   // nothing has to move
  last_snap_ = snap;
  groups_.push_back(std::move(a));
  rebuildMoverIndex();
  return groups_.back().key;
}

// remembers which drones the collision filter braked in the last tick (used by advanceGroup)
void HighLevelController::setCollisionBlocked(const std::vector<bool>& blocked, double distance) {
  collision_blocked_ = blocked;
  collision_distance_ = distance;
}

// stops every move group, every mover holds where it is now
void HighLevelController::stopMoveGroup() {
  for (const ActiveGroup& g : groups_)
    for (DroneId id : g.group.movers)
      if (id >= 0 && id < static_cast<int>(last_snap_.drones.size())) setHold(id, last_snap_.drones[id].position);
  groups_.clear();
  rebuildMoverIndex();
}

// this move group has arrived: removes it (the mission sets the new hold points)
void HighLevelController::finishMoveGroup(int key) {
  groups_.erase(std::remove_if(groups_.begin(), groups_.end(), [key](const ActiveGroup& g) { return g.key == key; }), groups_.end());
  rebuildMoverIndex();
}

bool HighLevelController::moveGroupFinished(int key) const {
  for (const ActiveGroup& g : groups_)
    if (g.key == key) return g.finished;
  return true;
}

int HighLevelController::activeMovers() const {
  int n = 0;
  for (const ActiveGroup& g : groups_)
    if (!g.finished) n += static_cast<int>(g.transition->movers().size());
  return n;
}

double HighLevelController::travelled(int key, DroneId drone) const {
  for (const ActiveGroup& g : groups_) {
    if (g.key != key) continue;
    if (g.finished) return std::numeric_limits<double>::infinity();
    const auto& movers = g.transition->movers();
    for (size_t k = 0; k < movers.size(); ++k) {
      if (movers[k] != drone) continue;
      const double ref = minJerk(g.progress.tau).s * g.transition->length(static_cast<int>(k));
      if (drone < 0 || drone >= static_cast<int>(last_snap_.drones.size())) return ref;
      return std::min(ref, arcAlongPath(g.transition->path(static_cast<int>(k)), last_snap_.drones[drone].position));
    }
    return -1.0;
  }
  return std::numeric_limits<double>::infinity();
}

FreezeDecision HighLevelController::lastFreeze() const {
  for (const ActiveGroup& g : groups_)
    if (g.frozen_since >= 0.0) return g.freeze;
  return FreezeDecision();
}

double HighLevelController::frozenSince() const {
  double since = -1.0;
  for (const ActiveGroup& g : groups_)
    if (g.frozen_since >= 0.0 && (since < 0.0 || g.frozen_since < since)) since = g.frozen_since;
  return since;
}

// every tick of a move: asks the separation checker, moves the progress on or slows it to a stop (freeze), and marks the group finished at the end
void HighLevelController::advanceGroup(ActiveGroup& ag, const SwarmSnapshot& snap, double dt, double now) {
  if (ag.finished) return;
  // current reference of every drone of the group, same order as ag.group.movers (dropped ones: start of path)
  std::vector<Vec3> refs;
  const auto& real = ag.transition->movers();
  for (size_t g = 0; g < ag.group.movers.size(); ++g) {
    int k = -1;
    for (size_t r = 0; r < real.size(); ++r)
      if (real[r] == ag.group.movers[g]) k = static_cast<int>(r);
    if (k >= 0) refs.push_back(ag.transition->sample(k, ag.progress.tau, ag.progress.scale).position);
    else refs.push_back(g < ag.group.paths.size() && !ag.group.paths[g].empty() ? ag.group.paths[g].front() : Vec3::Zero());
  }
  ag.freeze = separation_.freezeDecision(ag.group, refs, snap);
  // the collision filter holds a mover back: stop the shared progress, or the reference would run away from the drone
  if (!ag.freeze.freeze) {
    for (DroneId id : ag.group.movers) {
      if (id >= 0 && id < static_cast<int>(collision_blocked_.size()) && collision_blocked_[id]) {
        ag.freeze.freeze = true;
        ag.freeze.reason = FaultCode::TOO_CLOSE;
        ag.freeze.a = id;
        ag.freeze.value = collision_distance_;
        break;
      }
    }
  }
  const bool go = !ag.freeze.freeze;
  if (go) ag.frozen_since = -1.0;
  else if (ag.frozen_since < 0.0) ag.frozen_since = now;
  advance(ag.progress, dt, go);
  if (finished(ag.progress)) {
    ag.finished = true;
    ag.frozen_since = -1.0;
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
  for (ActiveGroup& g : groups_) advanceGroup(g, snap, dt, now);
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
    const auto loc = i < mover_loc_.size() ? mover_loc_[i] : std::make_pair(-1, -1);
    const int gi = loc.first, k = loc.second;
    if (in_wave[i]) {   // reference() keeps answering while the wave is STOPPING and after it is DONE (final point)
      const ReferencePoint r = linear_ ? linear_->reference(static_cast<DroneId>(i), now)
                                       : circular_->reference(static_cast<DroneId>(i), now);
      d.ref.position = r.position;
      d.ref.velocity = r.velocity;
    } else if (gi >= 0 && gi < static_cast<int>(groups_.size()) && k >= 0) {
      const auto s = groups_[gi].transition->sample(k, groups_[gi].progress.tau, groups_[gi].progress.scale);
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
