#include "magis_swarm_control/high_level_controller/high_level_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>

#include "magis_swarm_control/utils/math_utils.hpp"

namespace magis_swarm_control {

// one hold slot and one mover slot per drone
HighLevelController::HighLevelController(const SwarmControlParams& params, const SeparationChecker& separation)
    : params_(params),
      separation_(separation),
      holds_(static_cast<size_t>(params.swarm.num_drones)),
      landings_(static_cast<size_t>(params.swarm.num_drones)),
      gotos_(static_cast<size_t>(params.swarm.num_drones)),
      paths_(static_cast<size_t>(params.swarm.num_drones)),
      path_lift_(static_cast<size_t>(params.swarm.num_drones), 0),
      last_ref_(static_cast<size_t>(params.swarm.num_drones)),
      mover_loc_(static_cast<size_t>(params.swarm.num_drones), std::make_pair(-1, -1)),
      base_period_(params.wave.period),
      base_phase_step_(params.wave.phase_step),
      base_ring_omega_(params.wave.ring_omega),
      base_ring_amplitude_(params.wave.ring_amplitude),
      base_ring_laps_(params.wave.ring_laps) {}

// the ring speed at which the bobbing asks for exactly z_track_speed: A k (N/2) omega = z_track_speed
double HighLevelController::ringOmegaFollowable(double k, int n) const {
  const WaveParams& w = params_.wave;
  const double per_omega = w.ring_amplitude * k * 0.5 * static_cast<double>(n);   // m/s of climb per rad/s of ring speed
  return per_omega > 0.0 ? w.z_track_speed / per_omega : std::numeric_limits<double>::infinity();
}

void HighLevelController::setRingWave(double k, double v, int n) {
  params_.wave.ring_amplitude = base_ring_amplitude_;
  params_.wave.ring_laps = base_ring_laps_;
  params_.wave.z_omega_k = k;
  params_.wave.ring_speed_factor = v;
  params_.wave.ring_omega = v * std::min(base_ring_omega_, ringOmegaFollowable(k, n));
}

// no bobbing, so nothing but max_speed_xy and the ring acceleration limits the speed
void HighLevelController::setSpinWave(double v, int laps) {
  params_.wave.z_omega_k = 1.0;
  params_.wave.ring_speed_factor = v;
  params_.wave.ring_amplitude = 0.0;
  params_.wave.ring_omega = v * base_ring_omega_;
  params_.wave.ring_laps = laps > 0 ? laps : base_ring_laps_;
}

// always set from the yaml values, so a k / v of one wave never carries over to the next (or to the rotate_once circle,
// which also uses period and phase_step)
void HighLevelController::setLineWave(double k, double v, int n) {
  params_.wave.period = base_period_ / v;
  params_.wave.phase_step = base_phase_step_;
  if (k != 1.0) params_.wave.phase_step = k * params_.wave.phaseStepFor(n);
}

// ------------------------------------------------------------------------------ hold points

// gives a drone a point to hold: its reference stays there with zero velocity
void HighLevelController::setHold(DroneId drone, const Vec3& point) {
  if (drone < 0 || drone >= static_cast<int>(holds_.size())) return;
  holds_[drone].point = point;
  holds_[drone].valid = true;
  gotos_[drone].valid = false;   // a new hold point ends a GOTO move
  paths_[drone].clear();         // and a take-off path
  path_lift_[drone] = 0;
}

// every drone holds where it is right now
void HighLevelController::holdAll(const SwarmSnapshot& snap) {
  for (size_t i = 0; i < holds_.size() && i < snap.drones.size(); ++i) setHold(static_cast<DroneId>(i), snap.drones[i].position);
}

bool HighLevelController::lastReference(DroneId drone, Vec3* position) const {
  if (drone < 0 || drone >= static_cast<int>(last_ref_.size()) || !last_ref_[drone].valid) return false;
  if (position) *position = last_ref_[drone].point;
  return true;
}

// the drone has no hold point any more
void HighLevelController::clearHold(DroneId drone) {
  if (drone < 0 || drone >= static_cast<int>(holds_.size())) return;
  holds_[drone].valid = false;
  landings_[drone].valid = false;
  gotos_[drone].valid = false;
  paths_[drone].clear();
  path_lift_[drone] = 0;
}

// the drone descends from `start` at land_speed with x/y held (see step())
void HighLevelController::setLanding(DroneId drone, const Vec3& start, double now) {
  if (drone < 0 || drone >= static_cast<int>(landings_.size())) return;
  landings_[drone].start = start;
  landings_[drone].t0 = now;
  landings_[drone].valid = true;
  holds_[drone].valid = false;
  gotos_[drone].valid = false;
  paths_[drone].clear();
  path_lift_[drone] = 0;
}

// ------------------------------------------------------------------------------ GOTO

bool HighLevelController::gotoActive(DroneId drone) const {
  return drone >= 0 && drone < static_cast<int>(gotos_.size()) && gotos_[drone].valid;
}

void HighLevelController::startRecovery(DroneId drone, const Vec3& from, const Vec3& target) {
  if (drone < 0 || drone >= static_cast<int>(gotos_.size())) return;
  const SafetyParams& s = params_.safety;
  setHold(drone, target);
  if (s.recover_min_time <= 0.0) return;
  const double L = (target - from).norm();
  GotoReference& r = gotos_[drone];
  r.start = from;
  r.target = target;
  r.T = L > 0.0 ? std::max(s.recover_min_time, duration(L, s.recover_speed, s.recover_accel)) : s.recover_min_time;
  r.t0 = -1.0;
  r.cap_xy = s.recover_max_vel_xy;
  r.cap_z = 0.0;
  r.climb = false;
  r.off_floor = false;
  r.recovery = true;
  r.valid = true;
  holds_[drone].valid = false;
}

bool HighLevelController::recoveryTarget(DroneId drone, Vec3* target) const {
  if (!gotoActive(drone) || !gotos_[drone].recovery) return false;
  if (target) *target = gotos_[drone].target;
  return true;
}

// the take-off climb: minimum jerk from the measured position at the hand-off to (x0, y0, h), speed caps sent with the reference
// one straight line of a take-off: minimum jerk, duration from the take-off speeds and accelerations, speed caps sent with the reference
void HighLevelController::startTakeoffSegment(DroneId drone, const Vec3& from, const Vec3& target, bool climb) {
  const TakeoffParams& t = params_.high_level.takeoff;
  const double Lz = std::fabs(target.z() - from.z());
  const double Lxy = (target - from).head<2>().norm();
  double T = T_MIN;
  if (Lz > 0.0) T = std::max(T, duration(Lz, t.speed_z, t.accel_z));
  if (Lxy > 0.0) T = std::max(T, duration(Lxy, t.speed_xy, t.accel_xy));
  GotoReference& r = gotos_[drone];
  r.start = from;
  r.target = target;
  r.T = T;
  r.t0 = -1.0;
  r.cap_xy = t.speed_xy;
  r.cap_z = t.speed_z;
  r.recovery = false;
  r.climb = climb;
  r.off_floor = false;
  r.valid = true;
  holds_[drone].valid = false;   // until the move ends it is the reference (setHold at its end brings the hold point back)
}

std::string HighLevelController::startTakeoffClimb(DroneId drone, const Vec3& from, const Vec3& target) {
  if (drone < 0 || drone >= static_cast<int>(gotos_.size())) return "no such drone";
  const TakeoffParams& t = params_.high_level.takeoff;
  const double Lz = std::fabs(target.z() - from.z());
  paths_[drone].clear();
  startTakeoffSegment(drone, from, target, true);
  const double T = gotos_[drone].T;
  char text[200];
  std::snprintf(text, sizeof(text),
                "climb %.2f m in %.1f s (minimum jerk, peak climb speed %.2f m/s, xy speed capped at %.2f m/s; x/y pulled back to the start point, "
                "exponentially stronger with distance, until %.0f cm off the floor)",
                Lz, T, PEAK_SPEED * Lz / T, t.speed_xy, 100.0 * t.floor_height);
  return text;
}

// the take-off path of a later take-off wave: the first line is the climb (floor hold), the others follow one after the other
std::string HighLevelController::startTakeoffPath(DroneId drone, const Vec3& from, const std::vector<Vec3>& waypoints) {
  if (drone < 0 || drone >= static_cast<int>(gotos_.size())) return "no such drone";
  if (waypoints.empty()) return "no waypoints";
  (void)from;
  setHold(drone, waypoints.front());   // the lift-off: the side height at once, like wave 1 (step() starts the next lines)
  paths_[drone].assign(waypoints.begin() + 1, waypoints.end());
  path_lift_[drone] = paths_[drone].empty() ? 0 : 1;
  std::string text = "lift-off to the first point at once, then " + std::to_string(paths_[drone].size()) + " minimum-jerk line(s); through";
  char p[48];
  for (const Vec3& w : waypoints) {
    std::snprintf(p, sizeof(p), " (%.2f, %.2f, %.2f)", w.x(), w.y(), w.z());
    text += p;
  }
  return text;
}

// plans one minimum-jerk move from the drone's current reference (its hold point) to the target
std::string HighLevelController::startGoto(DroneId drone, const Vec3& target, const SwarmSnapshot& snap, std::string& note) {
  if (drone < 0 || drone >= static_cast<int>(gotos_.size()) || drone >= static_cast<int>(snap.drones.size())) return "no such drone";
  if (gotos_[drone].valid) return "a GOTO is already running for this drone (STOP, or wait for it to arrive)";
  const Vec3 start = holds_[drone].valid ? holds_[drone].point : snap.drones[drone].position;
  // the target must lie inside the arena in z
  const ArenaBounds& a = params_.swarm.arena;
  if (target.z() < a.min.z() || target.z() > a.max.z()) {
    char text[160];
    std::snprintf(text, sizeof(text), "target z %.2f m is outside the arena (%.2f to %.2f m)", target.z(), a.min.z(), a.max.z());
    return text;
  }
  const double L = (target - start).norm();
  if (L < 1e-3) return "the drone is already there";
  const GoToParams& g = params_.high_level.go_to;
  GotoReference& r = gotos_[drone];
  r.start = start;
  r.target = target;
  r.T = duration(L, g.speed, g.accel);
  r.t0 = -1.0;   // the clock starts with the first tick that samples it
  r.cap_xy = 0.0;
  r.cap_z = 0.0;
  r.recovery = false;
  r.climb = false;
  r.valid = true;
  paths_[drone].clear();
  char text[200];
  std::snprintf(text, sizeof(text), "%.2f m in %.1f s (minimum jerk, peak speed %.2f m/s, peak acceleration %.2f m/s2)", L, r.T,
                PEAK_SPEED * L / r.T, PEAK_ACCEL * L / (r.T * r.T));
  note = text;
  return "";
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
  solo_.reset();
  wave_drones_.clear();
  wave_order_.clear();
  wave_start_.clear();
  wave_radius_ = 0.0;
  wave_centre_ = Vec3::Zero();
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
    wave_centre_ = r.centre;
  }
  wave_drones_ = drones;
  return "";
}

// refuses if the wave would be faster than max_speed, otherwise remembers every drone's start point and starts the wave
std::string HighLevelController::startWave(const std::vector<DroneId>& drones, const SwarmSnapshot& snap, double now) {
  if (!linear_ && !circular_) return "no wave was checked";
  // refuse to start when the wave would be faster than wave.max_speed
  std::string refusal = linear_ ? linear_->startRefusal() : CircularWave::startRefusal(params_.wave, wave_radius_, static_cast<int>(wave_order_.size()));
  // continuous circular wave: the climb rate must be one the low level can ask for, and the bobbing must stay in the
  // planner's height layer
  const WaveParams& w = params_.wave;
  if (refusal.empty() && circular_ && w.circle_mode == CircleMode::CONTINUOUS) {
    char text[200];
    // the z velocity A k (N/2) omega must be one the low level passes on (it clips at max_vel_z)
    const double climb = w.ring_amplitude * w.ringOmegaZ(static_cast<int>(wave_order_.size()));
    if (climb > params_.low_level.max_vel_z) {
      std::snprintf(text, sizeof(text), "wave refused: z speed %.3f m/s (A k (N/2) omega) is above low_level.max_vel_z %.3f m/s",
                    climb, params_.low_level.max_vel_z);
      refusal = text;
    }
    // the bobbing stays in the planner's height layer
    const PlannerParams& pl = params_.high_level.planner;
    for (DroneId id : drones) {
      if (!refusal.empty() || id < 0 || id >= static_cast<int>(snap.drones.size())) continue;
      const double z = snap.drones[id].position.z();
      if (z - w.ring_amplitude < pl.z_min || z + w.ring_amplitude > pl.z_max) {
        std::snprintf(text, sizeof(text), "wave refused: drone at z %.2f m would bob from %.2f to %.2f m, outside planner z_min..z_max %.2f..%.2f m",
                      z, z - w.ring_amplitude, z + w.ring_amplitude, pl.z_min, pl.z_max);
        refusal = text;
      }
    }
    // the whole ring (radius R round the fitted centre, at the top and bottom of the bobbing) inside the arena
    const Vec3& c = wave_centre_;
    for (int i = 0; i < 72 && refusal.empty(); ++i) {
      const double th = 6.283185307179586 * i / 72.0;
      for (double dz : {-w.ring_amplitude, w.ring_amplitude}) {
        const std::string bad = insideLimits(Vec3(c.x() + wave_radius_ * std::cos(th), c.y() + wave_radius_ * std::sin(th), c.z() + dz));
        if (!bad.empty()) {
          refusal = "wave refused: " + bad;
          break;
        }
      }
    }
  }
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

// inside the arena
std::string HighLevelController::insideLimits(const Vec3& p) const {
  const ArenaBounds& a = params_.swarm.arena;
  char text[160];
  if (p.x() < a.min.x() || p.x() > a.max.x() || p.y() < a.min.y() || p.y() > a.max.y() ||
      p.z() < a.min.z() || p.z() > a.max.z()) {
    std::snprintf(text, sizeof(text), "the path leaves the arena at (%.2f, %.2f, %.2f)", p.x(), p.y(), p.z());
    return text;
  }
  return "";
}

// one drone alone: checks the numbers and the whole path, then starts the up-and-down (linear sine) or the circle
std::string HighLevelController::startSoloWave(const std::string& shape, DroneId drone, double size, double time, int count,
                                               const SwarmSnapshot& snap, double now, std::string& note) {
  dropWave();
  if (drone < 0 || drone >= static_cast<int>(snap.drones.size())) return "unknown drone";
  const WaveParams& w = params_.wave;
  // from the commanded hover point (not the measured position): no jump in the reference, and repeated runs do not creep
  const Vec3 start = holds_[drone].valid ? holds_[drone].point : snap.drones[drone].position;
  const bool circle = shape == "circle";
  const double speed = 2.0 * M_PI * size / time;
  char text[220];
  if (time < w.solo_min_period) {
    std::snprintf(text, sizeof(text), "%.1f s per %s is below wave.solo.min_period %.1f s", time, circle ? "lap" : "cycle", w.solo_min_period);
    return text;
  }
  if (circle && size < w.solo_min_radius) {
    std::snprintf(text, sizeof(text), "radius %.2f m is below wave.solo.min_radius %.2f m", size, w.solo_min_radius);
    return text;
  }
  if (speed > w.max_speed) {
    std::snprintf(text, sizeof(text), "peak speed %.3f m/s is above max_speed %.3f m/s (smaller %s or more seconds per %s)", speed,
                  w.max_speed, circle ? "radius" : "height", circle ? "lap" : "cycle");
    return text;
  }
  if (circle) {
    if (count * time < w.ramp_time) return "the circle is shorter than wave.ramp_time";
    const Vec3 centre = SoloCircle::centreFor(start, params_.high_level.formation.centre, size);
    for (int i = 0; i < 72; ++i) {
      const double th = 2.0 * M_PI * i / 72.0;
      const std::string bad = insideLimits(Vec3(centre.x() + size * std::cos(th), centre.y() + size * std::sin(th), start.z()));
      if (!bad.empty()) return bad;
    }
    solo_ = std::make_unique<SoloCircle>();
    solo_->start(drone, start, centre, time, count, w.ramp_time, now);
    wave_kind_ = WaveKind::CIRCULAR;   // a fault in a moving circle lands the drone at once, like the formation circle
    wave_radius_ = size;
    std::snprintf(text, sizeof(text), "circle: radius %.2f m, %.1f s per lap, %d lap(s), %.2f m/s, centre (%.2f, %.2f), height %.2f m, %.0f s in total",
                  size, time, count, speed, centre.x(), centre.y(), start.z(), solo_->duration());
  } else {
    for (double dz : {-size, size}) {
      const std::string bad = insideLimits(start + Vec3(0.0, 0.0, dz));
      if (!bad.empty()) return bad;
    }
    WaveParams p = w;
    p.amplitude = size;
    p.period = time;
    p.cycles = count;
    linear_ = std::make_unique<LinearWave>(p);
    SwarmSnapshot from = snap;
    from.drones[drone].position = start;
    linear_->start({drone}, from, now);
    wave_kind_ = WaveKind::LINEAR;
    std::snprintf(text, sizeof(text), "bob: %.2f m up and down (z %.2f to %.2f m), %.1f s per cycle, %d cycle(s), %.2f m/s, %.0f s in total", size,
                  start.z() - size, start.z() + size, time, count, speed, 2.0 * w.ramp_time + count * time);
  }
  note = text;
  wave_drones_ = {drone};
  wave_order_ = {drone};
  wave_start_ = {start};
  wave_started_ = true;
  return "";
}

// asks the wave to finish smoothly
void HighLevelController::stopWave(double now) {
  if (!wave_started_) return;
  if (linear_) linear_->stop(now);
  else if (circular_) circular_->stop(now);
  else if (solo_) solo_->stop(now);
}

// which part the wave is in (idle, running, stopping, done)
WavePhase HighLevelController::wavePhase() const {
  if (!wave_started_) return WavePhase::IDLE;
  return linear_ ? linear_->phase() : circular_ ? circular_->phase() : solo_->phase();
}

// the wave is over: every drone holds its start point again
void HighLevelController::finishWave() {
  for (size_t i = 0; i < wave_drones_.size() && i < wave_start_.size(); ++i) setHold(wave_drones_[i], wave_start_[i]);
  dropWave();
}

bool HighLevelController::waveStart(DroneId drone, Vec3* point) const {
  for (size_t i = 0; i < wave_drones_.size() && i < wave_start_.size(); ++i)
    if (wave_drones_[i] == drone) {
      *point = wave_start_[i];
      return true;
    }
  return false;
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
    else if (solo_) solo_->step(now);
  }
  std::vector<char> in_wave(holds_.size(), 0);
  if (wave_started_)
    for (DroneId id : wave_drones_)
      if (id >= 0 && id < static_cast<int>(in_wave.size())) in_wave[id] = 1;

  std::vector<DesiredState> out(holds_.size());
  for (size_t i = 0; i < holds_.size(); ++i) {
    DesiredState& d = out[i];
    // Reference choice, in this order: controlled landing -> sliding-down z at the landing x/y; wave running -> wave reference;
    // mover of the active move group -> transition sample; otherwise the hold point, zero velocity.
    const auto loc = i < mover_loc_.size() ? mover_loc_[i] : std::make_pair(-1, -1);
    const int gi = loc.first, k = loc.second;
    if (landings_[i].valid) {   // controlled landing: first, whatever else still names this drone
      const LandingReference& L = landings_[i];
      const double v = params_.mission.land_speed;
      double z = L.start.z() - v * std::max(0.0, now - L.t0);
      if (i < snap.drones.size()) z = std::max(z, snap.drones[i].position.z() - params_.mission.land_max_lead);
      d.ref.position = Vec3(L.start.x(), L.start.y(), z);
      d.ref.velocity = Vec3(0.0, 0.0, -v);
    } else if (in_wave[i]) {   // reference() keeps answering while the wave is STOPPING and after it is DONE (final point)
      const DroneId id = static_cast<DroneId>(i);
      const ReferencePoint r = linear_ ? linear_->reference(id, now) : circular_ ? circular_->reference(id, now) : solo_->reference(id, now);
      d.ref.position = r.position;
      d.ref.velocity = r.velocity;
      d.ref.acceleration = r.acceleration;
    } else if (gi >= 0 && gi < static_cast<int>(groups_.size()) && k >= 0) {
      const auto s = groups_[gi].transition->sample(k, groups_[gi].progress.tau, groups_[gi].progress.scale);
      d.ref.position = s.position;
      d.ref.velocity = s.velocity;
      d.ref.acceleration = s.acceleration;
    } else if (gotos_[i].valid) {   // GOTO: a minimum-jerk move, position + velocity + acceleration feed-forward
      GotoReference& G = gotos_[i];
      if (G.t0 < 0.0) G.t0 = now;
      const double tau = (now - G.t0) / G.T;
      const MinJerkSample m = minJerk(tau);
      const Vec3 delta = G.target - G.start;
      d.ref.position = G.start + m.s * delta;
      d.ref.velocity = (m.ds / G.T) * delta;
      d.ref.acceleration = (m.dds / (G.T * G.T)) * delta;
      d.ref.max_vel_xy = G.cap_xy;   // the take-off climb limits the speed of the velocity loop too (0 for a GOTO)
      d.ref.max_vel_z = G.cap_z;
      if (G.recovery) d.ref.max_tilt_deg = params_.safety.recover_max_tilt_deg;
      if (G.climb) {
        if (!G.off_floor && i < snap.drones.size() && snap.drones[i].position.z() >= G.start.z() + params_.high_level.takeoff.floor_height)
          G.off_floor = true;   // latched: a bounce does not put it back on the floor
        if (!G.off_floor) {     // on the floor: x/y stay at the start point, z climbs
          d.ref.position.x() = G.target.x();
          d.ref.position.y() = G.target.y();
          d.ref.velocity.x() = d.ref.velocity.y() = 0.0;
          d.ref.acceleration.x() = d.ref.acceleration.y() = 0.0;
          d.on_floor = true;
        }
      }
      if (tau >= 1.0) {   // arrived: the next line of a take-off path, or the target is the hold point from the next tick
        if (!paths_[i].empty()) {
          const Vec3 next = paths_[i].front();
          paths_[i].erase(paths_[i].begin());
          const Vec3 from = G.target;
          startTakeoffSegment(static_cast<DroneId>(i), from, next, false);
        } else {
          setHold(static_cast<DroneId>(i), G.target);
        }
      }
    } else if (holds_[i].valid) {
      d.ref.position = holds_[i].point;
      d.ref.velocity = Vec3::Zero();
      // take-off path: the lift-off point is reached -> the next lines (sideways, climb) as minimum-jerk moves
      if (path_lift_[i] && i < snap.drones.size() && snap.drones[i].position.z() >= holds_[i].point.z() - kPathReachTol &&
          !paths_[i].empty()) {
        const Vec3 from = holds_[i].point, next = paths_[i].front();
        paths_[i].erase(paths_[i].begin());
        path_lift_[i] = 0;
        startTakeoffSegment(static_cast<DroneId>(i), from, next, false);
      }
    } else {
      continue;   // DesiredState{} has valid = false: the low level holds on its own
    }
    d.ref.yaw = params_.high_level.formation.yaw;   // yaw rate stays 0
    d.stamp = now;
    d.valid = true;
    last_ref_[i].point = d.ref.position;
    last_ref_[i].valid = true;
  }
  return out;
}

}  // namespace magis_swarm_control
