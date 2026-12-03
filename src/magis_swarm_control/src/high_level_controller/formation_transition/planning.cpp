#include "magis_swarm_control/high_level_controller/formation_transition/planning.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>
#include <numeric>
#include <queue>
#include <string>

#include "magis_swarm_control/high_level_controller/formation_transition/separation_checker.hpp"
#include "magis_swarm_control/utils/math_utils.hpp"

namespace magis_swarm_control {
namespace {

constexpr double INF = std::numeric_limits<double>::infinity();
constexpr double BIG = 1e7;   // cost of a forbidden (drone, slot) pair in Murty sub-problems
constexpr double PI = 3.14159265358979323846;

using CostMatrix = Eigen::MatrixXd;   // rows = drones, cols = slots, m^2

// planner settings seen by every helper plus the formation height
// dSafe() = horizontal clearance, dzLayer() = vertical clearance, layerStep() = height between two layers
// Planner settings seen by every helper: the tunable PlannerParams plus the formation height.
struct Cfg {
  const PlannerParams& P;
  double h;                                                  // formation height
  double dSafe() const { return P.drone_diameter + P.min_gap; }           // mover vs standing drone and two movers
  double dzLayer() const { return P.dz_safe + 2.0 * P.e_z; }
  double layerStep() const { return dzLayer() + 2.0 * P.ds; }
  double margin(const Vec3& a, const Vec3& b) const { return SeparationChecker::pairMargin(a, b, P); }
};

// horizontal (xy) distance of two points
double hdist(const Vec3& a, const Vec3& b) { return std::hypot(a.x() - b.x(), a.y() - b.y()); }

// ---------------------------------------------------------------- sampled paths
// a path cut into points every ds, with its bounding box and length
struct Sampled {
  std::vector<Vec3> pts;
  Vec3 lo{INF, INF, INF}, hi{-INF, -INF, -INF};
  double length = 0.0;
};

// cuts a path into points every ds
Sampled sample(const Path& p, double ds) {
  Sampled s;
  for (size_t k = 0; k + 1 < p.size(); ++k) {
    const double L = (p[k + 1] - p[k]).norm();
    const int n = std::max(1, static_cast<int>(std::ceil(L / ds)));
    for (int q = 0; q < n; ++q) s.pts.push_back(p[k] + (static_cast<double>(q) / n) * (p[k + 1] - p[k]));
    s.length += L;
  }
  s.pts.push_back(p.back());
  for (const Vec3& q : s.pts)
    for (int a = 0; a < 3; ++a) {
      s.lo[a] = std::min(s.lo[a], q[a]);
      s.hi[a] = std::max(s.hi[a], q[a]);
    }
  return s;
}

// quick lower bound of the clearance between two paths from their bounding boxes
// Lower bound of the margin between anything inside two bounding boxes.
double boxMargin(const Cfg& c, const Sampled& A, const Sampled& B) {
  const double gx = std::max({0.0, A.lo[0] - B.hi[0], B.lo[0] - A.hi[0]});
  const double gy = std::max({0.0, A.lo[1] - B.hi[1], B.lo[1] - A.hi[1]});
  const double gz = std::max({0.0, A.lo[2] - B.hi[2], B.lo[2] - A.hi[2]});
  return std::max(std::hypot(gx, gy) - c.dSafe(), gz - c.dzLayer());
}

// smallest clearance between a path and a standing drone (ds/2 taken off so sampling cannot hide a close pass)
// Smallest margin between a path and a standing point. The margin is 1-Lipschitz along the path, so
// subtracting ds/2 makes the sampled value a guaranteed lower bound.
double pathPointMargin(const Cfg& c, const Sampled& A, const Vec3& q) {
  double m = INF;
  for (const Vec3& p : A.pts) m = std::min(m, c.margin(p, q));
  return m - 0.5 * c.P.ds;
}

// smallest clearance between two paths at any timing (ds taken off)
// Smallest margin between two paths (any timing).
double pathPathMargin(const Cfg& c, const Sampled& A, const Sampled& B) {
  const double bm = boxMargin(c, A, B);
  if (bm > 1.0) return bm;   // far apart: the box gap is already a safe lower bound
  double m = INF;
  for (const Vec3& p : A.pts)
    for (const Vec3& q : B.pts) m = std::min(m, c.margin(p, q));
  return m - c.P.ds;
}

// ---------------------------------------------------------------- 2D helpers (conflict graph)
// 2d cross product
double cross2(double ax, double ay, double bx, double by) { return ax * by - ay * bx; }

// horizontal distance from a point to a line segment
double pointSeg2(const Vec3& p, const Vec3& a, const Vec3& b) {
  const double vx = b.x() - a.x(), vy = b.y() - a.y();
  const double L2 = vx * vx + vy * vy;
  double t = L2 > 0 ? ((p.x() - a.x()) * vx + (p.y() - a.y()) * vy) / L2 : 0.0;
  t = std::clamp(t, 0.0, 1.0);
  return std::hypot(a.x() + t * vx - p.x(), a.y() + t * vy - p.y());
}

// horizontal distance between two line segments, 0 if they cross
double segSeg2(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d) {
  const double d1 = cross2(b.x() - a.x(), b.y() - a.y(), c.x() - a.x(), c.y() - a.y());
  const double d2 = cross2(b.x() - a.x(), b.y() - a.y(), d.x() - a.x(), d.y() - a.y());
  const double d3 = cross2(d.x() - c.x(), d.y() - c.y(), a.x() - c.x(), a.y() - c.y());
  const double d4 = cross2(d.x() - c.x(), d.y() - c.y(), b.x() - c.x(), b.y() - c.y());
  if (((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0))) return 0.0;
  return std::min({pointSeg2(a, c, d), pointSeg2(b, c, d), pointSeg2(c, a, b), pointSeg2(d, a, b)});
}

// one straight segment from start to goal
Path straightPath(const Vec3& S, const Vec3& G) {
  Path p{S};   // one straight 3D segment from S to G (no separate climb)
  if ((S - G).norm() > 1e-9) p.push_back(G);
  return p;
}

// straight up or down to a height, no horizontal move
Path verticalPath(const Vec3& S, double z) {
  Path p{S};
  if (std::fabs(S.z() - z) > 1e-9) p.push_back(Vec3(S.x(), S.y(), z));
  return p;
}

// ---------------------------------------------------------------- Hungarian (potentials, O(n^3))
// cheapest one-to-one assignment of drones to slots (Hungarian algorithm), returns its cost
double hungarian(const CostMatrix& a, std::vector<int>& ans) {
  const int n = static_cast<int>(a.rows());
  std::vector<double> u(n + 1, 0), v(n + 1, 0);
  std::vector<int> p(n + 1, 0), way(n + 1, 0);
  for (int i = 1; i <= n; ++i) {
    p[0] = i;
    int j0 = 0;
    std::vector<double> minv(n + 1, INF);
    std::vector<char> used(n + 1, 0);
    do {
      used[j0] = 1;
      const int i0 = p[j0];
      double delta = INF;
      int j1 = 0;
      for (int j = 1; j <= n; ++j)
        if (!used[j]) {
          const double cur = a(i0 - 1, j - 1) - u[i0] - v[j];
          if (cur < minv[j]) {
            minv[j] = cur;
            way[j] = j0;
          }
          if (minv[j] < delta) {
            delta = minv[j];
            j1 = j;
          }
        }
      for (int j = 0; j <= n; ++j) {
        if (used[j]) {
          u[p[j]] += delta;
          v[j] -= delta;
        } else {
          minv[j] -= delta;
        }
      }
      j0 = j1;
    } while (p[j0] != 0);
    do {
      const int j1 = way[j0];
      p[j0] = p[j1];
      j0 = j1;
    } while (j0);
  }
  ans.assign(n, -1);
  for (int j = 1; j <= n; ++j) ans[p[j] - 1] = j - 1;
  double cost = 0;
  for (int i = 0; i < n; ++i) cost += a(i, ans[i]);
  return cost;
}

// ---------------------------------------------------------------- Murty: k-best assignments, lazily
// gives assignments one by one from the cheapest up (Murty's method), so the planner can try the next best if one is unsafe
class MurtyEnumerator {
 public:
  struct Node {
    double cost = 0.0;
    std::vector<int> assign;
    std::vector<std::pair<int, int>> forced, forbidden;
  };

  explicit MurtyEnumerator(CostMatrix C) : C_(std::move(C)) {
    Node root;
    if (solve(root)) heap_.push_back(root);
  }

  // returns the next cheapest assignment and queues the alternatives that come from it
  bool next(std::vector<int>& assign, double& cost) {
    if (heap_.empty()) return false;
    auto cmp = [](const Node& x, const Node& y) { return x.cost > y.cost; };
    std::pop_heap(heap_.begin(), heap_.end(), cmp);
    Node best = std::move(heap_.back());
    heap_.pop_back();
    assign = best.assign;
    cost = best.cost;

    // split the rest of best's sub-problem into disjoint children
    std::vector<std::pair<int, int>> free;
    for (int i = 0; i < static_cast<int>(best.assign.size()); ++i) {
      const std::pair<int, int> pr{i, best.assign[i]};
      if (std::find(best.forced.begin(), best.forced.end(), pr) == best.forced.end()) free.push_back(pr);
    }
    std::vector<std::pair<int, int>> forced = best.forced;
    for (const auto& pr : free) {
      Node child;
      child.forced = forced;
      child.forbidden = best.forbidden;
      child.forbidden.push_back(pr);
      if (solve(child)) {
        heap_.push_back(std::move(child));
        std::push_heap(heap_.begin(), heap_.end(), cmp);
      }
      forced.push_back(pr);
    }
    return true;
  }

 private:
  // cheapest assignment under this node's forced and forbidden pairs, false if none exists
  bool solve(Node& nd) const {
    CostMatrix M = C_;
    const int n = static_cast<int>(M.rows());
    for (const auto& [i, j] : nd.forbidden) M(i, j) = BIG;
    for (const auto& [i, j] : nd.forced)
      for (int k = 0; k < n; ++k) {
        if (k != j) M(i, k) = BIG;
        if (k != i) M(k, j) = BIG;
      }
    std::vector<int> a;
    if (hungarian(M, a) >= BIG / 2) return false;
    nd.assign = a;
    nd.cost = 0;
    for (int i = 0; i < n; ++i) nd.cost += C_(i, a[i]);
    return true;
  }

  CostMatrix C_;
  std::vector<Node> heap_;   // min-heap by cost
};

// ---------------------------------------------------------------- internal plan (one path per drone per phase)
// one stage of a plan: a path per drone and the groups (waves) of drones that fly together
struct Phase {
  PhaseKind kind = PhaseKind::DIRECT;
  std::vector<Path> paths;               // one per drone
  std::vector<std::vector<int>> waves;   // drones moving together, in execution order
  int tier = 0;                          // 1 = safe in any order, 2 = precedence order
  double clearance = 0.0;                // smallest planned margin in this phase
};

// internal plan: level (1 straight, 2 layers, 3 parking, 4 refused), assignment, phases, clearance
struct Plan {
  bool ok = false;
  int level = 0;         // 1 straight, 2 layering, 3 parking, 4 refused
  int inner_level = 0;   // parking: level used for the rest
  int tier = 0;
  int layers = 0;
  int parked = -1;
  std::vector<int> assign;   // drone -> slot
  std::vector<double> layer_z;
  std::vector<Phase> phases;
  double clearance = 0.0;
  double cost = 0.0;
  int candidates = 0;
  int rank = 0;              // Murty rank of the chosen assignment
  std::string reason;
};

// smallest clearance over all phases of a plan
double planClearance(const Plan& p) {
  double c = INF;
  for (const Phase& ph : p.phases) c = std::min(c, ph.clearance);
  return c;
}

// ---------------------------------------------------------------- one phase: tiers, precedence, waves
// decides if the paths of one phase can be flown safely and in which order
// finds who must go before whom, rejects blocked or circular orders, and builds the move groups (at most W_max drones, longest first)
bool planPhase(const Cfg& c, Phase& ph) {
  const int n = static_cast<int>(ph.paths.size());
  std::vector<Sampled> S(n);
  std::vector<char> moving(n);
  for (int i = 0; i < n; ++i) {
    S[i] = sample(ph.paths[i], c.P.ds);
    moving[i] = S[i].length > 1e-6;
  }
  auto before = [&](int i) { return ph.paths[i].front(); };
  auto after = [&](int i) { return ph.paths[i].back(); };

  // Tier 2 precedence graph: K's path near J's start -> J first; near J's slot -> J later
  std::vector<std::vector<int>> succ(n);
  std::vector<int> indeg(n, 0);
  bool tier1 = true;
  for (int k = 0; k < n; ++k) {
    if (!moving[k]) continue;
    for (int j = 0; j < n; ++j) {
      if (j == k) continue;
      const double mb = pathPointMargin(c, S[k], before(j));
      const double ma = moving[j] ? pathPointMargin(c, S[k], after(j)) : mb;
      if (mb < 0 && ma < 0) return false;   // blocked both ways (or by a drone that stays put)
      if (mb < 0) {
        succ[j].push_back(k);
        ++indeg[k];
        tier1 = false;
      }
      if (ma < 0) {
        succ[k].push_back(j);
        ++indeg[j];
        tier1 = false;
      }
    }
  }
  // Tier 1 also needs every pair of moving paths apart (any timing)
  if (tier1)
    for (int k = 0; k < n && tier1; ++k)
      for (int l = k + 1; l < n && tier1; ++l)
        if (moving[k] && moving[l] && pathPathMargin(c, S[k], S[l]) < 0) tier1 = false;

  // cycle check (Kahn)
  {
    std::vector<int> deg = indeg;
    std::queue<int> q;
    for (int i = 0; i < n; ++i)
      if (deg[i] == 0) q.push(i);
    int seen = 0;
    while (!q.empty()) {
      const int v = q.front();
      q.pop();
      ++seen;
      for (int w : succ[v])
        if (--deg[w] == 0) q.push(w);
    }
    if (seen != n) return false;
  }

  // waves: ready drones, longest path first, pairwise and standing checks
  std::vector<char> done(n, 0);
  std::vector<int> deg = indeg;
  for (int i = 0; i < n; ++i)
    if (!moving[i]) done[i] = 1;   // never moves: always standing at its point
  auto standing = [&](int o) { return done[o] ? after(o) : before(o); };
  ph.waves.clear();
  int remaining = 0;
  for (int i = 0; i < n; ++i) remaining += moving[i] ? 1 : 0;
  while (remaining > 0) {
    std::vector<int> ready;
    for (int i = 0; i < n; ++i)
      if (moving[i] && !done[i] && deg[i] == 0) ready.push_back(i);
    std::stable_sort(ready.begin(), ready.end(), [&](int a, int b) { return S[a].length > S[b].length; });
    std::vector<int> wave;
    for (int d : ready) {
      if (static_cast<int>(wave.size()) >= c.P.W_max) break;
      bool ok = true;
      for (int m : wave)
        if (pathPathMargin(c, S[d], S[m]) < 0) ok = false;
      for (int o = 0; o < n && ok; ++o) {
        if (o == d || std::find(wave.begin(), wave.end(), o) != wave.end()) continue;
        if (pathPointMargin(c, S[d], standing(o)) < 0) ok = false;
      }
      if (ok) wave.push_back(d);
    }
    if (wave.empty()) return false;   // cannot happen with an acyclic precedence graph
    for (int d : wave) {
      done[d] = 1;
      --remaining;
      for (int w : succ[d]) --deg[w];
    }
    ph.waves.push_back(wave);
  }

  // planned clearance of the executed schedule
  std::fill(done.begin(), done.end(), 0);
  for (int i = 0; i < n; ++i)
    if (!moving[i]) done[i] = 1;
  double clr = INF;
  for (const auto& wave : ph.waves) {
    for (size_t a = 0; a < wave.size(); ++a) {
      const int d = wave[a];
      for (int o = 0; o < n; ++o) {
        if (o == d || std::find(wave.begin(), wave.end(), o) != wave.end()) continue;
        clr = std::min(clr, pathPointMargin(c, S[d], standing(o)));
      }
      for (size_t b = a + 1; b < wave.size(); ++b) clr = std::min(clr, pathPathMargin(c, S[d], S[wave[b]]));
    }
    for (int d : wave) done[d] = 1;
  }
  ph.tier = tier1 ? 1 : 2;
  ph.clearance = std::isfinite(clr) ? clr : 99.0;
  return ph.clearance >= 0;
}

// ---------------------------------------------------------------- assignment candidates
// one candidate assignment with its cost and rank
struct Candidate {
  std::vector<int> assign;
  double cost;
  int rank;
};

// cost of every drone-to-slot pair = squared distance
CostMatrix costMatrix(const std::vector<Vec3>& S, const std::vector<Vec3>& G) {
  const int n = static_cast<int>(S.size());
  CostMatrix C(n, n);
  for (int i = 0; i < n; ++i)
    for (int j = 0; j < n; ++j) C(i, j) = (S[i] - G[j]).squaredNorm();   // paths are single straight segments
  return C;
}

// up to K_max cheapest assignments, stopping when one costs more than (1 + alpha) times the best
std::vector<Candidate> murtyCandidates(const Cfg& c, const std::vector<Vec3>& S, const std::vector<Vec3>& G) {
  MurtyEnumerator m(costMatrix(S, G));
  std::vector<Candidate> out;
  std::vector<int> a;
  double cost;
  while (static_cast<int>(out.size()) < c.P.K_max && m.next(a, cost)) {
    if (!out.empty() && cost > (1.0 + c.P.alpha) * out.front().cost + 1e-9) break;
    out.push_back({a, cost, static_cast<int>(out.size())});
  }
  return out;
}

// which plan is preferred: lower level, then simpler order or fewer layers, then more clearance, then lower cost
// lexicographic choice: level, tier / layers, clearance, cost
bool better(const Plan& a, const Plan& b) {
  if (!b.ok) return a.ok;
  if (!a.ok) return false;
  if (a.level != b.level) return a.level < b.level;
  if (a.level == 1 && a.tier != b.tier) return a.tier < b.tier;
  if (a.level == 2 && a.layers != b.layers) return a.layers < b.layers;
  if (std::fabs(a.clearance - b.clearance) > 0.05) return a.clearance > b.clearance;
  return a.cost < b.cost;
}

// ---------------------------------------------------------------- L1
// level 1: every drone flies a straight line to its slot
Plan tryL1(const Cfg& c, const std::vector<Vec3>& S, const std::vector<Vec3>& G, const Candidate& cand) {
  Plan pl;
  pl.assign = cand.assign;
  pl.cost = cand.cost;
  pl.rank = cand.rank;
  Phase ph;
  ph.kind = PhaseKind::DIRECT;
  for (size_t i = 0; i < S.size(); ++i) ph.paths.push_back(straightPath(S[i], G[cand.assign[i]]));
  if (!planPhase(c, ph)) return pl;
  pl.ok = true;
  pl.level = 1;
  pl.tier = ph.tier;
  pl.phases.push_back(std::move(ph));
  pl.clearance = planClearance(pl);
  return pl;
}

// ---------------------------------------------------------------- L2
// level 2: drones whose paths cross use different heights (layers): climb, cross, then settle to the slot height
Plan tryL2(const Cfg& c, const std::vector<Vec3>& S, const std::vector<Vec3>& G, const Candidate& cand) {
  Plan pl;
  pl.assign = cand.assign;
  pl.cost = cand.cost;
  pl.rank = cand.rank;
  const int n = static_cast<int>(S.size());
  const double rs = c.dSafe();

  // A: conflict graph of the horizontal crossings
  std::vector<std::vector<int>> adj(n);
  for (int i = 0; i < n; ++i)
    for (int j = i + 1; j < n; ++j) {
      const Vec3 &ai = S[i], &bi = G[cand.assign[i]], &aj = S[j], &bj = G[cand.assign[j]];
      const bool conflict = segSeg2(ai, bi, aj, bj) < rs || pointSeg2(aj, ai, bi) < rs ||
                            pointSeg2(bj, ai, bi) < rs || pointSeg2(ai, aj, bj) < rs || pointSeg2(bi, aj, bj) < rs;
      if (conflict) {
        adj[i].push_back(j);
        adj[j].push_back(i);
      }
    }

  // B: greedy colouring, most conflicts first
  std::vector<int> order(n);
  std::iota(order.begin(), order.end(), 0);
  std::stable_sort(order.begin(), order.end(), [&](int a, int b) { return adj[a].size() > adj[b].size(); });
  std::vector<int> colour(n, -1);
  int ncol = 0;
  for (int v : order) {
    std::vector<char> used(n + 1, 0);
    for (int u : adj[v])
      if (colour[u] >= 0) used[colour[u]] = 1;
    int col = 0;
    while (used[col]) ++col;
    colour[v] = col;
    ncol = std::max(ncol, col + 1);
  }
  // the biggest colour class gets layer 0 (= formation height: no final height change)
  std::vector<int> count(ncol, 0);
  for (int col : colour) ++count[col];
  std::vector<int> rank(ncol);
  std::iota(rank.begin(), rank.end(), 0);
  std::stable_sort(rank.begin(), rank.end(), [&](int a, int b) { return count[a] > count[b]; });
  std::vector<int> layerOfColour(ncol);
  for (int r = 0; r < ncol; ++r) layerOfColour[rank[r]] = r;

  // C: does it fit? up first, then down
  const double step = c.layerStep();
  double dir = +1.0;
  if (c.h + (ncol - 1) * step > c.P.z_max) {
    if (c.h - (ncol - 1) * step < c.P.z_min) return pl;
    dir = -1.0;
  }
  pl.layers = ncol;
  pl.layer_z.resize(n);
  for (int i = 0; i < n; ++i) pl.layer_z[i] = c.h + dir * layerOfColour[colour[i]] * step;

  // D: three phases with barriers
  Phase climb, cross, settle;
  climb.kind = PhaseKind::CLIMB;
  cross.kind = PhaseKind::CROSS;
  settle.kind = PhaseKind::SETTLE;
  for (int i = 0; i < n; ++i) {
    const Vec3& Gi = G[cand.assign[i]];
    const double z = pl.layer_z[i];
    climb.paths.push_back(verticalPath(S[i], z));
    cross.paths.push_back(straightPath(Vec3(S[i].x(), S[i].y(), z), Vec3(Gi.x(), Gi.y(), z)));
    settle.paths.push_back(verticalPath(Vec3(Gi.x(), Gi.y(), z), Gi.z()));
  }
  for (Phase* ph : {&climb, &cross, &settle})
    if (!planPhase(c, *ph)) return pl;
  pl.ok = true;
  pl.level = 2;
  pl.phases = {climb, cross, settle};
  pl.clearance = planClearance(pl);
  return pl;
}

// tries level 1 on each candidate assignment, then level 2 if none worked
Plan planL1L2(const Cfg& c, const std::vector<Vec3>& S, const std::vector<Vec3>& G, int& ncand) {
  const std::vector<Candidate> cands = murtyCandidates(c, S, G);
  ncand = static_cast<int>(cands.size());
  Plan best;
  for (const Candidate& cand : cands) {   // L1
    Plan p = tryL1(c, S, G, cand);
    if (better(p, best)) best = p;
    if (best.ok && best.tier == 1 && best.clearance >= 0.5 * c.dSafe()) break;   // good enough
  }
  if (best.ok) return best;
  for (const Candidate& cand : cands) {   // L2
    Plan p = tryL2(c, S, G, cand);
    if (better(p, best)) best = p;
    if (best.ok && best.layers <= 2 && best.clearance >= 0.5 * c.dSafe()) break;
  }
  return best;
}

// ---------------------------------------------------------------- the whole ladder
// the whole ladder: validate, then level 1 and 2, then level 3 (one drone parks at an assigned spot in another height layer), else refused (level 4)
Plan planLadder(const Cfg& c, const std::vector<Vec3>& starts, const std::vector<Vec3>& slots,
                const std::vector<Vec3>& others) {
  const int n = static_cast<int>(starts.size());
  Plan refused;
  refused.level = 4;

  // step 0: validate
  for (int i = 0; i < n; ++i)
    for (int j = i + 1; j < n; ++j) {
      if (hdist(slots[i], slots[j]) < c.dSafe()) {
        refused.reason = "slots closer than d_pair";
        return refused;
      }
      // a start pair must be clear by at least the sampling allowance the path checks use
      if (c.margin(starts[i], starts[j]) < c.P.ds) {
        refused.reason = "two starts closer than d_safe (+ sampling buffer)";
        return refused;
      }
    }

  // L1, then L2
  int ncand = 0;
  Plan best = planL1L2(c, starts, slots, ncand);
  best.candidates = ncand;
  if (best.ok) return best;

  // L3: send one blocker to an assigned parking spot (planner.park_spots) in its own altitude layer
  // (formation height + planner.park_layer_dz), then L1 / L2 for everyone. In another layer the blocker no
  // longer blocks the horizontal paths of the others. Drones and spots are tried in order; the first that works wins.
  const double park_z = c.h + c.P.park_layer_dz;
  if (park_z < c.P.z_min || park_z > c.P.z_max) {
    refused.candidates = ncand;
    refused.reason = "no safe plan within the search limits (L1, L2; the parking layer is outside z_min .. z_max)";
    return refused;
  }
  for (int b = 0; b < n; ++b)
    for (size_t k = 0; k + 1 < c.P.park_spots.size(); k += 2) {
      const Vec3 spot(c.P.park_spots[k], c.P.park_spots[k + 1], park_z);
      // the spot must keep the spacing rules (margin >= the sampling buffer ds) to every slot, every start and every
      // drone that does not take part in the formation
      bool clear = true;
      for (int i = 0; i < n && clear; ++i)
        if (c.margin(spot, slots[i]) < c.P.ds || (i != b && c.margin(spot, starts[i]) < c.P.ds)) clear = false;
      for (const Vec3& o : others)
        if (c.margin(spot, o) < c.P.ds) clear = false;
      if (!clear) continue;
      Phase park;
      park.kind = PhaseKind::PARK;
      for (int i = 0; i < n; ++i) park.paths.push_back(i == b ? straightPath(starts[i], spot) : Path{starts[i]});
      for (const Vec3& o : others) park.paths.push_back(Path{o});   // standing: the park move must stay clear of them
      if (!planPhase(c, park)) continue;
      std::vector<Vec3> S2 = starts;
      S2[b] = spot;
      int nc2 = 0;
      Plan rest = planL1L2(c, S2, slots, nc2);
      if (!rest.ok) continue;
      rest.inner_level = rest.level;
      rest.level = 3;
      rest.parked = b;
      rest.candidates = ncand + nc2;
      rest.phases.insert(rest.phases.begin(), park);
      rest.clearance = planClearance(rest);
      return rest;
    }

  refused.candidates = ncand;
  refused.reason = "no safe plan within the search limits (L1, L2, L3)";
  return refused;
}

// level number to its name
PlanLevel toLevel(int level) {
  switch (level) {
    case 1: return PlanLevel::L1_STRAIGHT;
    case 2: return PlanLevel::L2_LAYERS;
    case 3: return PlanLevel::L3_PARKING;
    default: return PlanLevel::L4_REFUSED;
  }
}

}  // namespace

// ---------------------------------------------------------------- shapes
// target points of a circle or a line formation, rotated by theta and centred on formation.centre
FormationSlots makeShape(const std::string& name, const FormationRequest& req) {
  FormationSlots slots;
  const int n = req.num_drones;
  std::vector<std::pair<double, double>> offsets;   // formation frame, centred on the origin
  switch (name == "circle" ? 0 : (name == "line" ? 1 : 2)) {
    case 0: {
      const double r = n < 2 ? 0.0 : req.spacing / (2.0 * std::sin(PI / n));
      for (int j = 0; j < n; ++j) offsets.emplace_back(r * std::cos(2.0 * PI * j / n), r * std::sin(2.0 * PI * j / n));
      break;
    }
    case 1:
      for (int j = 0; j < n; ++j) {
        const double s = (j - (n - 1) / 2.0) * req.spacing;
        if (req.line_axis == "x_axis") offsets.emplace_back(s, 0.0);
        else if (req.line_axis == "y_axis") offsets.emplace_back(0.0, s);
        else return slots;   // no valid axis (x_axis | y_axis): shape == "" and no positions (the plan is refused)
      }
      break;
    default:
      return slots;   // unknown shape: shape == "" and no positions
  }
  slots.shape = name;
  const double ct = std::cos(req.theta), st = std::sin(req.theta);
  for (const auto& [x, y] : offsets)
    slots.positions.emplace_back(req.centre.x() + ct * x - st * y, req.centre.y() + st * x + ct * y, req.centre.z());
  return slots;
}

// ---------------------------------------------------------------- overlap of move groups
// For a later group h and a mover d of an earlier group g of the same phase: the arc length of d's path from which the rest of the path
// stays clear of every path of group h by release_margin (beyond the planner clearance). 0 = never in conflict, infinity = the end
// of d's path is still in the conflict zone (h may only start after d has arrived and settled).
static double releaseArc(const Cfg& c, const Path& d_path, const std::vector<Path>& h_paths) {
  const Sampled sd = sample(d_path, c.P.ds);
  std::vector<Sampled> sh;
  for (const Path& p : h_paths) sh.push_back(sample(p, c.P.ds));
  std::vector<double> arc(sd.pts.size(), 0.0);   // arc length of every sample point
  for (size_t i = 1; i < sd.pts.size(); ++i) arc[i] = arc[i - 1] + (sd.pts[i] - sd.pts[i - 1]).norm();
  int last_conflict = -1;
  for (size_t i = 0; i < sd.pts.size(); ++i) {
    bool conflict = false;
    for (const Sampled& h : sh) {
      for (const Vec3& q : h.pts)
        if (c.margin(sd.pts[i], q) < c.P.release_margin) {
          conflict = true;
          break;
        }
      if (conflict) break;
    }
    if (conflict) last_conflict = static_cast<int>(i);
  }
  if (last_conflict < 0) return 0.0;
  if (last_conflict + 1 >= static_cast<int>(sd.pts.size())) return INF;
  return arc[last_conflict + 1];
}

// ---------------------------------------------------------------- public planner
// entry point of the planner (runs on the background thread): builds the slots, runs the ladder, turns the result into phases and move groups for the mission
FormationPlan planFormation(const FormationRequest& request, const std::vector<Vec3>& current_positions,
                            const PlannerParams& planner, const SafetyParams& safety) {
  (void)safety;   // run-time tolerances are used by SeparationChecker, not by the planner
  const auto t0 = std::chrono::steady_clock::now();
  FormationPlan out;
  out.level = PlanLevel::L4_REFUSED;
  auto finish = [&](FormationPlan& p) -> FormationPlan {
    p.planning_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    return p;
  };

  const int n = static_cast<int>(request.participants.size());
  if (n < 1) {
    out.reason = "no drones take part";
    return finish(out);
  }
  if (static_cast<int>(current_positions.size()) != n) {
    out.reason = "current_positions and participants differ in size";
    return finish(out);
  }
  FormationRequest req = request;
  req.num_drones = n;
  out.slots = makeShape(req.shape, req);
  if (out.slots.positions.empty()) {
    out.reason = "unknown shape '" + req.shape + "' (circle | line)";
    out.slots = FormationSlots{};
    return finish(out);
  }

  const Cfg cfg{planner, req.centre.z()};
  const Plan plan = planLadder(cfg, current_positions, out.slots.positions, req.other_positions);
  out.candidates = plan.candidates;
  if (!plan.ok) {
    out.reason = plan.reason.empty() ? "refused" : plan.reason;
    return finish(out);
  }

  out.ok = true;
  out.level = toLevel(plan.level);
  out.inner_level = toLevel(plan.level == 3 ? plan.inner_level : plan.level);
  out.layers = plan.layers;
  out.parked = plan.parked >= 0 ? req.participants[plan.parked] : -1;
  out.layer_z = plan.layer_z;
  out.min_clearance = plan.clearance;
  out.assignment.drone_to_slot = plan.assign;
  out.assignment.total_cost = plan.cost;
  out.assignment.rank = plan.rank;
  out.reason = std::string("level ") + toString(out.level);
  for (const Phase& ph : plan.phases) {
    PlanPhase phase;
    phase.kind = ph.kind;
    phase.tier = ph.tier;
    phase.clearance = ph.clearance;
    for (const auto& wave : ph.waves) {
      MoveGroup group;
      for (int d : wave) {
        group.movers.push_back(req.participants[d]);
        group.paths.push_back(ph.paths[d]);
      }
      phase.groups.push_back(std::move(group));
    }
    // a group may start while the earlier ones fly: for every earlier group, the arc each of its movers must have passed
    if (planner.overlap_enabled) {
      for (size_t h = 1; h < ph.waves.size(); ++h) {
        std::vector<Path> h_paths;
        for (int d : ph.waves[h]) h_paths.push_back(ph.paths[d]);
        for (size_t g = 0; g < h; ++g)
          for (int d : ph.waves[g]) {
            const double arc = releaseArc(cfg, ph.paths[d], h_paths);
            if (arc > 0.0) phase.groups[h].releases.push_back({static_cast<int>(g), req.participants[d], arc});
          }
      }
    }
    out.phases.push_back(std::move(phase));
  }
  return finish(out);
}

// ---------------------------------------------------------------- start spread (stage SPREAD, before planFormation)

namespace {

std::string spreadMarginText(double m, double need) {
  char buf[120];
  std::snprintf(buf, sizeof(buf), "margin %.3f m, needs %.3f m", m, need);
  return buf;
}

}  // namespace

bool startsClear(const std::vector<Vec3>& p, const PlannerParams& planner, double extra) {
  for (size_t i = 0; i < p.size(); ++i)
    for (size_t j = i + 1; j < p.size(); ++j)
      if (SeparationChecker::pairMargin(p[i], p[j], planner) < planner.ds + extra) return false;
  return true;
}

SpreadResult computeStartSpread(const std::vector<Vec3>& p, const PlannerParams& planner) {
  SpreadResult r;
  const int n = static_cast<int>(p.size());
  r.targets = p;
  r.moved.assign(n, false);
  const double need = planner.ds;                       // what the planner checks
  const double slack = std::max(0.0, planner.spread_slack);
  r.closest_margin = 1e9;
  for (int i = 0; i < n; ++i)
    for (int j = i + 1; j < n; ++j) {
      const double m = SeparationChecker::pairMargin(p[i], p[j], planner);
      if (m < r.closest_margin) {
        r.closest_margin = m;
        r.closest_a = i;
        r.closest_b = j;
      }
    }
  if (n < 2 || r.closest_margin >= need) return r;   // nothing to do
  r.needed = true;

  // ---- 1. horizontal push apart (each pair to D = d_safe + ds + slack centre to centre)
  const double D = planner.drone_diameter + planner.min_gap + need + slack;
  std::vector<Vec3> t = p;
  bool converged = false;
  for (int it = 0; it < 50 && !converged; ++it) {
    converged = true;
    for (int i = 0; i < n; ++i)
      for (int j = i + 1; j < n; ++j) {
        if (SeparationChecker::pairMargin(t[i], t[j], planner) >= need + 0.5 * slack) continue;   // apart vertically or horizontally
        double dx = t[i].x() - t[j].x(), dy = t[i].y() - t[j].y();
        double d = std::hypot(dx, dy);
        if (d < 1e-6) {   // on top of each other: split along +x
          dx = 1.0;
          dy = 0.0;
          d = 1e-6;
        }
        const double ux = dx / d, uy = dy / d;
        const double push = 0.5 * (D - d);
        if (push <= 0.0) continue;
        converged = false;
        // each drone half
        t[i] = Vec3(t[i].x() + ux * push, t[i].y() + uy * push, t[i].z());
        t[j] = Vec3(t[j].x() - ux * push, t[j].y() - uy * push, t[j].z());
      }
  }
  double max_move = 0.0;
  for (int i = 0; i < n; ++i) max_move = std::max(max_move, (t[i] - p[i]).norm());
  if (converged && startsClear(t, planner, 0.5 * slack) && max_move <= planner.spread_max_move) {
    r.targets = t;
    r.max_move = max_move;
    for (int i = 0; i < n; ++i) r.moved[i] = (t[i] - p[i]).norm() > 1e-4;
    char buf[200];
    std::snprintf(buf, sizeof(buf), "horizontal push apart, largest move %.3f m", max_move);
    r.reason = buf;
    return r;
  }

  // ---- 2. fallback: one drone of every remaining too-close pair steps up (or down) out of the conflict
  const double dz = planner.dz_safe + 2.0 * planner.e_z + need + slack;
  const double zlo = planner.z_min, zhi = planner.z_max;
  t = p;
  for (int i = 0; i < n; ++i)
    for (int j = i + 1; j < n; ++j) {
      if (SeparationChecker::pairMargin(t[i], t[j], planner) >= need + 0.5 * slack) continue;
      // the drone with the larger index steps (the other keeps the formation height), up first
      bool placed = false;
      for (int who : {j, i}) {
        const int other = who == j ? i : j;
        for (double dir : {+1.0, -1.0}) {
          Vec3 c = t[who];
          c.z() = t[other].z() + dir * dz;
          if (c.z() < zlo || c.z() > zhi) continue;
          std::vector<Vec3> trial = t;
          trial[who] = c;
          bool clear = true;   // the stepped drone must be clear of everyone, not only of its partner
          for (int k = 0; k < n && clear; ++k)
            if (k != who && SeparationChecker::pairMargin(trial[who], trial[k], planner) < need + 0.5 * slack) clear = false;
          if (!clear) continue;
          t[who] = c;
          placed = true;
          break;
        }
        if (placed) break;
      }
      if (!placed) {
        r.ok = false;
        r.fail_a = i;
        r.fail_b = j;
        r.reason = "no room to push apart within spread_max_move and no free height layer (" +
                   spreadMarginText(SeparationChecker::pairMargin(p[i], p[j], planner), need) + ")";
        return r;
      }
    }
  if (!startsClear(t, planner, 0.5 * slack)) {
    r.ok = false;
    r.fail_a = r.closest_a;
    r.fail_b = r.closest_b;
    r.reason = "the vertical fallback still leaves a pair too close";
    return r;
  }
  r.vertical = true;
  r.targets = t;
  for (int i = 0; i < n; ++i) {
    r.moved[i] = (t[i] - p[i]).norm() > 1e-4;
    r.max_move = std::max(r.max_move, (t[i] - p[i]).norm());
  }
  char buf[240];
  std::snprintf(buf, sizeof(buf), "vertical fallback (horizontal push %s, needed %.3f m > spread_max_move %.3f m), step %.3f m",
                converged ? "too long" : "did not converge", max_move, planner.spread_max_move, dz);
  r.reason = buf;
  return r;
}

}  // namespace magis_swarm_control
