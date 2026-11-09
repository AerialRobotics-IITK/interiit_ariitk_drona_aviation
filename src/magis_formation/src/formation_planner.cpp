#include "magis_formation/formation_planner.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <numeric>
#include <queue>

namespace fp {
namespace {

constexpr double INF = std::numeric_limits<double>::infinity();
constexpr double BIG = 1e7;  // cost of a forbidden (drone, slot) pair in Murty sub-problems

double hdist(const Vec3& a, const Vec3& b) { return std::hypot(a[0] - b[0], a[1] - b[1]); }
double dist3(const Vec3& a, const Vec3& b) {
    return std::sqrt((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) + (a[2] - b[2]) * (a[2] - b[2]));
}

// ---------------------------------------------------------------- sampled paths
struct Sampled {
    std::vector<Vec3> pts;
    Vec3 lo{INF, INF, INF}, hi{-INF, -INF, -INF};
    double length = 0;
};

Sampled sample(const Path& p, double ds) {
    Sampled s;
    for (size_t k = 0; k + 1 < p.size(); ++k) {
        const double L = dist3(p[k], p[k + 1]);
        const int n = std::max(1, static_cast<int>(std::ceil(L / ds)));
        for (int q = 0; q < n; ++q) {
            const double t = static_cast<double>(q) / n;
            s.pts.push_back({p[k][0] + t * (p[k + 1][0] - p[k][0]), p[k][1] + t * (p[k + 1][1] - p[k][1]),
                             p[k][2] + t * (p[k + 1][2] - p[k][2])});
        }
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

// Lower bound of the margin between anything in two bounding boxes.
double box_margin(const Sampled& A, const Sampled& B, double rh, double rv) {
    const double gx = std::max({0.0, A.lo[0] - B.hi[0], B.lo[0] - A.hi[0]});
    const double gy = std::max({0.0, A.lo[1] - B.hi[1], B.lo[1] - A.hi[1]});
    const double gz = std::max({0.0, A.lo[2] - B.hi[2], B.lo[2] - A.hi[2]});
    return std::max(std::hypot(gx, gy) - rh, gz - rv);
}

// Smallest margin between a path and a standing point. The margin is 1-Lipschitz along the path,
// so subtracting ds/2 makes the sampled value a guaranteed lower bound.
double path_point_margin(const Sampled& A, const Vec3& q, double rh, double rv, double ds) {
    double m = INF;
    for (const Vec3& p : A.pts) m = std::min(m, margin(p, q, rh, rv));
    return m - 0.5 * ds;
}

// Smallest margin between two paths (any timing).
double path_path_margin(const Sampled& A, const Sampled& B, double rh, double rv, double ds) {
    const double bm = box_margin(A, B, rh, rv);
    if (bm > 1.0) return bm;  // far apart: the box gap is already a safe lower bound
    double m = INF;
    for (const Vec3& p : A.pts)
        for (const Vec3& q : B.pts) m = std::min(m, margin(p, q, rh, rv));
    return m - ds;
}

// ---------------------------------------------------------------- 2D helpers (conflict graph)
double cross2(double ax, double ay, double bx, double by) { return ax * by - ay * bx; }

double point_seg2(const Vec3& p, const Vec3& a, const Vec3& b) {
    const double vx = b[0] - a[0], vy = b[1] - a[1];
    const double L2 = vx * vx + vy * vy;
    double t = L2 > 0 ? ((p[0] - a[0]) * vx + (p[1] - a[1]) * vy) / L2 : 0.0;
    t = std::clamp(t, 0.0, 1.0);
    return std::hypot(a[0] + t * vx - p[0], a[1] + t * vy - p[1]);
}

double seg_seg2(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d) {
    const double d1 = cross2(b[0] - a[0], b[1] - a[1], c[0] - a[0], c[1] - a[1]);
    const double d2 = cross2(b[0] - a[0], b[1] - a[1], d[0] - a[0], d[1] - a[1]);
    const double d3 = cross2(d[0] - c[0], d[1] - c[1], a[0] - c[0], a[1] - c[1]);
    const double d4 = cross2(d[0] - c[0], d[1] - c[1], b[0] - c[0], b[1] - c[1]);
    if (((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0))) return 0.0;
    return std::min({point_seg2(a, c, d), point_seg2(b, c, d), point_seg2(c, a, b), point_seg2(d, a, b)});
}

Path straight_path(const Vec3& S, const Vec3& G) {
    // one straight 3D segment from S to G (no separate climb)
    Path p{S};
    if (dist3(S, G) > 1e-9) p.push_back(G);
    return p;
}

Path vertical_path(const Vec3& S, double z) {
    Path p{S};
    if (std::fabs(S[2] - z) > 1e-9) p.push_back({S[0], S[1], z});
    return p;
}

std::vector<std::vector<double>> cost_matrix(const std::vector<Vec3>& S, const std::vector<Vec3>& G) {
    const size_t n = S.size();
    std::vector<std::vector<double>> C(n, std::vector<double>(n));
    for (size_t i = 0; i < n; ++i)
        for (size_t j = 0; j < n; ++j) {
            const double dx = S[i][0] - G[j][0], dy = S[i][1] - G[j][1], dz = S[i][2] - G[j][2];
            C[i][j] = dx * dx + dy * dy + dz * dz;  // squared 3D distance: paths are single straight segments
        }
    return C;
}

struct Candidate {
    std::vector<int> assign;
    double cost;
};

std::vector<Candidate> murty_candidates(const Params& P, const std::vector<Vec3>& S, const std::vector<Vec3>& G) {
    Murty m(cost_matrix(S, G));
    std::vector<Candidate> out;
    std::vector<int> a;
    double c;
    while (static_cast<int>(out.size()) < P.K_max && m.next(a, c)) {
        if (!out.empty() && c > (1.0 + P.alpha) * out.front().cost + 1e-9) break;
        out.push_back({a, c});
    }
    return out;
}

double plan_clearance(const Plan& p) {
    double c = INF;
    for (const Phase& ph : p.phases) c = std::min(c, ph.clearance);
    return c;
}

// lexicographic choice (section 10)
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
Plan try_L1(const Params& P, const std::vector<Vec3>& S, const std::vector<Vec3>& G, const Candidate& cand) {
    Plan pl;
    pl.assign = cand.assign;
    pl.cost = cand.cost;
    Phase ph;
    ph.name = "L1";
    for (size_t i = 0; i < S.size(); ++i) ph.paths.push_back(straight_path(S[i], G[cand.assign[i]]));
    if (!plan_phase(P, ph)) return pl;
    pl.ok = true;
    pl.level = 1;
    pl.tier = ph.tier;
    pl.phases.push_back(std::move(ph));
    pl.clearance = plan_clearance(pl);
    return pl;
}

// ---------------------------------------------------------------- L2
Plan try_L2(const Params& P, const std::vector<Vec3>& S, const std::vector<Vec3>& G, const Candidate& cand) {
    Plan pl;
    pl.assign = cand.assign;
    pl.cost = cand.cost;
    const int n = static_cast<int>(S.size());
    const double rs = P.d_safe(), rp = P.d_pair();

    // Step A: conflict graph of the horizontal crossings
    std::vector<std::vector<int>> adj(n);
    for (int i = 0; i < n; ++i)
        for (int j = i + 1; j < n; ++j) {
            const Vec3 &ai = S[i], &bi = G[cand.assign[i]], &aj = S[j], &bj = G[cand.assign[j]];
            const bool conflict = seg_seg2(ai, bi, aj, bj) < rp || point_seg2(aj, ai, bi) < rs ||
                                  point_seg2(bj, ai, bi) < rs || point_seg2(ai, aj, bj) < rs ||
                                  point_seg2(bi, aj, bj) < rs;
            if (conflict) {
                adj[i].push_back(j);
                adj[j].push_back(i);
            }
        }

    // Step B: greedy colouring, most conflicts first
    std::vector<int> order(n);
    std::iota(order.begin(), order.end(), 0);
    std::stable_sort(order.begin(), order.end(), [&](int a, int b) { return adj[a].size() > adj[b].size(); });
    std::vector<int> colour(n, -1);
    int ncol = 0;
    for (int v : order) {
        std::vector<char> used(n + 1, 0);
        for (int u : adj[v])
            if (colour[u] >= 0) used[colour[u]] = 1;
        int c = 0;
        while (used[c]) ++c;
        colour[v] = c;
        ncol = std::max(ncol, c + 1);
    }
    // biggest colour class gets layer 0 (= formation height: no final height change)
    std::vector<int> count(ncol, 0);
    for (int c : colour) ++count[c];
    std::vector<int> rank(ncol);
    std::iota(rank.begin(), rank.end(), 0);
    std::stable_sort(rank.begin(), rank.end(), [&](int a, int b) { return count[a] > count[b]; });
    std::vector<int> layer_of_colour(ncol);
    for (int r = 0; r < ncol; ++r) layer_of_colour[rank[r]] = r;

    // Step C: does it fit? up first, then down
    const double step = P.layer_step();
    double dir = +1.0;
    if (P.h + (ncol - 1) * step > P.z_max) {
        if (P.h - (ncol - 1) * step < P.z_min) return pl;
        dir = -1.0;
    }
    pl.layers = ncol;
    pl.layer_z.resize(n);
    for (int i = 0; i < n; ++i) pl.layer_z[i] = P.h + dir * layer_of_colour[colour[i]] * step;

    // Step D: three phases with barriers
    Phase climb{"climb", {}, {}, 0, 0}, cross{"cross", {}, {}, 0, 0}, settle{"settle", {}, {}, 0, 0};
    for (int i = 0; i < n; ++i) {
        const Vec3& Gi = G[cand.assign[i]];
        const double z = pl.layer_z[i];
        climb.paths.push_back(vertical_path(S[i], z));
        cross.paths.push_back(straight_path({S[i][0], S[i][1], z}, {Gi[0], Gi[1], z}));
        settle.paths.push_back(vertical_path({Gi[0], Gi[1], z}, Gi[2]));
    }
    for (Phase* ph : {&climb, &cross, &settle})
        if (!plan_phase(P, *ph)) return pl;
    pl.ok = true;
    pl.level = 2;
    pl.phases = {climb, cross, settle};
    pl.clearance = plan_clearance(pl);
    return pl;
}

Plan plan_L1_L2(const Params& P, const std::vector<Vec3>& S, const std::vector<Vec3>& G, int& ncand) {
    const std::vector<Candidate> cands = murty_candidates(P, S, G);
    ncand = static_cast<int>(cands.size());
    Plan best;
    for (const Candidate& c : cands) {  // L1
        if (P.min_level > 1) break;
        Plan p = try_L1(P, S, G, c);
        if (better(p, best)) best = p;
        if (best.ok && best.tier == 1 && best.clearance >= 0.5 * P.d_safe()) break;  // good enough
    }
    if (best.ok) return best;
    for (const Candidate& c : cands) {  // L2
        if (P.min_level > 2) break;
        Plan p = try_L2(P, S, G, c);
        if (better(p, best)) best = p;
        if (best.ok && best.layers <= 2 && best.clearance >= 0.5 * P.d_safe()) break;
    }
    return best;
}

}  // namespace

// ---------------------------------------------------------------- public helpers
double margin(const Vec3& a, const Vec3& b, double rh, double rv) {
    return std::max(hdist(a, b) - rh, std::fabs(a[2] - b[2]) - rv);
}

double path_length(const Path& p) {
    double L = 0;
    for (size_t k = 0; k + 1 < p.size(); ++k) L += dist3(p[k], p[k + 1]);
    return L;
}

Vec3 point_at(const Path& p, double s) {
    for (size_t k = 0; k + 1 < p.size(); ++k) {
        const double L = dist3(p[k], p[k + 1]);
        if (s <= L || k + 2 == p.size()) {
            const double t = L > 0 ? std::clamp(s / L, 0.0, 1.0) : 1.0;
            return {p[k][0] + t * (p[k + 1][0] - p[k][0]), p[k][1] + t * (p[k + 1][1] - p[k][1]),
                    p[k][2] + t * (p[k + 1][2] - p[k][2])};
        }
        s -= L;
    }
    return p.back();
}

// ---------------------------------------------------------------- Hungarian (potentials, O(n^3))
double hungarian(const std::vector<std::vector<double>>& a, std::vector<int>& ans) {
    const int n = static_cast<int>(a.size());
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
                    const double cur = a[i0 - 1][j - 1] - u[i0] - v[j];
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
    for (int i = 0; i < n; ++i) cost += a[i][ans[i]];
    return cost;
}

// ---------------------------------------------------------------- Murty
Murty::Murty(std::vector<std::vector<double>> C) : C_(std::move(C)) {
    Node root;
    if (solve(root)) heap_.push_back(root);
}

bool Murty::solve(Node& nd) const {
    std::vector<std::vector<double>> M = C_;
    const int n = static_cast<int>(M.size());
    for (auto [i, j] : nd.forbidden) M[i][j] = BIG;
    for (auto [i, j] : nd.forced)
        for (int k = 0; k < n; ++k) {
            if (k != j) M[i][k] = BIG;
            if (k != i) M[k][j] = BIG;
        }
    std::vector<int> a;
    if (hungarian(M, a) >= BIG / 2) return false;
    nd.assign = a;
    nd.cost = 0;
    for (int i = 0; i < n; ++i) nd.cost += C_[i][a[i]];
    return true;
}

bool Murty::next(std::vector<int>& assign, double& cost) {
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

// ---------------------------------------------------------------- one phase: tiers, precedence, waves
bool plan_phase(const Params& P, Phase& ph) {
    const int n = static_cast<int>(ph.paths.size());
    const double rs = P.d_safe(), rp = P.d_pair(), rv = P.dz_layer(), ds = P.ds;
    std::vector<Sampled> S(n);
    std::vector<char> moving(n);
    for (int i = 0; i < n; ++i) {
        S[i] = sample(ph.paths[i], ds);
        moving[i] = S[i].length > 1e-6;
    }
    auto before = [&](int i) { return ph.paths[i].front(); };
    auto after = [&](int i) { return ph.paths[i].back(); };

    // Tier 2 precedence graph (section 8.4): K's path near J's start -> J first; near J's slot -> J later
    std::vector<std::vector<int>> succ(n);
    std::vector<int> indeg(n, 0);
    bool tier1 = true;
    for (int k = 0; k < n; ++k) {
        if (!moving[k]) continue;
        for (int j = 0; j < n; ++j) {
            if (j == k) continue;
            const double mb = path_point_margin(S[k], before(j), rs, rv, ds);
            const double ma = moving[j] ? path_point_margin(S[k], after(j), rs, rv, ds) : mb;
            if (mb < 0 && ma < 0) return false;  // blocked both ways (or by a drone that stays put)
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
                if (moving[k] && moving[l] && path_path_margin(S[k], S[l], rp, rv, ds) < 0) tier1 = false;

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

    // waves (section 11): ready drones, longest path first, pairwise and standing checks
    std::vector<char> done(n, 0);
    std::vector<int> deg = indeg;
    for (int i = 0; i < n; ++i)
        if (!moving[i]) done[i] = 1;  // never moves: always standing at its point
    auto standing_pos = [&](int o) { return done[o] ? after(o) : before(o); };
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
            if (static_cast<int>(wave.size()) >= P.W_max) break;
            bool ok = true;
            for (int m : wave)
                if (path_path_margin(S[d], S[m], rp, rv, ds) < 0) ok = false;
            for (int o = 0; o < n && ok; ++o) {
                if (o == d || std::find(wave.begin(), wave.end(), o) != wave.end()) continue;
                if (path_point_margin(S[d], standing_pos(o), rs, rv, ds) < 0) ok = false;
            }
            if (ok) wave.push_back(d);
        }
        if (wave.empty()) return false;  // cannot happen with an acyclic precedence graph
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
                clr = std::min(clr, path_point_margin(S[d], standing_pos(o), rs, rv, ds));
            }
            for (size_t b = a + 1; b < wave.size(); ++b)
                clr = std::min(clr, path_path_margin(S[d], S[wave[b]], rp, rv, ds));
        }
        for (int d : wave) done[d] = 1;
    }
    ph.tier = tier1 ? 1 : 2;
    ph.clearance = std::isfinite(clr) ? clr : 99.0;
    return ph.clearance >= 0;
}

// ---------------------------------------------------------------- the whole ladder
Plan plan_formation(const Params& P, const std::vector<Vec3>& starts, const std::vector<Vec3>& slots) {
    const int n = static_cast<int>(starts.size());
    Plan refused;
    refused.level = 4;

    // step 0: validate
    for (int i = 0; i < n; ++i)
        for (int j = i + 1; j < n; ++j) {
            if (hdist(slots[i], slots[j]) < P.d_pair()) {
                refused.reason = "slots closer than d_pair";
                return refused;
            }
            // a start pair must be clear by at least the sampling allowance the path checks use
            if (margin(starts[i], starts[j], P.d_safe(), P.dz_layer()) < P.ds) {
                refused.reason = "two starts closer than d_safe (+ sampling buffer)";
                return refused;
            }
        }

    // L1, then L2
    int ncand = 0;
    Plan best = plan_L1_L2(P, starts, slots, ncand);
    best.candidates = ncand;
    if (best.ok) return best;

    // L3: park one blocker on a ring outside the formation, then L1 / L2 for everyone
    for (int b = 0; b < n; ++b)
        for (int s = 0; s < P.park_spots; ++s) {
            const double ang = 2 * 3.14159265358979323846 * s / P.park_spots;
            const Vec3 spot{P.park_radius * std::cos(ang), P.park_radius * std::sin(ang), P.h};
            bool clear = true;
            for (int i = 0; i < n && clear; ++i)
                if (margin(spot, slots[i], P.d_safe(), P.dz_layer()) < 0 ||
                    (i != b && margin(spot, starts[i], P.d_safe(), P.dz_layer()) < 0))
                    clear = false;
            if (!clear) continue;
            Phase park;
            park.name = "park";
            for (int i = 0; i < n; ++i) park.paths.push_back(i == b ? straight_path(starts[i], spot) : Path{starts[i]});
            if (!plan_phase(P, park)) continue;
            std::vector<Vec3> S2 = starts;
            S2[b] = spot;
            int nc2 = 0;
            Params Pin = P;
            Pin.min_level = 1;  // after parking, the normal ladder applies again
            Plan rest = plan_L1_L2(Pin, S2, slots, nc2);
            if (!rest.ok) continue;
            rest.inner_level = rest.level;
            rest.level = 3;
            rest.parked = b;
            rest.candidates = ncand + nc2;
            rest.phases.insert(rest.phases.begin(), park);
            rest.clearance = plan_clearance(rest);
            return rest;
        }

    refused.candidates = ncand;
    refused.reason = "no safe plan within the search limits (L1, L2, L3)";
    return refused;
}

}  // namespace fp
