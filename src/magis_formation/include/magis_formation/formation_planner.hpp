// Formation planner: implements formation_makin.md
//   Hungarian + Murty k-best assignments
//   L1 one straight 3D segment per drone, start -> slot (Tier 1 any order / Tier 2 precedence order, waves)
//   L2 altitude layering (conflict graph, greedy colouring, climb / cross / settle phases)
//   L3 parking (move one blocker aside first, then L1 / L2)
//   L4 refuse
//
// Safety model (3D version of the "vertical cylinder"): two positions conflict when they are
// closer than r_h horizontally AND closer than r_v vertically. The margin of a pair is
//   margin = max(horizontal_gap - r_h, vertical_gap - r_v)      (> 0 means safe)
#pragma once

#include <array>
#include <string>
#include <vector>

namespace fp {

using Vec3 = std::array<double, 3>;
using Path = std::vector<Vec3>;  // polyline of straight segments; a single point = stays put

struct Params {
    // drone size and measured errors (Pluto-like defaults: replace with measured values)
    double D = 0.25;         // prop tip to prop tip [m]
    double e_loc = 0.03;     // camera position noise [m]
    double e_track = 0.10;   // deviation from a path while moving [m]
    double e_drift = 0.10;   // hover drift [m]
    double e_z = 0.05;       // height error [m]
    double tol_goal = 0.10;  // "arrived" radius [m]
    double dz_safe = 0.80;   // downwash-safe vertical gap (overflight test) [m]

    // planner settings
    double h = 10.0;                   // formation height
    double z_min = -12.0, z_max = 22.0;
    int K_max = 30;                    // Murty candidates
    double alpha = 0.3;                // allowed extra assignment cost
    int W_max = 4;                     // max drones moving together in one wave
    double ds = 0.10;                  // path sampling step for clearance checks [m]
    int park_spots = 12;               // parking ring
    double park_radius = 7.0;
    int min_level = 1;                 // testing only: 2 skips L1, 3 skips L1 and L2 at the top level

    // Required gap: min_gap between drone bodies (prop tip to prop tip), no extra error margins.
    // Centres must therefore be at least D + min_gap apart horizontally (unless separated vertically).
    double min_gap = 0.20;
    double d_safe() const { return D + min_gap; }  // mover vs standing drone
    double d_pair() const { return D + min_gap; }  // two moving drones
    double dz_layer() const { return dz_safe + 2 * e_z; }                           // vertical gap
    double layer_step() const { return dz_layer() + 2 * ds; }                       // + sampling margin
};

struct Phase {
    std::string name;                     // "L1", "park", "climb", "cross", "settle"
    std::vector<Path> paths;              // one per drone
    std::vector<std::vector<int>> waves;  // drones moving together, in execution order
    int tier = 0;                         // 1 = safe in any order, 2 = precedence order
    double clearance = 0;                 // smallest planned margin in this phase [m]
};

struct Plan {
    bool ok = false;
    int level = 0;                // 1 straight, 2 layering, 3 parking, 4 refused
    int inner_level = 0;          // parking: level used for the rest after parking
    int tier = 0;                 // L1: 1 or 2
    int layers = 0;               // L2: number of altitude layers
    int parked = -1;              // L3: drone moved to a parking spot first
    std::vector<int> assign;      // drone -> slot
    std::vector<double> layer_z;  // L2: transit height per drone
    std::vector<Phase> phases;
    double clearance = 0;         // smallest planned margin over all phases [m]
    double cost = 0;              // sum of squared 3D distances [m^2]
    int candidates = 0;           // Murty candidates generated
    std::string reason;           // why it refused
};

// Hungarian algorithm (minimum-cost perfect assignment). Returns the cost; assign[i] = column of row i.
double hungarian(const std::vector<std::vector<double>>& C, std::vector<int>& assign);

// Murty's k-best: assignments in increasing cost, generated lazily.
class Murty {
public:
    explicit Murty(std::vector<std::vector<double>> C);
    bool next(std::vector<int>& assign, double& cost);

private:
    struct Node {
        double cost = 0;
        std::vector<int> assign;
        std::vector<std::pair<int, int>> forced, forbidden;
    };
    bool solve(Node& nd) const;
    std::vector<std::vector<double>> C_;
    std::vector<Node> heap_;  // min-heap by cost
};

double margin(const Vec3& a, const Vec3& b, double rh, double rv);
double path_length(const Path& p);
Vec3 point_at(const Path& p, double s);

// Plans one phase: every drone follows its path (single point = stays put).
bool plan_phase(const Params& P, Phase& ph);

Plan plan_formation(const Params& P, const std::vector<Vec3>& starts, const std::vector<Vec3>& slots);

}  // namespace fp
