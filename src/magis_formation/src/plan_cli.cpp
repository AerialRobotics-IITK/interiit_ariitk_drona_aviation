// plan_cli: run the formation planner (formation_making/, formation_makin.md) on text input.
//
// stdin, one item per line (order free, '#' comments):
//   param <name> <value>      D e_loc e_track e_drift e_z tol_goal dz_safe h z_min z_max K_max alpha
//                             W_max ds park_spots park_radius min_gap min_level (testing: 2 = skip L1)
//   start <x> <y> <z>         one per drone, in drone order
//   slot  <x> <y> <z>         one per slot
// stdout:
//   plan <ok 0|1> <level> <inner_level> <tier> <layers> <parked> <clearance> <cost> <candidates>
//   reason <text>
//   assign <slot of drone 0> <slot of drone 1> ...
//   phase <name> <tier> <clearance>
//   wave <drone> <drone> ...            (waves of the phase above, in order)
//   path <drone> <n> x y z x y z ...    (paths of the phase above)
//   end
#include <iostream>
#include <map>
#include <sstream>
#include <string>

#include "magis_formation/formation_planner.hpp"

int main() {
    fp::Params P;
    std::map<std::string, double*> dbl = {
        {"D", &P.D},          {"e_loc", &P.e_loc},       {"e_track", &P.e_track}, {"e_drift", &P.e_drift},
        {"e_z", &P.e_z},      {"tol_goal", &P.tol_goal}, {"dz_safe", &P.dz_safe}, {"h", &P.h},
        {"z_min", &P.z_min},  {"z_max", &P.z_max},       {"alpha", &P.alpha},     {"ds", &P.ds},
        {"park_radius", &P.park_radius},                 {"min_gap", &P.min_gap}};
    std::map<std::string, int*> integer = {{"K_max", &P.K_max}, {"W_max", &P.W_max}, {"park_spots", &P.park_spots},
                                           {"min_level", &P.min_level}};   // min_level: testing only
    std::vector<fp::Vec3> starts, slots;

    std::string line;
    while (std::getline(std::cin, line)) {
        std::istringstream in(line);
        std::string kind;
        if (!(in >> kind) || kind[0] == '#') continue;
        if (kind == "param") {
            std::string name;
            double v;
            if (!(in >> name >> v)) { std::cerr << "bad param line: " << line << "\n"; return 2; }
            if (dbl.count(name)) *dbl[name] = v;
            else if (integer.count(name)) *integer[name] = static_cast<int>(v);
            else { std::cerr << "unknown param " << name << "\n"; return 2; }
        } else if (kind == "start" || kind == "slot") {
            fp::Vec3 p;
            if (!(in >> p[0] >> p[1] >> p[2])) { std::cerr << "bad point line: " << line << "\n"; return 2; }
            (kind == "start" ? starts : slots).push_back(p);
        } else {
            std::cerr << "unknown line: " << line << "\n";
            return 2;
        }
    }
    if (starts.empty() || starts.size() != slots.size()) {
        std::cerr << "need the same number (> 0) of start and slot lines\n";
        return 2;
    }

    const fp::Plan pl = fp::plan_formation(P, starts, slots);
    std::cout.precision(6);
    std::cout << "plan " << pl.ok << " " << pl.level << " " << pl.inner_level << " " << pl.tier << " " << pl.layers
              << " " << pl.parked << " " << pl.clearance << " " << pl.cost << " " << pl.candidates << "\n";
    std::cout << "reason " << (pl.reason.empty() ? "-" : pl.reason) << "\n";
    std::cout << "assign";
    for (int a : pl.assign) std::cout << " " << a;
    std::cout << "\n";
    for (const auto& ph : pl.phases) {
        std::cout << "phase " << ph.name << " " << ph.tier << " " << ph.clearance << "\n";
        for (const auto& w : ph.waves) {
            std::cout << "wave";
            for (int d : w) std::cout << " " << d;
            std::cout << "\n";
        }
        for (size_t d = 0; d < ph.paths.size(); ++d) {
            std::cout << "path " << d << " " << ph.paths[d].size();
            for (const auto& q : ph.paths[d]) std::cout << " " << q[0] << " " << q[1] << " " << q[2];
            std::cout << "\n";
        }
    }
    std::cout << "end\n";
    return 0;
}
