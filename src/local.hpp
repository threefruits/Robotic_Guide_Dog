#pragma once
#include "model.hpp"
#include <limits>
#include <memory>
#include <string>

namespace guide {
using Horizon = std::array<State, cfg::N + 1>;
struct Plan {
    Horizon q{};
    std::array<Input, cfg::N> u{};
    double cost = std::numeric_limits<double>::infinity(), dt = 0;
    int status = -1, attempted = 0, feasible = 0;
    std::string modes() const {
        std::string s;
        for (auto& a : u)
            s += a.taut ? 'T' : 'S';
        return s;
    }
    bool valid() const { return std::isfinite(cost); }
};
class Planner {
    struct Solver;
    std::array<std::unique_ptr<Solver>, 4> solvers;

  public:
    Planner();
    ~Planner();
    Plan solve(State measured, State goal, const Features&, Horizon seed, bool rigid = false);
};
double objective(const Plan&, State target);
Horizon straightSeed(State start, State goal, double offset = 0);
} // namespace guide
