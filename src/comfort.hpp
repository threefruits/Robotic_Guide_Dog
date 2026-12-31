#pragma once
#include "experiment.hpp"
#include <memory>

namespace guide::comfort {
struct Response {
    double alpha, beta;
    double velocity(double f) const { return alpha * f + beta; }
};
inline constexpr Response h1{.0105, -.0290}, h2{.0278, .0444};
Response identify(const std::vector<Vec>& forceSpeed);
bool walkingNext(bool walking, double f, double nextF);
struct Pose {
    Vec h, d;
    double yaw;
    Vec rope() const { return d - unit(yaw) * param::attachment - h; }
    double angle() const {
        auto v = rope();
        return std::atan2(v.y, v.x);
    }
};
struct Knot {
    Vec h;
    double f, angle, length, yaw;
    bool walk;
    Vec robot() const { return h + unit(angle) * length + unit(yaw) * param::attachment; }
};
using References = std::array<Vec, param::N + 1>;
struct Solution {
    std::array<Knot, param::N + 1> x{};
    double cost = 1e30;
    int feasible = 0, attempts = 0;
};
struct Command {
    Vec v;
    double w;
};
class Controller {
    struct Impl;
    std::unique_ptr<Impl> impl;

  public:
    Controller(const Features&, Response);
    ~Controller();
    Solution plan(Knot now, const References&);
    Command track(Pose now, const Solution&, int tick);
};
void gaps(Sample&, const Features&);
double pathDistance(Vec delta, double heading);
std::vector<Vec> search(Pose start, Vec goal, const Features&);
Experiment simulate(bool verbose = false, Response subject = h2);
} // namespace guide::comfort
