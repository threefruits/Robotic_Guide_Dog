#pragma once
#include "experiment.hpp"
#include <limits>

namespace guide::door {
inline constexpr double parkingYaw = pi / 4, armReach = .73, dockingRadius = .05;
enum class Phase { Navigate, Open, Enter, Done, Halt };
const char* name(Phase phase);
struct Observation {
    double poseError, yawError, angle, freeWidth;
    bool doorReleased, userReady, passageClear, pairInside, atGoal;
    bool guideHeld = true, hazard = false;
    double leverDistance = std::numeric_limits<double>::infinity();
};
// Three CANINE subskills plus terminal states. Inputs are observations,
// so tests and a real upstream detector can drive the same state machine.
class Machine {
    Phase phase = Phase::Navigate;
    double elapsed = 0, stable = 0;
    bool pulled = false, wasReady = false;

  public:
    Phase current() const { return phase; }
    Phase update(const Observation&, double dt);
};
struct Panel {
    Vec hinge{5.55, 1.55};
    double length = 1.2, angle = 0;
    Vec tip() const { return hinge + unit(pi / 2 + angle) * length; }
    double gap(Vec position) const;
    Scan sense(const World&, State) const;
    Feature envelope() const;
};
Experiment simulate(bool verbose = false);
} // namespace guide::door
