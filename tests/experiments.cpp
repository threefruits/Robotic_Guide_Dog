#include "comfort.hpp"
#include "door.hpp"
#include "simulation.hpp"
#include <iostream>

namespace {
using namespace guide;
void verify(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}
void guards() {
    using namespace comfort;
    using namespace comfort::param;
    verify(std::abs(pathDistance({.3, .4}, 0) - .5) < 1e-12, "Sec. III-E norm");
    verify(std::abs(pathDistance({.3, .4}, 2 * pi - 1.) - std::sqrt(1.25)) < 1e-12,
           "Sec. III-E heading distance");
    double rise = deltaF * T;
    verify(!walkingNext(false, 5, 5 + rise - .01), "premature walk");
    verify(walkingNext(false, 5, 5 + rise + .01), "missed force step");
    verify(walkingNext(false, Fth, Fth), "standing threshold equality");
    verify(walkingNext(true, Fth, Fth), "walking threshold equality");
    verify(!walkingNext(true, Fth - .01, Fth + 2), "threshold must use the current force");
    verify(!walkingNext(true, 16, 16 - rise - .01), "missed sudden release");
    verify(walkingNext(true, 16, 16 - rise + .01), "premature stop");
    auto fit = identify({{4, .12}, {12, .28}, {16, .36}});
    verify(std::abs(fit.alpha - .02) < 1e-9 && std::abs(fit.beta - .04) < 1e-9, "calibration");
    using namespace door;
    Machine gate;
    Observation s{.3, 0, 0, 0, false, false, false, false, false};
    verify(gate.update(s, 1) == Phase::Navigate, "opened before approach");
    s.poseError = .03;
    s.leverDistance = .6;
    s.yawError = .32;
    verify(gate.update(s, 1) == Phase::Navigate, "opened while misaligned");
    s.yawError = 0;
    s.leverDistance = .90;
    verify(gate.update(s, .1) == Phase::Navigate, "parked too far from lever");
    s.leverDistance = .61;
    verify(gate.update(s, .1) == Phase::Open, "missed arrival");
    auto timeout = gate;
    verify(timeout.update(s, 25.1) == Phase::Halt, "missing opening timeout");
    auto unoperated = gate;
    s.guideHeld = false;
    s.doorReleased = false;
    verify(gate.update(s, .1) == Phase::Open, "intentional guide release stopped opening");
    s.userReady = true;
    s.passageClear = true;
    s.doorReleased = true;
    verify(gate.update(s, 1.) == Phase::Open, "entered with closed panel");
    s.angle = pi / 2;
    s.freeWidth = .6;
    verify(gate.update(s, 1.) == Phase::Open, "entered narrow gap");
    s.freeWidth = 1.16;
    verify(gate.update(s, 1.) == Phase::Open, "planned before re-grasp");
    s.guideHeld = true;
    verify(unoperated.update(s, 1.) == Phase::Open, "entered without the handoff");
    s.doorReleased = false;
    verify(gate.update(s, 1.) == Phase::Open, "entered before release");
    s.doorReleased = true;
    s.userReady = false;
    verify(gate.update(s, 1.) == Phase::Open, "entered before user ready");
    s.userReady = true;
    verify(gate.update(s, .2) == Phase::Open, "no debounce");
    s.passageClear = false;
    verify(gate.update(s, .2) == Phase::Open, "ignored obstacle");
    s.passageClear = true;
    verify(gate.update(s, .1) == Phase::Open, "did not reset debounce");
    verify(gate.update(s, .15) == Phase::Open, "credited time before the guide was held");
    verify(gate.update(s, .10) == Phase::Enter, "missed opening");
    auto fail = gate;
    auto dropped = gate;
    s.guideHeld = false;
    verify(dropped.update(s, .1) == Phase::Halt, "guide dropped while entering");
    s.guideHeld = true;
    s.angle = .1;
    verify(fail.update(s, .1) == Phase::Halt, "missed reclosure");
    s.angle = pi / 2;
    s.atGoal = true;
    verify(gate.update(s, .1) == Phase::Enter, "left person outside");
    s.pairInside = true;
    verify(gate.update(s, .1) == Phase::Done, "missed joint arrival");
    Machine lost;
    s.guideHeld = false;
    verify(lost.update(s, .01) == Phase::Halt, "ignored loss of connection");
    Panel panel;
    World blank{};
    State q{{3.55, 2.15}};
    verify(std::abs(panel.sense(blank, q).ranges[0] - 2) < 1e-9, "closed door scan");
    panel.angle = pi / 2;
    verify(panel.sense(blank, q).ranges[0] == Scan::range, "open door scan");
}
void junction() {
    auto w = junctionScene();
    auto r = simulate(w, false);
    verify(r.reached && !r.actions.empty(), "failed junction");
    for (auto p : r.route)
        verify(p.length == cfg::leash, "prescribed shortened target");
    std::string sequence;
    double slackMotion = 0;
    double shortest = cfg::leash, slack = 0;
    for (auto& a : r.actions) {
        auto& p = a.plan;
        verify(p.valid() && !p.status && p.feasible, "unverified optimizer result");
        verify(p.attempted >= 1 << (cfg::N - 1), "missing mode candidates");
        char mode = p.u[0].taut ? 'T' : 'S';
        if (sequence.empty() || sequence.back() != mode) sequence += mode;
        if (mode == 'S') slack += p.dt;
        for (int i = 0; i < cfg::N; ++i) {
            auto s = p.q[i];
            for (int j = 0; j < 80; ++j) {
                s = advance(s, p.u[i], p.dt / 80);
                // Same 1 micrometre integration tolerance as the other forecasts.
                verify(clearance(s, w.truth) >= cfg::margin - 1e-6, "predicted junction collision");
            }
        }
    }
    for (const auto& f : r.frames) {
        shortest = std::min(shortest, f.q.length);
        auto& p = r.actions.at(f.step).plan;
        verify(std::min(f.robotGap, f.humanGap) >= cfg::margin, "junction clearance");
        if (!p.u[0].taut)
            slackMotion = std::max(slackMotion, (f.q.human() - p.q[0].human()).norm());
    }
    verify(sequence.find("TST") != std::string::npos && shortest < .85 && slack >= 1.,
           "expected a substantial slack turn");
    verify(slackMotion < 6e-5, "person moved during slack");
}
void passage() {
    auto e = door::simulate();
    verify(e.reached, "door goal");
    const Vec latch = e.hinge + Vec{0, e.panel};
    Vec parked;
    double park = -1, release = -1, pull = -1, letGo = -1, regrip = -1, entry = -1, last = 0;
    for (auto& s : e.frames) {
        verify(std::min(s.humanGap, s.robotGap) >= cfg::margin, "door clearance");
        verify(std::abs((s.guideTip - s.d).norm() - cfg::leash) < 1e-7, "rigid guide changed length");
        if (s.guideHeld)
            verify((s.guideTip - s.h).norm() < 1e-7, "grip discontinuity");
        else
            verify(s.mode == "Open door", "guide released during navigation");
        if (s.mode == "Open door") {
            if (park < 0) {
                parked = s.d;
                park = s.t;
                verify((s.h - latch).norm() <= door::armReach, "too far to reach the lever");
                verify((s.h - latch).norm() < (s.d - latch).norm(), "dog blocks the latch");
            }
            verify(std::abs(s.yaw - pi / 4) < 1e-7 && (s.d - parked).norm() < 1e-8,
                   "robot moved during pull");
            verify(s.command.norm() == 0 && s.omega == 0, "nonzero hold command");
            if (!s.guideHeld && release < 0) release = s.t;
            if (s.handle) {
                verify(!s.guideHeld, "guide still held during pull");
                Vec tip = e.hinge + unit(pi / 2 + s.doorAngle) * e.panel;
                verify((s.h - tip).norm() <= door::armReach, "lost lever contact");
                if (pull < 0) pull = s.t;
            }
            if (!s.handle && pull >= 0 && letGo < 0) letGo = s.t;
            if (s.guideHeld && release >= 0 && regrip < 0) regrip = s.t;
        }
        if (s.doorAngle > last) verify(s.handle && !s.guideHeld, "door moved without a pull");
        last = s.doorAngle;
        if (s.mode == "Enter room") {
            if (entry < 0) entry = s.t;
            verify(s.guideHeld && !s.handle && s.doorAngle >= 80 * pi / 180, "entered before opening");
        }
        if (entry < 0) verify(s.d.x < e.hinge.x && s.h.x < e.hinge.x, "early crossing");
    }
    verify(0 < park && park < release && release < pull && pull < letGo && letGo < regrip &&
               regrip + .24 <= entry,
           "incorrect handoff sequence");
    verify(e.frames.back().h.x > e.hinge.x && e.frames.back().mode == "Inside", "incomplete entry");
    double firstPlan = -1;
    for (auto& plan : e.plans) {
        verify(plan.feasible == 1 && plan.attempts == 1, "expected one rigid sequence");
        for (const auto& node : plan.nodes)
            verify(std::abs(node.length - cfg::leash) < 5e-5 && node.force >= cfg::threshold - 2e-5,
                   "nonrigid door forecast");
        verify(plan.t < park || plan.t >= entry, "planned while person was opening door");
        if (plan.t >= entry && firstPlan < 0) firstPlan = plan.t;
    }
    verify(std::abs(firstPlan - entry) < 1e-8, "entry did not replan at handoff");
}
void traction(bool slow) {
    using namespace comfort;
    using namespace comfort::param;
    auto subject = slow ? h1 : h2;
    auto e = comfort::simulate(false, subject);
    verify(e.reached && e.frames.back().mode == "Stand", "comfort goal");
    verify(e.route.size() > 15 && e.plans.size() * ticks + 1 == e.frames.size(),
           "missing route or commands");
    bool pause = false;
    for (size_t i = 0; i < e.frames.size(); ++i) {
        auto& f = e.frames[i];
        verify(std::min(f.robotGap, f.humanGap) >= margin, "comfort clearance");
        verify(std::abs(f.length - (f.d - unit(f.yaw) * attachment - f.h).norm()) < 1e-7, "Eq. 1");
        verify(std::abs(f.force - K * (f.length - f.restLength)) < 1e-6, "spring law");
        verify(f.force >= Fmin - .01 && f.force <= Fmax + .01, "unsafe tension");
        verify((f.h - f.estimate).norm() < .01, "UKF error");
        if (i % ticks || i == e.frames.size() - 1) continue;
        auto& g = e.frames[i + ticks];
        bool walk = f.mode == "Walk";
        verify(walkingNext(walk, f.force, g.force) == (g.mode == "Walk"), "Eq. 2");
        Vec expected = f.h + (f.d - unit(f.yaw) * attachment - f.h) *
                                 (walk * subject.velocity(f.force) * T / f.length);
        verify((expected - g.h).norm() < 1e-7, "Eq. 3");
        if (i > 0 && !walk && (g.d - f.d).norm() > .05) pause = true;
        auto& pred = e.plans[i / ticks];
        verify(pred.feasible > 0 && std::isfinite(pred.cost), "Eq. 4 optimizer");
        for (int k = 0; k < N; ++k) {
            auto& a = pred.nodes.at(k);
            auto& b = pred.nodes.at(k + 1);
            verify(walkingNext(a.mode == "Walk", a.force, b.force) == (b.mode == "Walk"),
                   "bad gait forecast");
            verify(a.force >= Fmin - .001 && a.force <= Fmax + .001 && a.length >= lmin - .001 &&
                       a.length <= lmax + .001,
                   "Eq. 4 bounds");
            Vec ea = (a.d - a.h - unit(a.yaw) * attachment) * (1. / a.length);
            Vec eb = (b.d - b.h - unit(b.yaw) * attachment) * (1. / b.length);
            verify(ea.dot(eb) >= std::cos(phiF) - .001 &&
                       ea.dot(unit(a.yaw)) >= std::cos(phiTheta) - .001,
                   "Eq. 4 angles");
        }
    }
    verify(slow || pause, "no stop and reposition at bend");
}
} // namespace
int main(int argc, char** argv) try {
    std::string test = argc > 1 ? argv[1] : "guards";
    if (test == "guards")
        guards();
    else if (test == "junction")
        junction();
    else if (test == "door")
        passage();
    else if (test == "H1" || test == "H2")
        traction(test == "H1");
    else
        throw std::invalid_argument("unknown test");
    std::cout << test << " passed\n";
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
