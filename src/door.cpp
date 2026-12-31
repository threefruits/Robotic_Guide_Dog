#include "door.hpp"
#include "local.hpp"
#include <iostream>
#include <sstream>

namespace guide::door {
const char* name(Phase s) {
    switch (s) {
    case Phase::Navigate:
        return "Navigate to door";
    case Phase::Open:
        return "Open door";
    case Phase::Enter:
        return "Enter room";
    case Phase::Done:
        return "Inside";
    case Phase::Halt:
        return "Stopped";
    }
    throw std::logic_error("Unknown phase");
}
Phase Machine::update(const Observation& o, double dt) {
    if (phase == Phase::Done || phase == Phase::Halt) return phase;
    if ((!o.guideHeld && phase != Phase::Open) || o.hazard || !(dt >= 0) || !std::isfinite(dt))
        return phase = Phase::Halt;
    elapsed += dt;
    if (phase != Phase::Navigate && elapsed > 25.) return phase = Phase::Halt;
    bool open = o.angle >= 80 * pi / 180 && o.freeWidth >= .80 && o.passageClear;
    if (phase == Phase::Navigate) {
        if (o.poseError <= dockingRadius && std::abs(o.yawError) <= 1e-7 &&
            o.leverDistance <= armReach) {
            elapsed = 0;
            phase = Phase::Open;
        }
    } else if (phase == Phase::Open) {
        // The guide is allowed to be unattended only while parked. A
        // clear scan alone must not start the entry plan.
        if (!o.guideHeld && !o.doorReleased) pulled = true;
        bool ready = pulled && open && o.doorReleased && o.guideHeld && o.userReady;
        // Count only complete intervals with readiness at both ends.
        stable = ready && wasReady ? stable + dt : 0;
        wasReady = ready;
        if (stable >= .24) {
            phase = Phase::Enter;
            elapsed = 0;
        }
    } else {
        if (!o.pairInside && (!open || !o.doorReleased || !o.userReady)) return phase = Phase::Halt;
        if (o.pairInside && o.atGoal) phase = Phase::Done;
    }
    return phase;
}
namespace {
constexpr double thickness = .02;
double cross(Vec a, Vec b) {
    return a.x * b.y - a.y * b.x;
}
} // namespace
double Panel::gap(Vec p) const {
    Vec v = tip() - hinge;
    return (p - hinge - v * std::clamp((p - hinge).dot(v) / v.dot(v), 0., 1.)).norm() - thickness;
}
Feature Panel::envelope() const {
    Vec v = tip() - hinge;
    return {hinge + v * .5, {.5 * std::abs(v.x) + thickness, .5 * std::abs(v.y) + thickness}, 0};
}
Scan Panel::sense(const World& scene, State q) const {
    auto result = scan(scene, q.r, q.theta);
    Vec v = tip() - hinge;
    // Each beam is occluded by the current panel, including during rotation.
    for (int i = 0; i < Scan::beams; ++i) {
        auto d = unit(q.theta + 2 * pi * i / Scan::beams);
        double det = cross(d, v);
        if (std::abs(det) < 1e-10) continue;
        double t = cross(hinge - q.r, v) / det, u = cross(hinge - q.r, d) / det;
        if (t >= 0 && u >= 0 && u <= 1) result.ranges[i] = std::min(result.ranges[i], t);
    }
    return result;
}
namespace {
bool passable(const Scan& lidar, Vec center) {
    for (double dy : {-.22, 0., .22}) {
        Vec d = center + Vec{0, dy} - lidar.origin;
        double a = wrap(std::atan2(d.y, d.x) - lidar.yaw);
        int i = (int(std::round(a * Scan::beams / (2 * pi))) + Scan::beams) % Scan::beams;
        if (lidar.ranges[i] + .035 < d.norm()) return false;
    }
    return true;
}
World room() {
    World w{9., 4.95, {{4.50, 1.50}, 1.08}, {{8.05, 2.15}}, {}, false};
    w.truth = {{{4.5, 0}, {4.5, 0}},       {{4.5, 4.95}, {4.5, 0}},     {{0, 2.475}, {0, 2.475}},
               {{9, 2.475}, {0, 2.475}},   {{5.61, .775}, {.06, .775}}, {{5.61, 3.85}, {.06, 1.10}},
               {{2.45, 1.64}, {.51, .68}}, {{7.10, 3.91}, {.32, .60}}};
    return w;
}
// A simulated person is independent of the base after releasing the guide.
// q.human() is always the tip of the rigid guide. It coincides with the
// person only while the grip is closed.
struct Operator {
    enum class Action { ReleaseGuide, Reach, Pull, ReleaseLever, Return, Ready };
    Action action = Action::ReleaseGuide;
    Vec h{};
    double elapsed = 0;
    bool holdingGuide() const { return action == Action::ReleaseGuide || action == Action::Ready; }
    bool holdingLever() const { return action == Action::Pull || action == Action::ReleaseLever; }
    void change(Action next) {
        action = next;
        elapsed = 0;
    }
    bool walkTo(Vec to, double dt) {
        Vec v = to - h;
        const double step = .62 * dt;
        if (v.norm() <= step) {
            h = to;
            return true;
        }
        h = h + v * (step / v.norm());
        return false;
    }
    Vec pullPose(const Panel& door) const {
        // Stay outside the sweep, shifting from the latch side to the
        // far side of the leaf while the hand stays within reach.
        double a = door.angle;
        return door.tip() + unit(pi / 2 + a) * .38 + unit(pi + a) * (.50 * std::cos(2 * a));
    }
    void step(Panel& panel, State& q, double dt) {
        elapsed += dt;
        // Model a passive, self-centering guide joint on the stopped base.
        if (!holdingGuide()) q.phi += std::clamp(-q.phi, -dt, dt);
        switch (action) {
        case Action::ReleaseGuide:
            if (elapsed >= .35) change(Action::Reach);
            break;
        case Action::Reach:
            if (walkTo(pullPose(panel), dt)) change(Action::Pull);
            break;
        case Action::Pull: {
            double progress = std::min(elapsed / 4., 1.);
            panel.angle = (pi / 4) * (1 - std::cos(pi * progress));
            h = pullPose(panel);
            if (progress >= 1.) change(Action::ReleaseLever);
            break;
        }
        case Action::ReleaseLever:
            if (elapsed >= .25) change(Action::Return);
            break;
        case Action::Return:
            if (walkTo(q.human(), dt)) change(Action::Ready);
            break;
        case Action::Ready:
            break;
        }
    }
};
} // namespace
Experiment simulate(bool verbose) {
    Experiment e;
    Panel panel;
    Machine fsm;
    e.world = room();
    e.hinge = panel.hinge;
    e.panel = panel.length;
    e.name = "door";
    e.goal = e.world.goal.r;
    auto& w = e.world;
    State q = w.start;
    const Vec latch = panel.tip();
    const Vec center = panel.hinge + Vec{0, panel.length / 2};
    // Lead along the wall to place the human at the latch. Base yaw and
    // guide bearing are independent. Face the wall at 45 degrees.
    const State approach{latch + Vec{-.36, .18}, pi / 2, 0};
    const State dock{latch + Vec{-.65, cfg::leash}, parkingYaw, -.88};
    const State staging{center + Vec{-.435, 0}, -.35, .54};
    bool atWall = false;
    e.route = {q.r, approach.r, dock.r};
    Planner planner;
    Operator person;
    double t = 0, nextScan = 0, minLink = 100, parkedAt = 0, planningAt = 0, reachAtStop = 0,
           headingAtStop = 0;
    State parked{};
    auto record = [&](double dt, Input u) {
        t += dt;
        auto scan = panel.sense(w, q);
        if (t >= nextScan - 1e-6) {
            e.scans.push_back(scan);
            e.scanTimes.push_back(t);
            nextScan += .1;
        }
        Sample s{};
        s.d = q.r;
        s.guideTip = q.human();
        s.guideHeld = person.holdingGuide();
        s.h = s.guideHeld ? s.guideTip : person.h;
        s.yaw = q.theta;
        s.length = q.length;
        s.t = t;
        s.command = u.v;
        s.omega = u.w;
        s.force = u.force;
        s.doorAngle = panel.angle;
        s.handle = person.holdingLever();
        auto gap = [&](Vec p) {
            double g = panel.gap(p);
            for (auto& o : w.truth)
                g = std::min(g, o.distance(p));
            return g;
        };
        s.humanGap = gap(s.h) - cfg::human_radius;
        s.robotGap = gap(s.d) - cfg::robot_radius;
        for (int i = 0; i <= 55; ++i)
            minLink = std::min(minLink, gap(s.guideTip + (s.d - s.guideTip) * (i / 55.)));
        if (s.handle && (s.h - panel.tip()).norm() > armReach) throw std::runtime_error("Lost handle");
        bool safe = std::min(s.humanGap, s.robotGap) >= cfg::margin && minLink >= cfg::margin &&
                    (s.d - s.h).norm() >= cfg::robot_radius + cfg::human_radius + cfg::margin;
        bool inside =
            std::min(s.h.x - cfg::human_radius, s.d.x - cfg::robot_radius) > panel.hinge.x + .12;
        Observation o{(q.r - dock.r).norm(),
                      wrap(q.theta - dock.theta),
                      panel.angle,
                      panel.length * (1 - std::cos(panel.angle)) - 2 * thickness,
                      !s.handle,
                      person.action == Operator::Action::Ready,
                      passable(scan, center),
                      inside,
                      (s.d - e.goal).norm() < .085 && (s.h - w.goal.human()).norm() < .15 &&
                          std::abs(wrap(s.yaw - w.goal.theta)) < .20,
                      s.guideHeld,
                      !safe,
                      (s.h - panel.tip()).norm()};
        auto prev = fsm.current();
        auto phase = fsm.update(o, dt);
        s.mode = name(phase);
        if (phase != prev && verbose)
            std::cout << "phase " << s.t << " " << s.mode << " gap " << s.robotGap << " " << s.humanGap
                      << std::endl;
        if (phase == Phase::Open && prev != phase) {
            parked = q;
            parkedAt = t;
            headingAtStop = q.theta;
            reachAtStop = o.leverDistance;
            person.h = s.h;
        }
        if (phase == Phase::Open) {
            if ((q.r - parked.r).norm() > 1e-9 || std::abs(q.theta - parked.theta) > 1e-9)
                throw std::runtime_error("Base moved during handoff");
            s.command = {};
            s.omega = 0;
            s.force = 0;
        }
        if (phase == Phase::Enter && prev != phase) {
            planningAt = t;
            e.route.insert(e.route.end(), {q.r, staging.r, center, e.goal});
        }
        e.frames.push_back(s);
    };
    record(0, {});
    for (int i = 0; i < 1300 && fsm.current() != Phase::Done && fsm.current() != Phase::Halt; ++i) {
        auto stage = fsm.current();
        if (stage == Phase::Open) {
            constexpr double dt = .025;
            person.step(panel, q, dt);
            record(dt, {});
            continue;
        }
        // Only the two robot-led legs request MPC plans. At the dock
        // trim residual yaw in place, preserving the world guide bearing.
        if (stage == Phase::Navigate && (q.r - dock.r).norm() <= dockingRadius &&
            (q.human() - latch).norm() <= armReach) {
            constexpr double dt = .025;
            double w = std::clamp(wrap(dock.theta - q.theta) / (cfg::alpha[2] * dt),
                                  -cfg::control_limit[2], cfg::control_limit[2]);
            Input turn{{}, w, cfg::threshold, true};
            q = advance(q, turn, dt);
            record(dt, turn);
            continue;
        }
        if ((q.r - approach.r).norm() < .08) atWall = true;
        State goal = stage == Phase::Navigate ? (atWall ? dock : approach)
                                              : (q.r.y > center.y + .25 ? staging : w.goal);
        Features map = w.truth;
        map.push_back(panel.envelope());
        Horizon seed = straightSeed(q, goal);
        auto plan = planner.solve(q, goal, map, seed, true);
        if (verbose)
            std::cout << t << " " << q.r.x << " " << q.r.y << " " << q.theta << " " << q.phi << " -> "
                      << plan.cost << std::endl;
        if (!plan.valid()) throw std::runtime_error("No rigid-link plan at door");
        Prediction pred{t, plan.cost, plan.feasible, plan.attempted, {}};
        for (int k = 0; k <= cfg::N; ++k) {
            auto x = plan.q[k];
            Sample s{};
            s.h = x.human();
            s.d = x.r;
            s.yaw = x.theta;
            s.length = x.length;
            s.mode = name(stage);
            s.force = plan.u[std::min(k, cfg::N - 1)].force;
            pred.nodes.push_back(s);
        }
        e.plans.push_back(pred);
        int n = int(std::ceil(plan.dt / .025));
        for (int k = 0; k < n && fsm.current() == stage; ++k) {
            q = advance(q, plan.u[0], plan.dt / n);
            record(plan.dt / n, plan.u[0]);
        }
    }
    std::ostringstream metrics;
    metrics << ",\n  \"minimum_link_gap_m\": " << minLink
            << ", \"door_angle_deg\": " << panel.angle * 180 / pi
            << ",\n  \"parked_at_s\": " << parkedAt
            << ", \"parking_yaw_deg\": " << headingAtStop * 180 / pi
            << ", \"person_to_lever_m\": " << reachAtStop << ", \"entry_plan_at_s\": " << planningAt;
    e.metrics = metrics.str();
    e.reached = fsm.current() == Phase::Done;
    return e;
}
} // namespace guide::door
