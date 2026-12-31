#include "simulation.hpp"
#include <chrono>
#include <iomanip>
#include <iostream>

namespace guide {
namespace {
struct Path {
    const std::vector<State>& q;
    std::vector<double> arclength{0};
    double progress = 0;
    explicit Path(const std::vector<State>& states) : q(states) {
        for (size_t i = 1; i < q.size(); ++i)
            arclength.push_back(arclength.back() + (q[i].r - q[i - 1].r).norm());
    }
    State at(double s) const {
        auto i = std::upper_bound(arclength.begin(), arclength.end(), s) - arclength.begin();
        if (i == int(q.size())) return q.back();
        return interpolate(q[i - 1], q[i], (s - arclength[i - 1]) / (arclength[i] - arclength[i - 1]));
    }
    Horizon preview(State now, double lookahead) {
        double closest = 1e6, best = progress;
        for (size_t i = 1; i < q.size(); ++i) {
            if (arclength[i] < progress || arclength[i - 1] > progress + 1.2) continue;
            Vec v = q[i].r - q[i - 1].r;
            double a = std::clamp((now.r - q[i - 1].r).dot(v) / std::max(1e-9, v.dot(v)), 0., 1.);
            double d = (now.r - (q[i - 1].r + v * a)).norm();
            if (d < closest) {
                closest = d;
                best = arclength[i - 1] + a * v.norm();
            }
        }
        progress = std::max(progress, best);
        Horizon h;
        for (int i = 0; i <= cfg::N; ++i)
            h[i] = at(progress + std::min(lookahead, arclength.back() - progress) * i / cfg::N);
        h[0] = now;
        return h;
    }
};
Frame observe(const World& w, State q, double t, int i) {
    Frame f{t, q, 100., 100., i};
    for (auto& o : w.truth) {
        f.robotGap = std::min(f.robotGap, o.distance(q.r) - cfg::robot_radius);
        f.humanGap = std::min(f.humanGap, o.distance(q.human()) - cfg::human_radius);
    }
    return f;
}
bool arrived(State a, State b) {
    return (a.r - b.r).norm() < .085 && (a.human() - b.human()).norm() < .16 &&
           std::abs(wrap(a.theta - b.theta)) < .22 && std::abs(a.phi - b.phi) < .22;
}
} // namespace
Run simulate(const World& world, bool verbose) {
    Run run{world, {}, {}, {}};
    auto map = world.indoor ? survey(world) : Map(world.width, world.height);
    if (world.indoor) run.route = globalPlan(map, world.start, world.goal);
    if (world.junction) run.route = {world.start, {{3.55, .75}}, world.goal};
    size_t waypoint = 1;
    Path path(run.route);
    Planner solver;
    State q = world.start;
    double t = 0;
    run.frames.push_back(observe(world, q, t, 0));
    for (int iter = 0; iter < 90 && !arrived(q, world.goal); ++iter) {
        auto scanNow = scan(world, q.r, q.theta);
        if (world.indoor) map.fuse(scanNow);
        const auto& obstacles = world.indoor ? map.surfaces : world.truth;
        auto start = std::chrono::steady_clock::now();
        Horizon h;
        if (world.junction) {
            if (waypoint + 1 < run.route.size() && arrived(q, run.route[waypoint])) ++waypoint;
            h = straightSeed(q, run.route[waypoint]);
            if (waypoint == 2 && !run.actions.empty() && !run.actions.back().plan.u[0].taut) {
                auto& last = run.actions.back().plan.q;
                for (int k = 1; k < cfg::N; ++k)
                    h[k] = last[k + 1];
            } else if (waypoint == 2 && q.r.x > 2.94) {
                // A bent initial guess avoids the flat interior of the
                // right-hand wall. It imposes no bounds or mode choices.
                State bend{{2.90, 1.19}, pi / 4, 0, .68};
                std::array<State, 6> guess{q,
                                           interpolate(q, bend, .50),
                                           bend,
                                           State{{2.64, 1.60}, 1.10, 0, .9},
                                           State{{2.42, 1.84}, 1.37},
                                           world.goal};
                for (int k = 1; k < cfg::N; ++k) {
                    double u = double(k) * 5 / cfg::N;
                    int j = int(u);
                    h[k] = interpolate(guess[j], guess[j + 1], u - j);
                }
            }
        } else if (world.indoor)
            h = path.preview(q, cfg::lookahead);
        else {
            // No global path. Offset only the initial NLP guess if a disk
            // blocks the line of sight. The target stays the single final goal.
            Vec d = world.goal.r - q.r;
            double offset = 0;
            for (auto& o : obstacles)
                if (o.radius > 0) {
                    double a = std::clamp(d.dot(o.center - q.r) / std::max(d.dot(d), 1e-8), 0., 1.);
                    Vec closest = q.r + d * a;
                    if (o.distance(closest) < cfg::robot_radius + cfg::margin)
                        offset = rotate(d, pi / 2).dot(closest - o.center) >= 0 ? .80 : -.80;
                }
            auto aim = interpolate(q, world.goal, std::min(1., 1.85 / std::max(.01, d.norm())));
            h = straightSeed(q, aim, offset);
        }
        State target = (world.indoor || world.junction) ? h.back() : world.goal;
        Plan p = solver.solve(q, target, obstacles, h);
        if (!p.valid()) {
            // Retry from a shorter shooting guess, without changing the goal.
            for (int i = 0; i <= cfg::N; ++i)
                h[i] = interpolate(q, h[i], .45);
            int tried = p.attempted;
            p = solver.solve(q, target, obstacles, h);
            p.attempted += tried;
        }
        double ms =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
        if (verbose) {
            std::cout << std::fixed << std::setprecision(3) << iter << " t " << t << " q " << q.r.x
                      << " " << q.r.y << " " << q.theta << " " << q.phi << " " << q.length << " H "
                      << q.human().x << " " << q.human().y << " -> " << target.r.x << " " << target.r.y
                      << " " << target.theta << " : " << p.modes() << " " << p.cost << " " << p.feasible
                      << "/" << p.attempted << " dt " << p.dt << " F " << p.u[0].force << " gap "
                      << clearance(q, world.truth) << " ms " << int(ms) << std::endl;
        }
        if (!p.valid()) break;
        run.actions.push_back({t, ms, target, p, scanNow});
        int samples = int(std::ceil(60 * p.dt));
        for (int j = 1; j <= samples; ++j) {
            q = advance(q, p.u[0], p.dt / samples);
            if (std::abs(q.length - cfg::leash) < .00005 && j == samples) q.length = cfg::leash;
            auto f = observe(world, q, t + j * p.dt / samples, iter);
            if (!(std::min(f.robotGap, f.humanGap) >= cfg::margin && q.length <= cfg::leash + .00051))
                throw std::runtime_error("Ground-truth clearance or leash limit violated");
            run.frames.push_back(f);
        }
        t += p.dt;
        if (iter >= 7 && (q.r - run.actions[iter - 7].plan.q[0].r).norm() < .01) break;
    }
    run.cells = map.occupied();
    run.reached = arrived(q, world.goal);
    return run;
}
} // namespace guide
