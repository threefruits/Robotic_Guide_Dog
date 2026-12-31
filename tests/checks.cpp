#include "simulation.hpp"
#include <iostream>
#include <string>

using namespace guide;
namespace {
void require(bool value, const std::string& what) {
    if (!value) throw std::runtime_error(what);
}
void near(double x, double expected, double eps, const std::string& what) {
    require(std::abs(x - expected) < eps, what);
}
void equations() {
    State q{{2., 3.}, pi / 2, 0., cfg::leash};
    near(q.human().x, 2., 1e-12, "human x");
    near(q.human().y, 3. - cfg::leash, 1e-12, "human y");
    Input u{{.2, -.12}, .25, 24, true};
    near(projected(q, u.v), .2, 1e-12, "leash projection");
    near(meanForce(.2), 37.81, 1e-10, "force fit");
    auto d = rate(q, u);
    near(d.r.x, .096, 1e-12, "Eq. 2a");
    near(d.r.y, .16, 1e-12, "Eq. 2b");
    near(d.theta, .15, 1e-12, "Eq. 2c");
    near(d.length, 0., 1e-12, "Eq. 2e");
    near(d.phi, .15 + .096 / cfg::leash, 1e-12, "signed taut bearing");
    auto q1 = advance(q, u, 1e-5);
    near(q1.human().x, q.human().x, 1e-10, "taut human moves along the leash");
    q.length = .8;
    u.taut = false;
    d = rate(q, u);
    near(d.r.x, .12, 1e-12, "Eq. 4a");
    near(d.r.y, .2, 1e-12, "Eq. 4b");
    near(d.theta, .25, 1e-12, "Eq. 4c");
    near(d.phi, .25 + .12 / q.length, 1e-12, "slack bearing");
    near(d.length, .2, 1e-12, "Eq. 4e");
    State a = q;
    for (int i = 0; i < 50; ++i) {
        a = advance(a, u, .01);
        near((a.human() - q.human()).norm(), 0, 1e-9, "slack human stationarity");
    }

    Input spin{{}, .5, 5., false};
    auto turned = advance(q, spin, 1.);
    near(turned.theta, q.theta + .5, 1e-12, "robot yaw");
    near(turned.phi, q.phi + .5, 1e-12, "relative angle tracks yaw during slack");
    near((turned.human() - q.human()).norm(), 0., 1e-12, "stationary person during robot yaw");

    Plan test;
    test.dt = .5;
    test.q.fill(q);
    double cost = cfg::S_time * .5 * cfg::N;
    for (int k = 0; k < cfg::N; k++) {
        test.u[k] = {{.1, 0}, 0, double(12 + k), true};
        cost += cfg::Q_u[0] * .01 + cfg::S_force * (12 + k) + cfg::S_length * (cfg::leash - .8);
    }
    cost += cfg::S_delta * (cfg::N - 1);
    near(objective(test, q), cost, 1e-9, "Eq. 10, including signed endpoint term");
}
void sensors() {
    World w{10, 10, {}, {}, {{{6, 5}, {0, 1}, 0}, {{7, 5}, {}, .2}, {{5, 7}, {}, .3}}, false};
    auto s = scan(w, {5, 5}, 0);
    near(s.ranges[0], 1., 1e-9, "wall must occlude farther disk");
    near(s.ranges[Scan::beams / 4], 1.7, 1e-9, "disk ray");
    near(s.ranges[Scan::beams / 2], Scan::range, 1e-9, "range limit");
    auto rotated = scan(w, {5, 5}, pi / 2);
    near(rotated.ranges[0], 1.7, 1e-9, "sensor yaw");
    auto world = corridorScene();
    auto m = survey(world);
    require(m.occupied() > 1000 && !m.free({3, 1.6}, .12) && m.free(world.start.r, .3), "LiDAR prior");
    auto route = globalPlan(m, world.start, world.goal);
    require(route.size() > 2 && (route.back().r - world.goal.r).norm() < 1e-8, "A* arrival");
    for (size_t i = 1; i < route.size(); ++i) {
        Vec step = route[i].r - route[i - 1].r;
        require(std::abs(step.x) <= cfg::dx + 1e-8 && std::abs(step.y) <= cfg::dy + 1e-8 &&
                    std::abs(route[i].phi - route[i - 1].phi) <= cfg::dphi + 1e-8,
                "A* lattice spacing");
        for (int k = 0; k <= 20; ++k)
            require(clearance(interpolate(route[i - 1], route[i], k / 20.), world.truth) >= cfg::margin,
                    "A* edge collision");
    }
}
void integration(bool indoor) {
    auto w = indoor ? corridorScene() : localScene();
    if (!indoor) {
        bool blocked = false;
        for (int i = 0; i <= 100; ++i) {
            auto q = interpolate(w.start, w.goal, i / 100.);
            for (auto o : w.truth)
                if (o.distance(q.r) < cfg::robot_radius) blocked = true;
        }
        require(blocked, "local test must block the direct robot path");
    }
    auto r = simulate(w, false);
    require(r.reached && !r.actions.empty(), "did not guide both bodies to the target");
    require(indoor == !r.route.empty(), "unexpected use of A*");
    int switches = 0;
    bool last = r.actions.front().plan.u[0].taut;
    for (auto& a : r.actions) {
        const auto& p = a.plan;
        require(p.status == 0 && p.valid() && p.feasible > 0, "unvalidated acados plan");
        near(p.cost, objective(p, a.target), 1e-6, "cost reconstruction");
        if (p.u[0].taut != last) ++switches;
        last = p.u[0].taut;
        for (int i = 0; i < cfg::N; ++i) {
            const auto& u = p.u[i];
            auto q = p.q[i];
            const double v = projected(q, u.v);
            require(std::abs(u.force - meanForce(v)) <= cfg::sigma + .002, "force band");
            require(u.taut == (u.force >= cfg::threshold - 2e-5 && v >= -2e-5), "binary force guard");
            require(!u.taut || std::abs(q.length - cfg::leash) < 5e-5, "taut reset");
            for (int j = 0; j < 80; ++j) {
                q = advance(q, u, p.dt / 80);
                require(clearance(q, w.truth) >= cfg::margin - 1e-6,
                        "forecast violates surveyed wall clearance");
            }
            require((q.r - p.q[i + 1].r).norm() < .0002 &&
                        (q.human() - p.q[i + 1].human()).norm() < .0015,
                    "collocation vs independent rollout");
        }
    }
    require(switches >= (indoor ? 2 : 1), "hybrid transition missing");
    for (auto& f : r.frames) {
        require(std::min(f.robotGap, f.humanGap) >= cfg::margin, "body clearance");
        require(f.q.length <= cfg::leash + .00051 && f.q.length >= cfg::min_length - .00051, "length");
        auto& p = r.actions[f.step].plan;
        if (!p.u[0].taut)
            require((f.q.human() - p.q[0].human()).norm() < 6e-5, "slack human drift");
    }
    std::cout << "Reached goal in " << r.frames.back().time << " s with " << switches << " switches\n";
}
} // namespace
int main(int argc, char** argv) try {
    if (argc == 1) {
        equations();
        sensors();
    } else
        integration(std::string(argv[1]) == "corridor");
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
