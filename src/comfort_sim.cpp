#include "observer.hpp"
#include <iomanip>
#include <iostream>
#include <sstream>

namespace guide::comfort {
using namespace param;
Response identify(const std::vector<Vec>& samples) {
    if (samples.size() < 2) throw std::invalid_argument("Need a varying calibration force");
    Vec y = samples.front(), avg{};
    double xx = 0, xy = 0, n = 0;
    for (auto z : samples) {
        y = y + (z - y) * .20;
        auto delta = y - avg;
        avg = avg + delta * (1. / ++n);
        xx += delta.x * (y.x - avg.x);
        xy += delta.x * (y.y - avg.y);
    }
    if (xx < 1e-8) throw std::invalid_argument("Constant calibration force");
    return {xy / xx, avg.y - (xy / xx) * avg.x};
}
namespace {
struct Spool {
    double rest, reference, integral = 0, previous = 0;
    double force(double length) const { return K * std::max(0., length - rest); }
    // Inverse spring feed-forward plus velocity PID. Positive velocity pays out rope.
    void update(double oldLength, double length, double target, double dt) {
        double error = force(oldLength) - reference;
        integral = std::clamp(integral + dt * error, -.2, .2);
        double rate = (length - oldLength - (target - reference) / K) / dt + .35 * error +
                      .4 * integral + .0008 * (error - previous) / dt;
        rest += dt * std::clamp(rate, -.90, .90);
        previous = error;
        reference = target;
    }
};
struct Path {
    const std::vector<Vec>& p;
    std::vector<double> s{0};
    double progress = 0;
    explicit Path(const std::vector<Vec>& route) : p(route) {
        for (size_t i = 1; i < p.size(); ++i)
            s.push_back(s.back() + (p[i] - p[i - 1]).norm());
    }
    Vec at(double u) const {
        if (u >= s.back()) return p.back();
        size_t j = std::upper_bound(s.begin(), s.end(), u) - s.begin();
        return p[j - 1] + (p[j] - p[j - 1]) * ((u - s[j - 1]) / (s[j] - s[j - 1]));
    }
    References preview(Vec h, double speed) {
        double best = 1e6;
        for (size_t j = 1; j < p.size(); ++j) {
            if (s[j] < progress) continue;
            Vec v = p[j] - p[j - 1];
            double u = std::clamp((h - p[j - 1]).dot(v) / v.dot(v), 0., 1.);
            double dist = (p[j - 1] + v * u - h).norm();
            if (dist < best) {
                best = dist;
                progress = std::max(progress, s[j - 1] + u * v.norm());
            }
        }
        References ref;
        // Time-parameterize the A* polyline for the x*_k term of Eq. (4a).
        // Reduce reference speed near bends. Only Eq. (2) sets the gait.
        double u = progress;
        for (int k = 0; k <= N; ++k) {
            ref[k] = at(u);
            double pace = speed;
            for (size_t i = 1; i + 1 < p.size(); ++i) {
                Vec incoming = p[i] - p[i - 1], outgoing = p[i + 1] - p[i];
                double cosine = incoming.dot(outgoing) / (incoming.norm() * outgoing.norm());
                if (cosine < std::cos(.36) && std::abs(u - s[i]) <= .12) pace = speed * .5;
            }
            u += pace * T;
        }
        return ref;
    }
};
World scene() {
    World w{8.7, 4., {{1.72, 1.05}}, {{8.02, 2.65}}, {}, false};
    auto wall = [&](double x, double y, double X, double Y) {
        w.truth.push_back({{(x + X) / 2, (y + Y) / 2}, {(X - x) / 2, (Y - y) / 2}, 0});
    };
    wall(0, 0, w.width, 0);
    wall(0, w.height, w.width, w.height);
    wall(0, 0, 0, w.height);
    wall(w.width, 0, w.width, w.height);
    wall(2.48, 0, 2.70, .5);
    wall(2.48, 1.6, 2.70, w.height);
    wall(5.48, 0, 5.70, 1.80);
    wall(5.48, 3.10, 5.70, w.height);
    return w;
}
} // namespace
Experiment simulate(bool verbose, Response subject) {
    Experiment e;
    e.name = "comfort";
    e.world = scene();
    e.rd = rd;
    e.rh = rh;
    e.offset = offset;
    e.rear = attachment;
    e.margin = margin;
    auto& obs = e.world.truth;
    Pose p{{.55, 1.05}, e.world.start.r, 0};
    e.goal = {6.85, 2.65};
    e.route = search(p, e.goal, obs);
    Path path(e.route);
    if (verbose)
        for (auto h : e.route)
            std::cout << "waypoint " << h.x << " " << h.y << '\n';
    // Synthetic acceleration trial with the motor disengaged (Sec. III-B.4).
    std::vector<Vec> samples;
    for (int i = 0; i < 100; ++i) {
        double f = 5 + .15 * i;
        samples.push_back({f + .008 * std::cos(i), subject.velocity(f) + .0001 * std::sin(i)});
    }
    auto fit = identify(samples);
    Controller controller(obs, fit);
    Observer ukf(p);
    bool walk = false;
    double t = 0, f = 5., df2 = 0, da2 = 0, excess = 0, err2 = 0;
    int switches = 0;
    Spool spool{p.rope().norm() - f / K, f};
    constexpr double dt = T / ticks;
    auto record = [&](Command u) {
        Sample s{};
        s.t = t;
        s.h = p.h;
        s.d = p.d;
        s.yaw = p.yaw;
        s.force = f;
        s.length = p.rope().norm();
        s.mode = walk ? "Walk" : "Stand";
        s.estimate = ukf.pose().h;
        s.setpoint = spool.reference;
        s.restLength = spool.rest;
        s.command = u.v;
        s.omega = u.w;
        gaps(s, obs);
        if (!(std::min(s.humanGap, s.robotGap) >= margin))
            throw std::runtime_error("Comfort plant clearance violated");
        if (!e.frames.empty()) {
            auto last = e.frames.back();
            df2 += sq((s.force - last.force) / dt) * dt;
            Vec r = last.d - unit(last.yaw) * attachment - last.h;
            da2 += sq(wrap(p.angle() - std::atan2(r.y, r.x)) / dt) * dt;
            if (s.force > Fmax + .001) excess += dt;
        }
        err2 += sq((s.estimate - s.h).norm());
        e.frames.push_back(s);
        e.scans.push_back(scan(e.world, p.d, p.yaw));
        e.scanTimes.push_back(t);
    };
    record({});
    for (int cycle = 0; cycle < 180; ++cycle) {
        auto measured = ukf.pose();
        if (verbose)
            std::cout << std::fixed << std::setprecision(3) << t << " " << (walk ? "W" : "S") << " h "
                      << p.h.x << " " << p.h.y << " d " << p.d.x << " " << p.d.y << " f " << f
                      << " len " << measured.rope().norm() << " a " << measured.angle() << " yaw "
                      << p.yaw << std::flush;
        Knot now{measured.h, f, measured.angle(), measured.rope().norm(), measured.yaw, walk};
        auto ref = path.preview(now.h, fit.velocity(15.));
        auto plan = controller.plan(now, ref);
        Prediction forecast{t, plan.cost, plan.feasible, plan.attempts, {}};
        for (auto& k : plan.x) {
            Sample s{};
            s.h = k.h;
            s.d = k.robot();
            s.yaw = k.yaw;
            s.mode = k.walk ? "Walk" : "Stand";
            s.force = k.f;
            s.length = k.length;
            forecast.nodes.push_back(s);
        }
        e.plans.push_back(forecast);
        if (verbose)
            std::cout << " -> " << plan.x[1].f << " " << plan.x[1].angle << " " << plan.feasible << "/"
                      << plan.attempts << std::endl;
        // Eq. 3 holds F_k and q_k for one human sample. Track the reference
        // and wind the spool at finer rates before evaluating Eq. 2.
        auto v = unit(p.angle()) * (walk * subject.velocity(f));
        auto estimatedV = unit(now.angle) * (walk * fit.velocity(f));
        double f0 = f;
        for (int j = 0; j < ticks; ++j) {
            auto u = controller.track(ukf.pose(), plan, j);
            auto worldV = rotate(u.v, p.yaw);
            Pose prev = p;
            p.d.x += dt * worldV.x * (walk ? discount[0] : 1.);
            p.d.y += dt * worldV.y * (walk ? discount[1] : 1.);
            p.yaw += dt * u.w * (walk ? discount[2] : 1.);
            p.h = p.h + v * dt;
            auto z = Observer::measure(p);
            for (int m = 0; m < 5; ++m)
                z[m] += .0008 * std::sin(13. * t + 2 * m);
            ukf.update(estimatedV, walk, u, z);
            constexpr int inner = 16;
            double old = prev.rope().norm();
            for (int i = 1; i <= inner; ++i) {
                double a = double(i) / inner;
                Pose y{prev.h + (p.h - prev.h) * a, prev.d + (p.d - prev.d) * a,
                       prev.yaw + a * (p.yaw - prev.yaw)};
                double l = y.rope().norm();
                spool.update(old, l, f0 + (plan.x[1].f - f0) * (j + a) / ticks, dt / inner);
                old = l;
            }
            f = spool.force(p.rope().norm());
            t += dt;
            if (j == ticks - 1) {
                auto next = walkingNext(walk, f0, f);
                if (next != walk) ++switches;
                walk = next;
            }
            record(u);
        }
        if ((p.h - e.goal).norm() < .18 && !walk) {
            e.reached = true;
            break;
        }
    }
    std::ostringstream stats;
    stats << ",\n  \"fit_alpha\": " << fit.alpha << ", \"fit_beta\": " << fit.beta
          << ",\n  \"force_rate_rms_N_s\": " << std::sqrt(df2 / t)
          << ", \"bearing_rate_rms_rad_s\": " << std::sqrt(da2 / t)
          << ",\n  \"over_force_s\": " << excess << ", \"gait_changes\": " << switches
          << ",\n  \"ukf_human_rmse_m\": " << std::sqrt(err2 / e.frames.size());
    e.metrics = stats.str();
    return e;
}
} // namespace guide::comfort
