#pragma once
#include "settings.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace guide {
constexpr double pi = 3.141592653589793;
inline double wrap(double a) {
    return std::remainder(a, 2 * pi);
}
inline double sq(double x) {
    return x * x;
}

struct Vec {
    double x = 0, y = 0;
    Vec operator+(Vec b) const { return {x + b.x, y + b.y}; }
    Vec operator-(Vec b) const { return {x - b.x, y - b.y}; }
    Vec operator*(double s) const { return {x * s, y * s}; }
    double dot(Vec b) const { return x * b.x + y * b.y; }
    double norm() const { return std::hypot(x, y); }
};
inline Vec unit(double a) {
    return {std::cos(a), std::sin(a)};
}
inline Vec rotate(Vec p, double a) {
    auto e = unit(a);
    return {p.x * e.x - p.y * e.y, p.x * e.y + p.y * e.x};
}

struct State {
    Vec r;
    double theta = 0, phi = 0, length = cfg::leash;
    Vec human() const { return r - unit(theta - phi) * length; }
    State plus(State d, double h) const {
        return {r + d.r * h, theta + h * d.theta, phi + h * d.phi, length + h * d.length};
    }
    std::array<double, 6> withTime(double dt) const { return {r.x, r.y, theta, phi, length, dt}; }
};
struct Input {
    Vec v;
    double w = 0, force = 0;
    bool taut = true;
};
inline double projected(State q, Vec v) {
    return v.dot(unit(-q.phi));
}
inline double meanForce(double projection) {
    return cfg::beta[0] * projection + cfg::beta[1];
}
inline State rate(State q, Input u) {
    const auto& a = cfg::alpha;
    Vec v = rotate(u.v, q.theta);
    if (u.taut) v = {a[0] * v.x, a[1] * v.y};
    const double yaw = u.taut ? a[2] * u.w : u.w;
    const double transverse = u.v.x * std::sin(q.phi) + u.v.y * std::cos(q.phi);
    // The person follows the guide axis under tension and stays fixed during slack.
    const double angle = yaw - (u.taut ? a[3] / cfg::leash : 1 / q.length) * transverse;
    return {v, yaw, angle, u.taut ? 0 : projected(q, u.v)};
}
// Independent held-input RK4 plant, also used to check between shooting nodes.
inline State advance(State q, Input u, double dt) {
    auto k1 = rate(q, u);
    auto k2 = rate(q.plus(k1, dt / 2), u);
    auto k3 = rate(q.plus(k2, dt / 2), u);
    auto k4 = rate(q.plus(k3, dt), u);
    return q.plus(k1, dt / 6).plus(k2, dt / 3).plus(k3, dt / 3).plus(k4, dt / 6);
}

// A disk has zero half-extents. For a wall return, one half-extent is zero.
struct Feature {
    Vec center, half;
    double radius = 0;
    double distance(Vec p) const {
        Vec d = p - center;
        return std::hypot(std::max(0., std::abs(d.x) - half.x), std::max(0., std::abs(d.y) - half.y)) -
               radius;
    }
    double gap(State q) const {
        return std::min(distance(q.r) - cfg::robot_radius, distance(q.human()) - cfg::human_radius);
    }
};
using Features = std::vector<Feature>;
inline double clearance(State q, const Features& obstacles) {
    double gap = 1e6;
    for (auto& o : obstacles)
        gap = std::min(gap, o.gap(q));
    return gap;
}
inline State interpolate(State a, State b, double t) {
    return {a.r + (b.r - a.r) * t, a.theta + wrap(b.theta - a.theta) * t, a.phi + (b.phi - a.phi) * t,
            a.length + (b.length - a.length) * t};
}
} // namespace guide
