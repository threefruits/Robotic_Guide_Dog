#pragma once
#include "comfort.hpp"

namespace guide::comfort {
// Eqs. 6–8. Five-state additive-noise UKF. Bearings are unwrapped
// relative to the central sigma point before averaging.
class Observer {
    using V = std::array<double, 5>;
    using Matrix = std::array<V, 5>;
    using Points = std::array<V, 11>;
    V x;
    Matrix cov{};
    static Matrix factor(Matrix a) {
        Matrix L{};
        for (int i = 0; i < 5; ++i)
            for (int j = 0; j <= i; ++j) {
                double v = a[i][j];
                for (int k = 0; k < j; ++k)
                    v -= L[i][k] * L[j][k];
                if (i == j && !(v > 0)) throw std::runtime_error("Invalid estimator covariance");
                L[i][j] = i == j ? std::sqrt(v) : v / L[j][j];
            }
        return L;
    }
    static V solve(const Matrix& L, V v) {
        for (int i = 0; i < 5; ++i) {
            for (int j = 0; j < i; ++j)
                v[i] -= L[i][j] * v[j];
            v[i] /= L[i][i];
        }
        for (int i = 4; i >= 0; --i) {
            for (int j = i + 1; j < 5; ++j)
                v[i] -= L[j][i] * v[j];
            v[i] /= L[i][i];
        }
        return v;
    }
    static double weight(int i) { return i ? 1. / 12 : 1. / 6; } // n=5, kappa=1
    Points points() const {
        Points y;
        y[0] = x;
        auto L = factor(cov);
        for (int j = 0; j < 5; ++j)
            for (int i = 0; i < 5; ++i) {
                double d = std::sqrt(6.) * L[i][j];
                y[j + 1][i] = x[i] + d;
                y[j + 6][i] = x[i] - d;
            }
        return y;
    }
    static V mean(const Points& p) {
        V m{};
        for (int k = 0; k < 11; ++k)
            for (int i = 0; i < 5; ++i)
                m[i] += weight(k) * p[k][i];
        return m;
    }
    static Matrix cross(const Points& a, V ma, const Points& b, V mb, V noise = {}) {
        Matrix m{};
        for (int i = 0; i < 5; ++i)
            for (int j = 0; j < 5; ++j) {
                if (i == j) m[i][j] = sq(noise[i]);
                for (int k = 0; k < 11; ++k)
                    m[i][j] += weight(k) * (a[k][i] - ma[i]) * (b[k][j] - mb[j]);
            }
        return m;
    }

  public:
    explicit Observer(Pose p) : x{p.h.x, p.h.y, p.d.x, p.d.y, p.yaw} {
        for (int i = 0; i < 5; ++i)
            cov[i][i] = sq(i < 2 ? .04 : .01);
    }
    Pose pose() const { return {{x[0], x[1]}, {x[2], x[3]}, x[4]}; }
    static V measure(Pose p) { return {p.rope().norm(), wrap(p.angle() - p.yaw), p.d.x, p.d.y, p.yaw}; }
    void update(Vec velocity, bool walk, Command u, V observation) {
        auto p = points();
        double dt = param::T / param::ticks;
        for (auto& v : p) {
            Vec d = rotate(u.v, v[4]);
            v[0] += velocity.x * dt;
            v[1] += velocity.y * dt;
            v[2] += d.x * dt * (walk ? param::discount[0] : 1.);
            v[3] += d.y * dt * (walk ? param::discount[1] : 1.);
            v[4] += u.w * dt * (walk ? param::discount[2] : 1.);
        }
        x = mean(p);
        cov = cross(p, x, p, x, {.001, .001, .0007, .0007, .001});
        p = points();
        Points y;
        for (int k = 0; k < 11; ++k) {
            auto v = p[k];
            y[k] = measure({{v[0], v[1]}, {v[2], v[3]}, v[4]});
            y[k][1] = y[0][1] + wrap(y[k][1] - y[0][1]);
        }
        auto m = mean(y);
        auto L = factor(cross(y, m, y, m, {.002, .002, .001, .001, .002}));
        auto pxz = cross(p, x, y, m);
        V error;
        for (int i = 0; i < 5; ++i)
            error[i] = observation[i] - m[i];
        error[1] = wrap(error[1]);
        error[4] = wrap(error[4]);
        for (int i = 0; i < 5; ++i) {
            auto gain = solve(L, pxz[i]);
            for (int k = 0; k < 5; ++k) {
                x[i] += gain[k] * error[k];
                for (int j = 0; j < 5; ++j)
                    cov[i][j] -= gain[k] * pxz[j][k];
            }
        }
    }
};
} // namespace guide::comfort
