#include "local.hpp"
extern "C" {
#include "acados_solver_leash.h"
}
#include <atomic>
#include <future>

namespace guide {
using namespace cfg;
static_assert(LEASH_N == N && LEASH_NP == 7 + 5 * features && N < 20);
static_assert(S_force > S_delta && beta[1] - sigma < threshold);

double objective(const Plan& p, State target) {
    auto a = p.q.back().withTime(0), b = target.withTime(0);
    double value = S_time * N * p.dt;
    for (int i = 0; i < 5; ++i)
        value += Q_target[i] * sq(a[i] - b[i]);
    for (int i = 0; i < N; ++i) {
        const auto& u = p.u[i];
        value += Q_u[0] * sq(u.v.x) + Q_u[1] * sq(u.v.y) + Q_u[2] * sq(u.w) + S_force * u.force +
                 S_length * (leash - p.q[i].length) +
                 S_delta * (p.u[std::min(i + 1, N - 1)].force - u.force);
    }
    return value;
}

Horizon straightSeed(State a, State b, double offset) {
    Horizon h;
    Vec delta = b.r - a.r;
    Vec normal = rotate(delta, pi / 2) * (1. / std::max(1e-6, delta.norm()));
    for (int k = 0; k <= N; ++k) {
        double t = double(k) / N;
        h[k] = interpolate(a, b, t);
        h[k].r = h[k].r + normal * (offset * std::sin(pi * t));
    }
    return h;
}

namespace {
constexpr double lengthTol = 5e-5;
bool validate(const Plan& p, const Features& map) {
    if (!(p.dt >= min_dt - 1e-5 && p.dt <= max_dt + 1e-5)) return false;
    for (int k = 0; k < N; ++k) {
        const auto u = p.u[k];
        auto q = p.q[k];
        double radial = projected(q, u.v);
        if (!(std::abs(u.v.x) <= control_limit[0] + 2e-5 &&
              std::abs(u.v.y) <= control_limit[1] + 2e-5 && std::abs(u.w) <= control_limit[2] + 2e-5 &&
              std::abs(u.force - meanForce(radial)) <= sigma + 0.002 && u.force >= -0.002 &&
              u.force <= max_force + 0.002))
            return false;
        if (u.taut != (radial >= -2e-5 && u.force >= threshold - 2e-5)) return false;
        if (u.taut && std::abs(q.length - leash) > lengthTol) return false;
        for (int j = 0; j < 12; ++j) {
            q = advance(q, u, p.dt / 12);
            if (!(q.length <= leash + 0.0005 && q.length >= min_length - 0.0005 &&
                  std::abs(q.phi) <= max_phi + 0.0005 && clearance(q, map) >= margin - 1e-5))
                return false;
        }
        const auto& next = p.q[k + 1];
        if (!((q.r - next.r).norm() < 0.0002 && std::abs(q.theta - next.theta) < 0.0002 &&
              std::abs(q.phi - next.phi) < 0.001 && std::abs(q.length - next.length) < lengthTol))
            return false;
    }
    return true;
}
} // namespace

struct Planner::Solver {
    leash_solver_capsule* c = leash_acados_create_capsule();
    Solver() {
        if (!c || leash_acados_create(c)) {
            if (c) leash_acados_free_capsule(c);
            throw std::runtime_error("acados initialization failed");
        }
    }
    ~Solver() {
        leash_acados_free(c);
        leash_acados_free_capsule(c);
    }

    // Each leaf fixes the binary sequence for a continuous acados solve.
    Plan leaf(State now, State goal, const Horizon& h, const Features& map, int mask) {
        leash_acados_reset(c, 1, 0, 0, 0);
        auto bound = [&](int k, const char* field, double* values) {
            ocp_nlp_constraints_model_set(c->nlp_config, c->nlp_dims, c->nlp_in, c->nlp_out,
                                          k, field, values);
        };
        auto seed = [&](int k, const char* field, double* values) {
            ocp_nlp_out_set(c->nlp_config, c->nlp_dims, c->nlp_out, c->nlp_in, k, field, values);
        };
        auto get = [&](int k, const char* field, double* values) {
            ocp_nlp_out_get(c->nlp_config, c->nlp_dims, c->nlp_out, k, field, values);
        };
        auto taut = [&](int i) { return i >= 0 && i < N && (mask & (1 << i)); };
        auto lower = now.withTime(min_dt), upper = now.withTime(max_dt);
        bound(0, "lbx", lower.data());
        bound(0, "ubx", upper.data());
        double dt = std::clamp((goal.r - now.r).norm() / (N * .29), min_dt, max_dt);
        for (int k = 0; k <= N; ++k) {
            auto x = h[k].withTime(dt);
            if (k > 0) {
                // Eq. 2e. Enter taut only at full extension. On subsequent
                // taut nodes ldot = 0 already enforces the equality.
                bool attach = taut(k) && !taut(k - 1);
                double lb[] = {-max_phi, attach ? leash : min_length};
                double ub[] = {max_phi, taut(k - 1) ? leash + 1. : leash};
                bound(k, "lbx", lb);
                bound(k, "ubx", ub);
                if (taut(k) || taut(k - 1)) x[4] = leash;
            }
            seed(k, "x", x.data());
            std::array<double, LEASH_NP> p{double(taut(k)),
                                           double((k == N - 1) - (k == 0)),
                                           goal.r.x,
                                           goal.r.y,
                                           goal.theta,
                                           goal.phi,
                                           goal.length};
            // If the scan contains more features than slots, rank by the
            // closer body at this node. Validation still checks all features.
            auto nearby = map;
            if (nearby.size() > features) {
                std::partial_sort(nearby.begin(), nearby.begin() + features, nearby.end(),
                                  [&](auto a, auto b) { return a.gap(h[k]) < b.gap(h[k]); });
                nearby.resize(features);
            }
            for (int j = 0; j < features; ++j) {
                auto o = j < int(nearby.size()) ? nearby[j] : Feature{{-25, -25}, {}, 0};
                int i = 7 + 5 * j;
                p[i] = o.center.x;
                p[i + 1] = o.center.y;
                p[i + 2] = o.half.x;
                p[i + 3] = o.half.y;
                p[i + 4] = o.radius;
            }
            leash_acados_update_params(c, k, p.data(), int(p.size()));
            if (k == N) break;
            // For negative projection the minimum admissible F is below 12 N.
            // All net coefficients on F in Eq. 10 are positive. Thus choosing
            // F < threshold for every slack leaf retains its minimizer.
            double flo = taut(k) ? threshold : 0, fhi = taut(k) ? max_force : threshold - 1e-4;
            double lo[] = {-control_limit[0], -control_limit[1], -control_limit[2], flo / 100};
            double hi[] = {control_limit[0], control_limit[1], control_limit[2], fhi / 100};
            bound(k, "lbu", lo);
            bound(k, "ubu", hi);
            auto delta = h[k + 1].r - h[k].r;
            auto v = rotate(delta, -h[k].theta) * (1 / (dt * (taut(k) ? alpha[0] : 1.)));
            double w = (h[k + 1].theta - h[k].theta) / (dt * (taut(k) ? alpha[2] : 1.));
            double f = std::clamp(meanForce(projected(h[k], v)) - sigma, flo, fhi);
            double u[] = {v.x, v.y, w, f / 100};
            seed(k, "u", u);
        }
        Plan p;
        p.status = leash_acados_solve(c);
        if (p.status != 0) return p;
        for (int i = 0; i <= N; ++i) {
            double x[6], u[4];
            get(i, "x", x);
            p.q[i] = {{x[0], x[1]}, x[2], x[3], x[4]};
            if (i == 0) {
                p.dt = x[5];
                p.q[0] = now;
            }
            if (i < N) {
                get(i, "u", u);
                p.u[i] = {{u[0], u[1]}, u[2], 100 * u[3], taut(i)};
            }
        }
        if (validate(p, map)) {
            p.cost = objective(p, goal);
            double internal = 0;
            ocp_nlp_eval_cost(c->nlp_solver, c->nlp_in, c->nlp_out);
            ocp_nlp_get(c->nlp_solver, "cost_value", &internal);
            if (!std::isfinite(internal) || std::abs(internal - p.cost) > 1e-4 * (1 + p.cost))
                throw std::runtime_error("acados and C++ objectives disagree");
        }
        return p;
    }
};

Planner::Planner() {
    for (auto& solver : solvers)
        solver = std::make_unique<Solver>();
}
Planner::~Planner() = default;
Plan Planner::solve(State now, State goal, const Features& map, Horizon h, bool rigid) {
    goal.theta = now.theta + wrap(goal.theta - now.theta);
    h[0] = now;
    // Independent acados capsules share read-only input. Reduce in fixed
    // mask order so scheduling never changes tie-breaking.
    std::vector<int> masks;
    for (int mask = (1 << N) - 1; mask >= (rigid ? (1 << N) - 1 : 0); --mask)
        if (!(mask & 1) || std::abs(now.length - leash) <= lengthTol) masks.push_back(mask);
    std::vector<Plan> candidates(masks.size());
    std::atomic<size_t> index{0};
    std::vector<std::future<void>> jobs;
    for (auto& solver : solvers) {
        jobs.push_back(std::async(std::launch::async, [&, worker = solver.get()] {
            for (;;) {
                auto i = index.fetch_add(1);
                if (i >= candidates.size()) return;
                candidates[i] = worker->leaf(now, goal, h, map, masks[i]);
            }
        }));
    }
    for (auto& job : jobs)
        job.get();
    int attempted = int(candidates.size()), feasible = 0;
    Plan best;
    for (const auto& p : candidates) {
        if (p.valid()) ++feasible;
        if (p.cost < best.cost) best = p;
    }
    best.attempted = attempted;
    best.feasible = feasible;
    return best;
}
} // namespace guide
