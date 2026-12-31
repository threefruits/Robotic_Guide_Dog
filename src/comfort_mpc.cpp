#include "comfort.hpp"
extern "C" {
#include "acados_solver_tracker.h"
#include "acados_solver_traction.h"
}

namespace guide::comfort {
using namespace param;
bool walkingNext(bool walking, double f, double nextF) {
    return walking ? f >= Fth && nextF - f >= -deltaF * T : f >= Fth || nextF - f >= deltaF * T;
}
namespace {
static_assert(TRACTION_N == N && TRACKER_N == M && TRACTION_NP == 5 + 5 * features &&
              TRACKER_NP == 4 + 5 * features);
template <class C> void bound(C* c, int k, const char* field, double* p) {
    ocp_nlp_constraints_model_set(c->nlp_config, c->nlp_dims, c->nlp_in, c->nlp_out, k, field, p);
}
template <class C> void seed(C* c, int k, const char* field, double* p) {
    ocp_nlp_out_set(c->nlp_config, c->nlp_dims, c->nlp_out, c->nlp_in, k, field, p);
}
template <class C> void read(C* c, int k, const char* field, double* p) {
    ocp_nlp_out_get(c->nlp_config, c->nlp_dims, c->nlp_out, k, field, p);
}
constexpr double eps = 1e-5, dfMax = Fmax - Fmin;
struct Guard {
    bool walk;
    double low = Fmin, high = Fmax, loStep = -dfMax, hiStep = dfMax;
};
using Branch = std::array<Guard, N>;
std::array<double, 6> state(Knot s) {
    return {s.h.x, s.h.y, s.f, s.angle, s.length, s.yaw};
}
double stageCost(const Knot& s, const Knot& next, Vec ref) {
    return Qh * sq((s.h - ref).norm()) +
           QF * sq((unit(next.angle) * next.f - unit(s.angle) * s.f).norm()) +
           wtheta * (1 - std::cos(next.yaw - s.yaw)) +
           wl * sq(K * (next.length - s.length) - (next.f - s.f));
}
} // namespace
struct Controller::Impl {
    traction_solver_capsule* a = traction_acados_create_capsule();
    tracker_solver_capsule* b = tracker_acados_create_capsule();
    Response response;
    std::array<double, features * 5> obs{};
    Features obstacles;
    Impl(const Features& shapes, Response r) : response(r), obstacles(shapes) {
        if (shapes.size() > features) throw std::invalid_argument("Increase comfort obstacle capacity");
        if (!a || !b || traction_acados_create(a) || tracker_acados_create(b))
            throw std::runtime_error("Could not initialize comfort MPC");
        for (int i = 0; i < features; ++i) {
            Feature o = i < int(shapes.size()) ? shapes[i] : Feature{{-20., -20.}, {}, 0};
            double values[] = {o.center.x, o.center.y, o.half.x, o.half.y, o.radius};
            std::copy_n(values, 5, obs.data() + 5 * i);
        }
    }
    ~Impl() {
        traction_acados_free(a);
        traction_acados_free_capsule(a);
        tracker_acados_free(b);
        tracker_acados_free_capsule(b);
    }
    void solveLeaf(const Knot& now, const References& ref, const Branch& branch, Solution& best) {
        ++best.attempts;
        traction_acados_reset(a, 1, 0, 0, 0);
        auto initial = state(now);
        bound(a, 0, "lbx", initial.data());
        bound(a, 0, "ubx", initial.data());
        auto x = initial;
        for (int k = 0; k <= N; ++k) {
            auto g = branch[std::min(k, N - 1)];
            std::array<double, TRACTION_NP> p{double(g.walk), response.alpha, response.beta, ref[k].x,
                                              ref[k].y};
            std::copy(obs.begin(), obs.end(), p.begin() + 5);
            traction_acados_update_params(a, k, p.data(), int(p.size()));
            seed(a, k, "x", x.data());
            if (k == N) break;
            if (k > 0) {
                double lo[] = {g.low, lmin}, hi[] = {g.high, lmax};
                bound(a, k, "lbx", lo);
                bound(a, k, "ubx", hi);
            }
            double lo[] = {g.loStep, -phiF, lmin - lmax, -pi}, hi[] = {g.hiStep, phiF, lmax - lmin, pi};
            bound(a, k, "lbu", lo);
            bound(a, k, "ubu", hi);
            auto next = branch[std::min(N - 1, k + 1)];
            double f = std::clamp(next.walk ? 14. : 6., next.low, next.high);
            double df = std::clamp(f - x[2], g.loStep, g.hiStep);
            Vec delta = ref[k + 1] - ref[k];
            double da = delta.norm() > .01
                            ? std::clamp(wrap(std::atan2(delta.y, delta.x) - x[3]), -phiF, phiF)
                            : 0.;
            double u[] = {df, da, std::clamp(x[4] + df / K, lmin, lmax) - x[4],
                          .35 * wrap(x[3] + da - x[5])};
            seed(a, k, "u", u);
            Vec h = Vec{x[0], x[1]} + unit(x[3]) * (T * g.walk * response.velocity(x[2]));
            x[0] = h.x;
            x[1] = h.y;
            for (int j = 0; j < 4; ++j)
                x[j + 2] += u[j];
        }
        if (traction_acados_solve(a) != 0) return;
        std::array<Knot, N + 1> plan;
        double value = 0;
        for (int k = 0; k <= N; ++k) {
            read(a, k, "x", x.data());
            Knot& s = plan[k];
            s = {{x[0], x[1]}, x[2], x[3], x[4], x[5], k < N ? branch[k].walk : false};
            if (!(s.f >= Fmin - 1e-5 && s.f <= Fmax + 1e-5 && s.length >= lmin - 1e-5 &&
                  s.length <= lmax + 1e-5 && std::abs(wrap(s.angle - s.yaw)) <= phiTheta + 1e-5))
                return;
            if (k == 0) continue;
            const auto& last = plan[k - 1];
            bool walk = walkingNext(last.walk, last.f, s.f);
            if (k == N) s.walk = walk;
            if (s.walk != walk || std::abs(wrap(s.angle - last.angle)) > phiF + 1e-5) return;
            Vec h = last.h + unit(last.angle) * (T * last.walk * response.velocity(last.f));
            if ((s.h - h).norm() > 1e-5) return;
            Sample check{};
            check.h = s.h;
            check.d = last.robot() + (s.h - last.h);
            check.yaw = last.yaw;
            gaps(check, obstacles);
            if (std::min(check.humanGap, check.robotGap) < margin - 1e-5)
                return;
            value += stageCost(last, s, ref[k - 1]);
        }
        value += Qht * sq((plan.back().h - ref.back()).norm());
        if (!std::isfinite(value)) return;
        ++best.feasible;
        if (value < best.cost) {
            ocp_nlp_eval_cost(a->nlp_solver, a->nlp_in, a->nlp_out);
            double internal = 0;
            ocp_nlp_get(a->nlp_solver, "cost_value", &internal);
            if (std::abs(internal - value) > 1e-5 * (1 + value))
                throw std::runtime_error("Eq. 4 cost mismatch");
            best.cost = value;
            best.x = plan;
        }
    }
    // Lower bound the path and terminal costs: xh_1 is fixed, then
    // each possible walking step enlarges the reachable disk about xh_1.
    double trackingBound(const Knot& now, const References& ref, const Branch& branch) const {
        Vec h1 = now.h + unit(now.angle) * (T * now.walk * response.velocity(now.f));
        double bound = Qh * sq((now.h - ref[0]).norm()), radius = 0.;
        for (int i = 1; i <= N; ++i) {
            double err = std::max(0., (ref[i] - h1).norm() - radius);
            bound += (i == N ? Qht : Qh) * sq(err);
            if (i < N && branch[i].walk) {
                auto g = branch[i];
                radius += T * std::max(std::abs(response.velocity(g.low)),
                                       std::abs(response.velocity(g.high)));
            }
        }
        return bound;
    }
    // Split Eq. 2's ORs into disjoint intervals. The final q_N affects
    // neither a motion nor a cost, so it is recovered directly after solving.
    void enumerate(int k, bool walk, double low, double high, double floor, const Knot& now,
                   const References& ref, Branch& branch, Solution& best) {
        if (floor >= best.cost) return;
        if (k == N - 1) {
            branch[k] = {walk};
            if (floor + trackingBound(now, ref, branch) < best.cost + 1e-5)
                solveLeaf(now, ref, branch, best);
            return;
        }
        auto split = [&](bool next, Guard g) {
            double lo = std::max(low, g.low), hi = std::min(high, g.high);
            if (lo > hi) return;
            double fnLo = std::max(Fmin, lo + g.loStep), fnHi = std::min(Fmax, hi + g.hiStep);
            if (fnLo > fnHi) return;
            branch[k] = g;
            // Vector force change cannot be smaller than scalar force change.
            double lb = floor + QF * sq(std::clamp(0., g.loStep, g.hiStep));
            enumerate(k + 1, next, fnLo, fnHi, lb, now, ref, branch, best);
        };
        double below = k == 0 ? std::nextafter(Fth, 0.) : Fth - eps;
        if (walk) {
            split(true, {true, Fth, Fmax, -deltaF * T, dfMax});
            split(false, {true, Fmin, below});
            split(false, {true, Fth, Fmax, -dfMax, -deltaF * T - eps});
        } else {
            split(true, {false, Fth, Fmax});
            split(true, {false, Fmin, below, deltaF * T, dfMax});
            split(false, {false, Fmin, below, -dfMax, deltaF * T - eps});
        }
    }
};
Controller::Controller(const Features& obs, Response r) : impl(std::make_unique<Impl>(obs, r)) {
}
Controller::~Controller() = default;
Solution Controller::plan(Knot now, const References& ref) {
    Solution best;
    Branch branch;
    impl->enumerate(0, now.walk, now.f, now.f, 0., now, ref, branch, best);
    if (!best.feasible) throw std::runtime_error("No valid Eq. 4 solution");
    return best;
}
Command Controller::track(Pose now, const Solution& s, int tick) {
    auto b = impl->b;
    tracker_acados_reset(b, 1, 0, 0, 0);
    double start[] = {now.d.x, now.d.y, now.yaw};
    bound(b, 0, "lbx", start);
    bound(b, 0, "ubx", start);
    for (int k = 0; k <= M; ++k) {
        int i = (tick + k) / ticks;
        double u = double((tick + k) % ticks) / ticks;
        const auto& from = s.x.at(i);
        const auto& to = s.x.at(i + 1);
        Vec target = from.robot() + (to.robot() - from.robot()) * u;
        double yaw = now.yaw + wrap(from.yaw + u * wrap(to.yaw - from.yaw) - now.yaw);
        std::array<double, TRACKER_NP> p{double(from.walk), target.x, target.y, yaw};
        std::copy(impl->obs.begin(), impl->obs.end(), p.begin() + 4);
        tracker_acados_update_params(b, k, p.data(), int(p.size()));
        seed(b, k, "x", k == 0 ? start : p.data() + 1);
    }
    if (auto status = tracker_acados_solve(b); status != 0) {
        Sample g{};
        g.d = now.d;
        g.yaw = now.yaw;
        gaps(g, impl->obstacles);
        throw std::runtime_error("Eq. 5 status " + std::to_string(status) + " tick " +
                                 std::to_string(tick) + " gap " + std::to_string(g.robotGap));
    }
    double u[3];
    read(b, 0, "u", u);
    return {{u[0], u[1]}, u[2]};
}
} // namespace guide::comfort
