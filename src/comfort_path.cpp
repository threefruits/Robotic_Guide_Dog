#include "comfort.hpp"
#include <map>
#include <queue>

namespace guide::comfort {
using namespace param;
void gaps(Sample& s, const Features& obstacles) {
    s.robotGap = s.humanGap = 100;
    for (const auto& o : obstacles) {
        s.humanGap = std::min(s.humanGap, o.distance(s.h) - rh);
        for (double sign : {-1., 1.})
            s.robotGap = std::min(s.robotGap, o.distance(s.d + unit(s.yaw) * (sign * offset)) - rd);
    }
}
// Sec. III-E uses the Euclidean norm of (x, y, heading), not its square.
double pathDistance(Vec delta, double heading) {
    return std::hypot(delta.x, delta.y, wrap(heading));
}
namespace {
struct Node {
    Vec h;
    double a, l, yaw, g;
    int parent;
};
constexpr double step = .28, turn = pi / 8;
bool clear(Vec h, double a, double length, double yaw, const Features& obs) {
    Sample s{};
    s.h = h;
    s.d = h + unit(a) * length + unit(yaw) * attachment;
    s.yaw = yaw;
    gaps(s, obs);
    return std::min(s.robotGap, s.humanGap) >= margin;
}
// Each BFS layer advances a fraction of a human step. Explore nearby
// length and yaw choices, retaining only connected, collision-free sweeps.
bool connect(const Node& from, Node& to, const Features& obs) {
    struct Vertex {
        int layer;
        double length, offsetYaw;
    };
    std::queue<Vertex> open;
    open.push({0, from.l, wrap(from.yaw - from.a)});
    constexpr int layers = 4;
    bool seen[layers + 1][5][5]{};
    while (!open.empty()) {
        auto v = open.front();
        open.pop();
        if (v.layer == layers) {
            to.l = v.length;
            to.yaw = to.a + v.offsetYaw;
            return true;
        }
        for (int i : {2, 1, 3, 0, 4})
            for (int j : {2, 1, 3, 0, 4}) {
                double length = .60 + .12 * i, dy = .20 * (j - 2);
                if (seen[v.layer + 1][i][j] || std::abs(length - v.length) > .13 ||
                    std::abs(dy - v.offsetYaw) > .21)
                    continue;
                bool ok = true;
                for (double u : {.5, 1.}) {
                    double frac = (v.layer + u) / layers, a = from.a + wrap(to.a - from.a) * frac;
                    if (!clear(from.h + (to.h - from.h) * frac, a, v.length + (length - v.length) * u,
                               a + v.offsetYaw + (dy - v.offsetYaw) * u, obs)) {
                        ok = false;
                        break;
                    }
                }
                if (ok) {
                    seen[v.layer + 1][i][j] = true;
                    open.push({v.layer + 1, length, dy});
                }
            }
    }
    return false;
}
} // namespace
std::vector<Vec> search(Pose start, Vec goal, const Features& obs) {
    using Key = std::array<int, 3>;
    auto key = [](const Node& n) -> Key {
        return {int(std::round(n.h.x / .10)), int(std::round(n.h.y / .10)),
                int(std::round(n.a / turn) + 16 * 100) % 16};
    };
    std::map<Key, double> best;
    using Item = std::pair<double, int>;
    std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;
    std::vector<Node> nodes{{start.h, start.angle(), start.rope().norm(), start.yaw, 0, -1}};
    best[key(nodes[0])] = 0;
    open.push({0., 0});
    while (!open.empty() && nodes.size() < 35000) {
        int i = open.top().second;
        open.pop();
        Node p = nodes[i];
        if (best.at(key(p)) < p.g) continue;
        const double remain = (goal - p.h).norm();
        if (remain < .16 && std::abs(wrap(p.a)) <= turn + .001) {
            std::vector<Vec> route;
            while (i >= 0) {
                route.push_back(nodes[i].h);
                i = nodes[i].parent;
            }
            std::reverse(route.begin(), route.end());
            return route;
        }
        for (double da : {0., turn, -turn}) {
            Node n{p.h + unit(p.a + da) * step, p.a + da, 0, 0, p.g + pathDistance({step, 0}, da), i};
            auto k = key(n);
            if (best.count(k) && best[k] <= n.g) continue;
            if (!connect(p, n, obs)) continue;
            best[k] = n.g;
            open.push({n.g + pathDistance(goal - n.h, n.a), int(nodes.size())});
            nodes.push_back(n);
        }
    }
    throw std::runtime_error("No connected human / robot route");
}
} // namespace guide::comfort
