#include "world.hpp"
#include <map>
#include <queue>
#include <tuple>

namespace guide {
namespace {
struct Node {
    State q;
    int i, j, k, parent;
    double cost;
};
double heuristic(State q, State goal) {
    auto d = q.r - goal.r;
    return d.dot(d) + sq(q.phi - goal.phi) + cfg::lambda_goal * (1 - std::cos(q.theta - goal.theta));
}
// Sec. IV-B lift. The approximate taut follower advances along the
// leash. Integrate its bearing over each translational grid edge.
bool lift(const Map& map, State from, State& to) {
    Vec delta = to.r - from.r;
    if (delta.dot(unit(from.theta - from.phi)) < -0.03) return false;
    int steps = std::max(1, int(std::ceil(delta.norm() / .05)));
    Vec step = delta * (1. / steps);
    double bearing = from.theta - from.phi;
    for (int i = 1; i <= steps; ++i) {
        auto change = [&](double a) { return unit(a + pi / 2).dot(step) / cfg::leash; };
        bearing += change(bearing + .5 * change(bearing));
        Vec r = from.r + step * i;
        Vec person = r - unit(bearing) * cfg::leash;
        constexpr double padding = cfg::margin + .036;
        if (!map.free(r, cfg::robot_radius + padding) || !map.free(person, cfg::human_radius + padding))
            return false;
    }
    to.theta = bearing + to.phi;
    return true;
}
} // namespace
std::vector<State> globalPlan(const Map& map, State start, State goal) {
    using namespace cfg;
    // Keep distinct incoming bearings at a reduced node. They give different
    // human positions even when x,y,phi match, especially at right angles.
    using Key = std::tuple<int, int, int, int>;
    auto label = [](State q) { return int(std::round(wrap(q.theta - q.phi) * 40 / pi)); };
    using Entry = std::pair<double, int>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
    std::map<Key, double> best;
    std::vector<Node> nodes;
    auto add = [&](Node n) {
        best[{n.i, n.j, n.k, label(n.q)}] = n.cost;
        open.emplace(n.cost + heuristic(n.q, goal), int(nodes.size()));
        nodes.push_back(n);
    };
    add({start, 0, 0, 0, -1, 0});
    while (!open.empty()) {
        int index = open.top().second;
        open.pop();
        Node n = nodes[index];
        if (n.cost > best[{n.i, n.j, n.k, label(n.q)}] + 1e-9) continue;
        if ((n.q.r - goal.r).norm() < 1e-6 && std::abs(n.q.phi - goal.phi) < 1e-6) {
            std::vector<State> result;
            for (int id = index; id != -1; id = nodes[id].parent)
                result.push_back(nodes[id].q);
            std::reverse(result.begin(), result.end());
            result.back() = goal;
            return result;
        }
        for (int di = -1; di <= 1; ++di)
            for (int dj = -1; dj <= 1; ++dj)
                for (int dk = -1; dk <= 1; ++dk) {
                    if (!di && !dj && !dk) continue;
                    int i = n.i + di, j = n.j + dj, k = n.k + dk;
                    double g = n.cost + sq(di * dx) + sq(dj * dy) + sq(dk * dphi); // Eq. 14
                    State q{start.r + Vec{i * dx, j * dy}, 0, start.phi + k * dphi, leash};
                    if (std::abs(q.phi) > max_phi || !lift(map, n.q, q)) continue;
                    auto it = best.find(Key{i, j, k, label(q)});
                    if (it != best.end() && it->second <= g + 1e-9) continue;
                    add({q, i, j, k, index, g});
                }
    }
    throw std::runtime_error("A* found no feasible corridor route");
}
} // namespace guide
