#include "world.hpp"

namespace guide {
namespace {
Feature rect(double x1, double y1, double x2, double y2) {
    return {{(x1 + x2) / 2, (y1 + y2) / 2}, {(x2 - x1) / 2, (y2 - y1) / 2}, 0};
}
Features perimeter(double w, double h) {
    return {rect(-.15, -.15, w + .15, 0), rect(-.15, h, w + .15, h + .15), rect(-.15, 0, 0, h),
            rect(w, 0, w + .15, h)};
}
// Nearest intersection of a ray with a disk or the slabs of an AABB.
double hit(Vec p, Vec d, const Feature& shape) {
    Vec q = shape.center - p;
    if (shape.radius > 0) {
        double t = q.dot(d), a = sq(shape.radius) - q.dot(q) + sq(t);
        return a >= 0 && t >= 0 ? std::max(0., t - std::sqrt(a)) : Scan::range;
    }
    double lo = 0, hi = Scan::range;
    auto slab = [&](double x, double v, double r) {
        if (std::abs(v) < 1e-12) return std::abs(x) <= r;
        double a = (x - r) / v, b = (x + r) / v;
        lo = std::max(lo, std::min(a, b));
        hi = std::min(hi, std::max(a, b));
        return hi >= lo;
    };
    return slab(q.x, d.x, shape.half.x) && slab(q.y, d.y, shape.half.y) ? lo : Scan::range;
}
} // namespace
World localScene() {
    World w{4.9, 3.5, {{1.55, 1.56}, 0, 0, .92}, {{3.92, 2.26}}, perimeter(4.9, 3.5), false};
    w.truth.insert(w.truth.end(), {{{2.44, 1.43}, {}, .35},
                                   {{3.54, 3.13}, {}, .32},
                                   {{3.90, .82}, {}, .28},
                                   {{1.34, 2.84}, {}, .24},
                                   {{1.60, .52}, {}, .20}});
    return w;
}
World junctionScene() {
    // A capped eastbound pocket with a narrow north exit.
    World w{4.05, 3.80, {{1.55, .75}}, {{2.45, 3.34}, pi / 2}, perimeter(4.05, 3.80), false, true};
    w.truth.push_back(rect(0, 1.47, 1.76, 3.8));
    w.truth.push_back(rect(3.15, 1.47, 4.05, 3.8));
    return w;
}
World corridorScene() {
    World w{10.5, 5.5, {{1.75, .875}}, {{8.25, 4.875}}, perimeter(10.5, 5.5), true};
    // Two opposing partitions, a narrow upper doorway, shelving on the left
    // and an open goal room. Coordinates in metres, +y upward.
    w.truth.insert(w.truth.end(),
                   {rect(2.70, 1.60, 3.33, 5.50), rect(4.95, 0., 5.85, 4.09),
                    rect(5.39, 4.09, 5.85, 4.50), rect(0, 3.9, .45, 5.50), rect(.94, 3.15, 1.29, 5.50),
                    rect(1.77, 3.58, 2.03, 5.50), rect(5.85, 0., 6.44, .62),
                    rect(9.88, 1.90, 10.50, 2.58), rect(9.86, 4.15, 10.50, 5.50)});
    return w;
}

Scan scan(const World& w, Vec origin, double yaw) {
    Scan s{origin, yaw};
    for (int i = 0; i < Scan::beams; ++i) {
        Vec d = unit(yaw + i * (2 * pi / Scan::beams));
        double r = Scan::range;
        for (auto& shape : w.truth)
            r = std::min(r, hit(origin, d, shape));
        s.ranges[i] = r;
    }
    return s;
}
Map::Map(double w, double h)
    : cols(int(std::ceil(w / res)) + 1), rows(int(std::ceil(h / res)) + 1), cells(cols * rows, 0) {
}
int Map::occupied() const {
    return int(std::count(cells.begin(), cells.end(), 1));
}
bool Map::free(Vec p, double r) const {
    int x = int(std::round(p.x / res)), y = int(std::round(p.y / res)), n = int(std::ceil(r / res));
    if (x - n < 0 || y - n < 0 || x + n >= cols || y + n >= rows) return false;
    for (int j = y - n; j <= y + n; ++j)
        for (int i = x - n; i <= x + n; ++i)
            if (cells[j * cols + i] && sq(p.x - i * res) + sq(p.y - j * res) < sq(r)) return false;
    return true;
}
void Map::merge(Feature f) {
    bool horizontal = f.half.x > 0;
    for (auto it = surfaces.begin(); it != surfaces.end();) {
        auto& a = *it;
        if (horizontal != (a.half.x > 0) ||
            std::abs(a.center.x - f.center.x) > a.half.x + f.half.x + (horizontal ? .055 : 1e-6) ||
            std::abs(a.center.y - f.center.y) > a.half.y + f.half.y + (horizontal ? 1e-6 : .055)) {
            ++it;
            continue;
        }
        f = rect(std::min(a.center.x - a.half.x, f.center.x - f.half.x),
                 std::min(a.center.y - a.half.y, f.center.y - f.half.y),
                 std::max(a.center.x + a.half.x, f.center.x + f.half.x),
                 std::max(a.center.y + a.half.y, f.center.y + f.half.y));
        if (horizontal)
            f.half.y = 0;
        else
            f.half.x = 0;
        it = surfaces.erase(it);
    }
    surfaces.push_back(f);
}
void Map::fuse(const Scan& s) {
    for (int i = 0; i < Scan::beams; ++i) {
        if (s.ranges[i] >= Scan::range) continue;
        Vec p = s.endpoint(i);
        int x = int(std::round(p.x / res)), y = int(std::round(p.y / res));
        if (x >= 0 && y >= 0 && x < cols && y < rows) cells[y * cols + x] = 1;
        int j = (i + 1) % Scan::beams;
        if (s.ranges[j] >= Scan::range) continue;
        Vec b = s.endpoint(j), delta = b - p;
        if (delta.norm() > .22) continue; // occlusion boundary
        if (std::abs(delta.x) < 1e-7)
            merge({(p + b) * .5, {0, std::abs(delta.y) / 2}});
        else if (std::abs(delta.y) < 1e-7)
            merge({(p + b) * .5, {std::abs(delta.x) / 2, 0}});
    }
}
Map survey(const World& w) {
    Map map(w.width, w.height);
    // Static prior like Sec. IV-C. Truth is used by the simulator only to
    // place survey poses in free space and compute occluded first returns.
    for (double x = .37; x < w.width; x += .74)
        for (double y = .32; y < w.height; y += .64) {
            Vec p{x, y};
            bool valid = std::all_of(w.truth.begin(), w.truth.end(),
                                     [&](auto f) { return f.distance(p) > .12; });
            if (valid) map.fuse(scan(w, p, 0));
        }
    return map;
}
} // namespace guide
