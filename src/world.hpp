#pragma once
#include "model.hpp"

namespace guide {
struct World {
    double width, height;
    State start, goal;
    Features truth;
    bool indoor;
    bool junction = false;
};
World localScene();
World junctionScene();
World corridorScene();

struct Scan {
    static constexpr int beams = 720;
    static constexpr double range = 4.5;
    Vec origin;
    double yaw;
    std::array<double, beams> ranges{};
    Vec endpoint(int i) const { return origin + unit(yaw + i * (2 * pi / beams)) * ranges[i]; }
};
Scan scan(const World& world, Vec origin, double yaw);

// Occupied cells come from LiDAR endpoints. The continuous representation
// retains straight observed surfaces for the nonlinear distance constraints.
class Map {
    int cols, rows;
    std::vector<unsigned char> cells;
    void merge(Feature f);

  public:
    static constexpr double res = .04;
    Features surfaces;
    Map(double w, double h);
    void fuse(const Scan&);
    bool free(Vec p, double radius) const;
    int occupied() const;
};
Map survey(const World&);
std::vector<State> globalPlan(const Map&, State start, State goal);
} // namespace guide
