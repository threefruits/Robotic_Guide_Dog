#pragma once
#include "experiment.hpp"
#include "local.hpp"
#include "world.hpp"
#include <filesystem>

namespace guide {
struct Step {
    double time, wallMs;
    State target;
    Plan plan;
    Scan lidar;
};
struct Frame {
    double time;
    State q;
    double robotGap, humanGap;
    int step;
};
struct Run {
    World world;
    std::vector<State> route;
    std::vector<Step> actions;
    std::vector<Frame> frames;
    bool reached = false;
    int cells = 0;
};
Run simulate(const World&, bool verbose);
void exportRun(const Run&, const std::filesystem::path&);
void exportRun(const Experiment&, const std::filesystem::path&);
} // namespace guide
