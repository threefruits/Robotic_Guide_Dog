#pragma once
#include "world.hpp"
#include <string>

namespace guide {
// The two later experiments have different attachment and sensing models.
// Keep the two body positions explicit in the shared record.
struct Sample {
    double t = 0;
    Vec h, d;
    double yaw = 0;
    std::string mode;
    double force = 0, length = 0, robotGap = 100, humanGap = 100;
    Vec command;
    double omega = 0;
    double doorAngle = 0;
    bool handle = false, guideHeld = true;
    Vec guideTip;
    Vec estimate;
    double setpoint = 0, restLength = 0;
};
struct Prediction {
    double t, cost;
    int feasible, attempts;
    std::vector<Sample> nodes;
};
struct Experiment {
    std::string name;
    World world{};
    std::vector<Vec> route;
    std::vector<Sample> frames;
    std::vector<Prediction> plans;
    std::vector<Scan> scans;
    std::vector<double> scanTimes;
    bool reached = false;
    double rd = cfg::robot_radius, rh = cfg::human_radius, offset = 0, rear = 0;
    Vec goal, hinge;
    double panel = 0, margin = cfg::margin;
    std::string metrics;
};
} // namespace guide
