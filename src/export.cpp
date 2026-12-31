#include "simulation.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>

namespace guide {
namespace fs = std::filesystem;
namespace {
std::ofstream openFile(const fs::path& p) {
    std::ofstream f;
    f.exceptions(std::ios::failbit | std::ios::badbit);
    f.open(p);
    f << std::fixed << std::setprecision(9);
    return f;
}

void pose(std::ostream& out, State q) {
    out << q.r.x << ',' << q.r.y << ',' << q.theta << ',' << q.phi << ',' << q.length;
}

std::ofstream openLidar(const fs::path& dir) {
    auto file = openFile(dir / "lidar.csv");
    file << "time_s,x_m,y_m,theta_rad";
    for (int i = 0; i < Scan::beams; ++i)
        file << ",r" << i;
    file << '\n';
    return file;
}

void writeScan(std::ostream& file, double time, const Scan& scan) {
    file << time << ',' << scan.origin.x << ',' << scan.origin.y << ',' << scan.yaw;
    for (double range : scan.ranges)
        file << ',' << range;
    file << '\n';
}

// Only static geometry belongs here. The trajectories, predictions and scans
// are stored once, in the same CSV files used for quantitative analysis.
void writeScene(const fs::path& dir, const World& w, const Experiment* experiment = nullptr) {
    auto file = openFile(dir / "scene.json");
    const auto goal = experiment ? experiment->goal : w.goal.r;
    file << "{\n  \"width_m\": " << w.width << ", \"height_m\": " << w.height << ",\n  \"goal_m\": ["
         << goal.x << ", " << goal.y << "],"
         << "\n  \"robot_radius_m\": " << (experiment ? experiment->rd : cfg::robot_radius)
         << ", \"human_radius_m\": " << (experiment ? experiment->rh : cfg::human_radius)
         << ",\n  \"margin_m\": " << (experiment ? experiment->margin : cfg::margin)
         << ", \"lidar_range_m\": " << Scan::range;
    if (!experiment) {
        file << ",\n  \"leash_m\": " << cfg::leash << ", \"threshold_N\": " << cfg::threshold;
    } else if (experiment->panel > 0) {
        file << ",\n  \"hinge_m\": [" << experiment->hinge.x << ", " << experiment->hinge.y
             << "], \"panel_m\": " << experiment->panel;
    } else {
        file << ",\n  \"rear_m\": " << experiment->rear << ", \"disk_offset_m\": " << experiment->offset
             << ", \"threshold_N\": " << comfort::param::Fth;
    }
    file << ",\n  \"obstacles\": [";
    for (size_t i = 0; i < w.truth.size(); ++i) {
        const auto& o = w.truth[i];
        if (i) file << ',';
        file << "\n    {\"center_m\": [" << o.center.x << ", " << o.center.y << "]";
        if (o.radius > 0)
            file << ", \"radius_m\": " << o.radius;
        else
            file << ", \"half_size_m\": [" << o.half.x << ", " << o.half.y << "]";
        file << '}';
    }
    file << "\n  ]\n}\n";
}

const char* scene(const World& w) {
    if (w.junction) return "junction";
    return w.indoor ? "corridor" : "local";
}
} // namespace

void exportRun(const Run& r, const fs::path& base) {
    const World& w = r.world;
    const auto dir = base / "geometric" / scene(w);
    fs::create_directories(dir);
    writeScene(dir, w);
    auto history = openFile(dir / "trajectory.csv"), controls = openFile(dir / "plans.csv");
    auto stats = openFile(dir / "summary.json");
    auto lidar = openLidar(dir);
    auto events = openFile(dir / "events.csv");
    events << "time_s,mode\n";
    history << "time_s,x_m,y_m,theta_rad,phi_rad,length_m,human_x_m,human_y_m,robot_gap_m,human_gap_m,"
               "action\n";
    controls << "action,start_s,dt_s,node,x_m,y_m,theta_rad,phi_rad,length_m,target_x,target_y,target_"
                "theta,target_phi,target_length,"
                "modes,status,feasible,attempted,cost,solve_ms,taut,vx_body,vy_body,omega,"
                "force_N,projected_mps,force_min_N,force_max_N\n";
    if (!r.route.empty()) {
        auto path = openFile(dir / "waypoints.csv");
        path << "x_m,y_m,theta_rad,phi_rad,length_m\n";
        for (auto& q : r.route) {
            pose(path, q);
            path << '\n';
        }
    }
    double minR = 100, minH = 100, lowest = 100, slack = 0, slackMotion = 0;
    double travelR = 0, travelH = 0;
    int switches = 0;
    State prev = w.start;
    for (size_t idx = 0; idx < r.actions.size(); ++idx) {
        const auto& a = r.actions[idx];
        const auto& p = a.plan;
        if (!p.u[0].taut) slack += p.dt;
        if (!idx || r.actions[idx - 1].plan.u[0].taut != p.u[0].taut) {
            if (idx) ++switches;
            events << a.time << ',' << (p.u[0].taut ? "Taut" : "Slack") << '\n';
        }
        for (int k = 0; k <= cfg::N; ++k) {
            controls << idx << ',' << a.time << ',' << p.dt << ',' << k << ',';
            pose(controls, p.q[k]);
            controls << ',';
            pose(controls, a.target);
            controls << ',' << p.modes() << ',' << p.status << ',' << p.feasible << ',' << p.attempted
                     << ',' << p.cost << ',' << a.wallMs;
            if (k < cfg::N) {
                auto u = p.u[k];
                double v = projected(p.q[k], u.v), mean = meanForce(v);
                controls << ',' << int(u.taut) << ',' << u.v.x << ',' << u.v.y << ',' << u.w << ','
                         << u.force << ',' << v << ',' << mean - cfg::sigma << ',' << mean + cfg::sigma;
            } else
                controls << ",,,,,,,,";
            controls << '\n';
        }
    }
    for (const auto& f : r.frames) {
        auto q = f.q;
        auto h = q.human();
        minR = std::min(minR, f.robotGap);
        minH = std::min(minH, f.humanGap);
        lowest = std::min(lowest, q.length);
        travelR += (q.r - prev.r).norm();
        travelH += (h - prev.human()).norm();
        if (!r.actions.empty() && !r.actions.at(f.step).plan.u[0].taut)
            slackMotion += (h - prev.human()).norm();
        prev = q;
        history << f.time << ',';
        pose(history, q);
        history << ',' << h.x << ',' << h.y << ',' << f.robotGap << ',' << f.humanGap << ',' << f.step
                << '\n';
    }
    // Export a 10 Hz sensor stream as well as the exact scans used for MPC.
    double next = 0;
    for (size_t i = 0; i < r.frames.size(); ++i) {
        auto& f = r.frames[i];
        bool decision = i == 0 || (i + 1 < r.frames.size() && r.frames[i + 1].step != f.step);
        if (f.time + 1e-8 < next && !decision && i + 1 < r.frames.size()) continue;
        if (f.time + 1e-8 >= next) next += .1;
        auto s = (decision && !r.actions.empty()) ? r.actions[i == 0 ? 0 : f.step + 1].lidar
                                                  : scan(w, f.q.r, f.q.theta);
        writeScan(lidar, f.time, s);
    }
    double error = (prev.r - w.goal.r).norm(), humanError = (prev.human() - w.goal.human()).norm();
    double time = r.frames.back().time;
    stats << std::defaultfloat << std::setprecision(10) << "{\n  \"scene\": \"" << scene(w)
          << "\",\n  \"reached\": " << (r.reached ? "true" : "false") << ",\n  \"duration_s\": " << time
          << ",\n  \"goal_error_m\": " << error << ",\n  \"human_goal_error_m\": " << humanError
          << ",\n  \"min_robot_clearance_m\": " << minR << ",\n  \"min_human_clearance_m\": " << minH
          << ",\n  \"robot_travel_m\": " << travelR << ",\n  \"human_travel_m\": " << travelH
          << ",\n  \"min_length_m\": " << lowest << ",\n  \"slack_s\": " << slack
          << ",\n  \"human_travel_while_slack_m\": " << slackMotion
          << ",\n  \"mode_switches\": " << switches << ",\n  \"applied_controls\": " << r.actions.size()
          << ",\n  \"waypoints\": " << r.route.size() << ",\n  \"occupied_cells\": " << r.cells
          << "\n}";
    stats << '\n';
    std::cout << std::fixed << std::setprecision(3) << scene(w) << ' '
              << (r.reached ? "reached" : "stopped") << " at " << time << " s, goal error " << error
              << " m, minimum robot / human gaps " << minR << " / " << minH << " m, " << switches
              << (switches == 1 ? " mode change\n" : " mode changes\n");
}

void exportRun(const Experiment& e, const fs::path& base) {
    const auto dir = base / "experiments" / e.name;
    fs::create_directories(dir);
    writeScene(dir, e.world, &e);
    auto history = openFile(dir / "trajectory.csv"), plans = openFile(dir / "plans.csv");
    auto stats = openFile(dir / "summary.json"), path = openFile(dir / "waypoints.csv");
    auto events = openFile(dir / "events.csv"), lidar = openLidar(dir);
    bool door = e.name == "door";
    history << "time_s,robot_x_m,robot_y_m,yaw_rad,human_x_m,human_y_m,mode,length_m,force_N,robot_gap_"
               "m,human_gap_m,"
               "vx_body,vy_body,omega_rad_s,"
            << (door ? "door_angle_rad,door_handle_held,guide_held,guide_tip_x_m,guide_tip_y_m"
                     : "setpoint_N,rest_length_m,ukf_human_x_m,ukf_human_y_m")
            << '\n';
    plans << "start_s,node,cost,feasible,attempts,mode,robot_x_m,robot_y_m,yaw_rad,human_x_m,human_y_m,"
             "length_m,force_N\n";
    path << "x_m,y_m\n";
    events << "time_s,mode\n";
    for (const auto& p : e.route)
        path << p.x << ',' << p.y << '\n';
    for (const auto& plan : e.plans) {
        int k = 0;
        for (const auto& s : plan.nodes) {
            plans << plan.t << ',' << k++ << ',' << plan.cost << ',' << plan.feasible << ','
                  << plan.attempts << ',' << s.mode << ',' << s.d.x << ',' << s.d.y << ',' << s.yaw
                  << ',' << s.h.x << ',' << s.h.y << ',' << s.length << ',' << s.force << '\n';
        }
    }
    int switches = -1;
    std::string mode;
    double minR = 1e3, minH = 1e3;
    for (const auto& s : e.frames) {
        if (mode != s.mode) {
            mode = s.mode;
            ++switches;
            events << s.t << ',' << mode << '\n';
        }
        minR = std::min(minR, s.robotGap);
        minH = std::min(minH, s.humanGap);
        history << s.t << ',' << s.d.x << ',' << s.d.y << ',' << s.yaw << ',' << s.h.x << ',' << s.h.y
                << ',' << s.mode << ',' << s.length << ',' << s.force << ',' << s.robotGap << ','
                << s.humanGap << ',' << s.command.x << ',' << s.command.y << ',' << s.omega << ',';
        if (door)
            history << s.doorAngle << ',' << int(s.handle) << ',' << int(s.guideHeld) << ','
                    << s.guideTip.x << ',' << s.guideTip.y;
        else
            history << s.setpoint << ',' << s.restLength << ',' << s.estimate.x << ',' << s.estimate.y;
        history << '\n';
    }
    for (size_t i = 0; i < e.scans.size(); ++i)
        writeScan(lidar, e.scanTimes.at(i), e.scans[i]);
    const auto& last = e.frames.back();
    double error = ((door ? last.d : last.h) - e.goal).norm();
    stats << std::defaultfloat << std::setprecision(10) << "{\n  \"scene\": \"" << e.name
          << "\",\n  \"reached\": " << (e.reached ? "true" : "false")
          << ",\n  \"duration_s\": " << last.t << ", \"goal_body\": \"" << (door ? "robot" : "human")
          << "\", \"goal_error_m\": " << error << ",\n  \"min_robot_clearance_m\": " << minR
          << ", \"min_human_clearance_m\": " << minH << ",\n  \"mode_switches\": " << switches
          << ", \"plans\": " << e.plans.size() << e.metrics << "\n}";
    stats << '\n';
    std::cout << std::fixed << std::setprecision(3) << e.name << ' '
              << (e.reached ? "reached" : "stopped") << " at " << last.t << " s, goal error " << error
              << " m, minimum robot / human gaps " << minR << " / " << minH << " m, " << switches
              << " transitions\n";
}
} // namespace guide
