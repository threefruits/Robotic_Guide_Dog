#include "comfort.hpp"
#include "door.hpp"
#include "simulation.hpp"
#include <iostream>
#include <set>

int main(int argc, char** argv) try {
    using namespace guide;
    std::string scene = "all", subject = "H2";
    std::filesystem::path out = "output";
    bool verbose = false;
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        auto value = [&]() -> std::string {
            if (++i == argc) throw std::invalid_argument("Missing value after " + arg);
            return argv[i];
        };
        if (arg == "--scene")
            scene = value();
        else if (arg == "--subject")
            subject = value();
        else if (arg == "--out")
            out = value();
        else if (arg == "--verbose")
            verbose = true;
        else if (arg == "--help") {
            std::cout << "guide [--scene junction|local|corridor|comfort|door|both|all] "
                         "[--subject H1|H2] [--out DIR] [--verbose]\n";
            return 0;
        } else
            throw std::invalid_argument("Unknown option " + arg);
    }
    if (!std::set<std::string>{"all", "both", "junction", "local", "corridor", "comfort", "door"}.count(
            scene))
        throw std::invalid_argument("Invalid scene");
    if (subject != "H1" && subject != "H2") throw std::invalid_argument("Invalid calibration");
    bool reached = true;
    auto save = [&](const auto& result) {
        exportRun(result, out);
        reached = reached && result.reached;
    };
    auto use = [&](const std::string& which) { return scene == "all" || scene == which; };
    if (use("junction")) {
        std::cout << "Running tight junction..." << std::endl;
        save(simulate(junctionScene(), verbose));
    }
    if (use("local") || scene == "both") {
        std::cout << "Running local planning..." << std::endl;
        save(simulate(localScene(), verbose));
    }
    if (use("corridor") || scene == "both") {
        std::cout << "Running corridor planning..." << std::endl;
        save(simulate(corridorScene(), verbose));
    }
    if (use("comfort")) {
        std::cout << "Running traction planning and tracking..." << std::endl;
        save(comfort::simulate(verbose, subject == "H1" ? comfort::h1 : comfort::h2));
    }
    if (use("door")) {
        std::cout << "Running door passage..." << std::endl;
        save(door::simulate(verbose));
    }
    std::cout << "Saved results in " << std::filesystem::absolute(out) << '\n';
    return reached ? 0 : 2;
} catch (const std::exception& e) {
    std::cerr << "guide: " << e.what() << '\n';
    return 1;
}
