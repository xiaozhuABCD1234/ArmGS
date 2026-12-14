#include "armgs/sim/simulator.hpp"
#include "armgs/sim/server.hpp"
#include <nlohmann/json.hpp>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <thread>

using namespace armgs::sim;

static void usage() {
    std::cout << "armgs_sim --auto [--out datasets] [--model sim/model/scene.xml] [--handeye FILE] [--scene FILE]\n"
                 "armgs_sim --serve [--port 8765] [--host 127.0.0.1] [--web-dir web/dist] ...\n";
}

int main(int argc, char **argv) {
    SimOptions opt;
    ServerOptions server_options;
    std::string mode = "serve";
    std::vector<std::string> args(argv + 1, argv + argc);
    for (size_t i = 0; i < args.size(); ++i) {
        const auto &a = args[i];
        if (a == "--auto") mode = "auto";
        else if (a == "--serve") mode = "serve";
        else if (a == "--help" || a == "-h") { usage(); return 0; }
        else if (a == "--out" && i + 1 < args.size()) opt.datasets_dir = args[++i];
        else if (a == "--model" && i + 1 < args.size()) opt.model_path = args[++i];
        else if (a == "--handeye" && i + 1 < args.size()) opt.handeye_path = args[++i];
        else if (a == "--scene" && i + 1 < args.size()) opt.scene_path = args[++i];
        else if (a == "--port" && i + 1 < args.size()) server_options.port = std::stoi(args[++i]);
        else if (a == "--host" && i + 1 < args.size()) server_options.host = args[++i];
        else if (a == "--web-dir" && i + 1 < args.size()) server_options.web_dir = args[++i];
    }
    if (mode == "auto") {
        Simulator sim(opt);
        auto state = sim.state_json();
        std::cout << "plan valid=" << state["plan"]["valid"] << " views=" << state["plan"]["capture_count"]
                  << " waypoints=" << state["plan"]["waypoint_count"] << " error=" << state["plan"]["error"].get<std::string>() << "\n";
        const std::string err = sim.start();
        if (!err.empty()) { std::cerr << "start failed: " << err << "\n"; return 1; }
        const auto t0 = std::chrono::steady_clock::now();
        while (true) {
            sim.tick();
            auto s = sim.state_json();
            const auto m = s["sim"]["mode"].get<std::string>();
            if (m == "done" || m == "error") {
                std::cout << "mode=" << m << " stage=" << s["sim"]["stage"].get<std::string>()
                          << " message=" << s["sim"]["message"].get<std::string>() << "\n";
                if (m == "error") return 1;
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        std::cout << "dataset=" << sim.dataset_dir() << "\n";
        std::cout << "elapsed_s=" << std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() << "\n";
        return 0;
    }
    try {
        Simulator sim(opt);
        return run_server(sim, server_options);
    } catch (const std::exception &e) {
        std::cerr << "armgs_sim: " << e.what() << "\n";
        return 1;
    }
}
