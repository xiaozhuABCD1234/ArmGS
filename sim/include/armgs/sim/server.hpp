#pragma once

#include "armgs/sim/simulator.hpp"
#include <string>

namespace armgs::sim {

struct ServerOptions {
    std::string host = "127.0.0.1";
    int port = 8765;
    std::string web_dir = "web/dist";
};

// Serves the static web host, the REST control API and Foxglove WebSocket
// topics on one port. Blocks until SIGINT/SIGTERM.
int run_server(Simulator &simulator, const ServerOptions &options);

} // namespace armgs::sim
