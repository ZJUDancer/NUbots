#pragma once
#include <Eigen/Core>
#include <nuclear>

#include "Protocol.hpp"

#include "message/input/GameState.hpp"
#include "message/support/GlobalConfig.hpp"

namespace module::platform::rcss {
    struct Referee {
        message::input::GameState state;
        bool home = false;
        std::string half;
        Referee(const Node& gs,
                const std::string& team,
                const message::support::GlobalConfig& config,
                NUClear::clock::time_point now);
    };

    struct Placement {
        std::string half;
        double sent    = -1;
        bool confirmed = false;
        std::string update(const Referee& referee, double time, const Eigen::Vector3d& position, double yaw);
    };
}  // namespace module::platform::rcss
