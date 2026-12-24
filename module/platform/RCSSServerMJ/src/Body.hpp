#pragma once

#include <Eigen/Geometry>
#include <array>

#include "Protocol.hpp"

#include "message/booster/BoosterLowCmd.hpp"
#include "message/input/Sensors.hpp"

namespace module::platform::rcss {
    struct Body {
        message::platform::RawSensors raw;
        Eigen::Vector3d position;  // Placement checks and diagnostic logging only
        Eigen::Vector3d rpy;
        explicit Body(const Node& frame);
    };

    struct Odometry {
        Eigen::Vector3d torso = Eigen::Vector3d::Zero();
        std::array<Eigen::Vector3d, 2> feet;
        double initial_yaw = 0;
        bool initialised   = false;
        message::input::Sensors update(Body& body, double dt);
    };

    std::string motors(const message::booster::BoosterLowCmd& command);
}  // namespace module::platform::rcss
