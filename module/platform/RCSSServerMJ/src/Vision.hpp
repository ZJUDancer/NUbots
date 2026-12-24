#pragma once

#include <nuclear>

#include "Protocol.hpp"

#include "message/input/Image.hpp"
#include "message/input/Sensors.hpp"
#include "message/vision/Ball.hpp"
#include "message/vision/BoundingBoxes.hpp"
#include "message/vision/Robot.hpp"

namespace module::platform::rcss {
    struct Detections {
        message::vision::Balls balls;
        message::vision::Robots robots;
        message::vision::BoundingBoxes boxes;
        Detections(const Node& see, const message::input::Sensors& sensors, unsigned team, unsigned player);
    };

    struct CameraFrame {
        message::input::Image image;
        double capture;
        CameraFrame(const Node& announcement, const std::string& packet);
    };
}  // namespace module::platform::rcss
