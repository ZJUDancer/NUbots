#include "Vision.hpp"

#include <bit>
#include <cstring>

#include "utility/vision/fourcc.hpp"

namespace module::platform::rcss {
    using Eigen::Vector3d;

    static Vector3d polar(const Node& pol) {
        const double distance = pol.number();
        const double az       = pol.number(1) * M_PI / 180;
        const double el       = pol.number(2) * M_PI / 180;
        return distance * Vector3d(std::cos(az) * std::cos(el), std::sin(az) * std::cos(el), std::sin(el));
    }

    Detections::Detections(const Node& see, const message::input::Sensors& sensors, unsigned team, unsigned player) {
        balls.timestamp = robots.timestamp = boxes.timestamp = sensors.timestamp;
        balls.Hcw = robots.Hcw = boxes.Hcw = sensors.Hcw;
        const Eigen::Isometry3d Hcw(sensors.Hcw);
        const auto Hwc = Hcw.inverse();
        for (const auto& obj : see.children) {
            if (obj.name == "P" && obj.find("team")) {
                if (obj.require("team").integer() == team && obj.require("id").integer() == player)
                    continue;
                Vector3d centre = Vector3d::Zero();
                unsigned count  = 0;
                for (const auto& marker : obj.children) {
                    if (const auto* pol = marker.find("pol")) {
                        centre += Hwc * polar(*pol);
                        ++count;
                    }
                }
                if (count) {
                    centre /= count;
                    centre.z()                        = 0;
                    robots.robots.emplace_back().rRCc = Hcw * centre;
                }
                continue;
            }
            if (!obj.find("pol"))
                continue;
            const Vector3d point = polar(obj.require("pol"));
            if (point.norm() < 1e-6)
                continue;
            if (obj.name == "B") {
                if (!balls.balls.empty() && balls.balls.front().measurements.front().rBCc.norm() <= point.norm())
                    continue;
                balls.balls.clear();
                auto& ball  = balls.balls.emplace_back();
                ball.uBCc   = point.normalized();
                ball.radius = std::sqrt(std::max(0.0, 1 - std::pow(0.0947 / point.norm(), 2)));
                auto& m     = ball.measurements.emplace_back();
                m.type      = message::vision::Ball::MeasurementType::UNKNOWN;
                m.rBCc      = point;
            }
            else if (obj.name == "L" || obj.name == "T" || obj.name == "X" || obj.name == "P") {
                // SRIF uses the normalized sum of four corner rays. A point detection
                // has no extent. G marks the crossbar ends, not the required post bases.
                auto& box      = boxes.bounding_boxes.emplace_back();
                box.name       = obj.name == "P" ? "PenaltyPoint" : obj.name + "Cross";
                box.confidence = 1;
                box.corners.assign(4, point.normalized());
            }
        }
    }

    template <typename T>
    static T read_le(const std::string& data, size_t offset) {
        static_assert(std::endian::native == std::endian::little);
        T value;
        std::memcpy(&value, data.data() + offset, sizeof(T));
        return value;
    }

    CameraFrame::CameraFrame(const Node& announcement, const std::string& packet) {
        if (packet.size() < 56 || !packet.starts_with("RGBD") || packet[4] != 1 || packet[5] != 1) {
            throw std::runtime_error("expected RGBD v1 RGB-only packet");
        }
        const auto offset = read_le<uint16_t>(packet, 6);
        capture           = read_le<double>(packet, 8);
        const auto width  = read_le<uint16_t>(packet, 20);
        const auto height = read_le<uint16_t>(packet, 22);
        const auto fx     = read_le<float>(packet, 24);
        const auto fy     = read_le<float>(packet, 28);
        const auto cx     = read_le<float>(packet, 32);
        const auto cy     = read_le<float>(packet, 36);
        const auto bytes  = size_t(width) * height * 3;
        if (!width || !height || !std::isfinite(capture) || !std::isfinite(fx + fy + cx + cy) || fx <= 0
            || std::abs(fx - fy) > 0.01 || read_le<uint32_t>(packet, 16) != announcement.require("f").integer()
            || read_le<uint32_t>(packet, 44) != bytes || read_le<uint32_t>(packet, 48) != 0 || offset < 56
            || size_t(offset - 56) != read_le<uint32_t>(packet, 52) || packet.size() != offset + bytes
            || packet.substr(56, offset - 56) != announcement.require("n").value()) {
            throw std::runtime_error("bad RGBD metadata, intrinsics or plane lengths");
        }
        image.format            = utility::vision::fourcc("RGB8");
        image.name              = announcement.require("n").value();
        image.dimensions.x()    = width;
        image.dimensions.y()    = height;
        image.lens.projection   = message::input::Image::Lens::Projection::RECTILINEAR;
        image.lens.focal_length = fx / width;
        image.lens.fov          = 2 * std::atan(std::hypot(width, height) / (2 * fx));
        image.lens.centre       = {(0.5f * width - cx) / width, (0.5f * height - cy) / width};
        image.lens.k            = {0, 0};
        image.data.assign(packet.begin() + offset, packet.end());
    }
}  // namespace module::platform::rcss
