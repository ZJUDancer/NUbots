#include "Body.hpp"

#include <bitset>
#include <fmt/format.h>

#include "utility/math/euler.hpp"
#include "utility/platform/RawSensors.hpp"

namespace module::platform::rcss {
    using Eigen::AngleAxisd;
    using Eigen::Isometry3d;
    using Eigen::Vector3d;
    using utility::input::ServoID;
    using utility::platform::get_raw_servo;

    // BoosterLowCmd SERIAL order, distinct from the native Sensors::servo indices.
    struct Joint {
        const char* sensor;
        const char* motor;
        ServoID::Value id;
    };
    constexpr Joint joints[] = {
        {"q_hj1", "he1", ServoID::HEAD_YAW},           {"q_hj2", "he2", ServoID::HEAD_PITCH},
        {"q_laj1", "lae1", ServoID::L_SHOULDER_PITCH}, {"q_laj2", "lae2", ServoID::L_SHOULDER_ROLL},
        {"q_laj3", "lae3", ServoID::L_ELBOW},          {"q_laj4", "lae4", ServoID::L_ELBOW_YAW},
        {"q_raj1", "rae1", ServoID::R_SHOULDER_PITCH}, {"q_raj2", "rae2", ServoID::R_SHOULDER_ROLL},
        {"q_raj3", "rae3", ServoID::R_ELBOW},          {"q_raj4", "rae4", ServoID::R_ELBOW_YAW},
        {"q_llj1", "lle1", ServoID::L_HIP_PITCH},      {"q_llj2", "lle2", ServoID::L_HIP_ROLL},
        {"q_llj3", "lle3", ServoID::L_HIP_YAW},        {"q_llj4", "lle4", ServoID::L_KNEE},
        {"q_llj5", "lle5", ServoID::L_ANKLE_PITCH},    {"q_llj6", "lle6", ServoID::L_ANKLE_ROLL},
        {"q_rlj1", "rle1", ServoID::R_HIP_PITCH},      {"q_rlj2", "rle2", ServoID::R_HIP_ROLL},
        {"q_rlj3", "rle3", ServoID::R_HIP_YAW},        {"q_rlj4", "rle4", ServoID::R_KNEE},
        {"q_rlj5", "rle5", ServoID::R_ANKLE_PITCH},    {"q_rlj6", "rle6", ServoID::R_ANKLE_ROLL}};
    constexpr double rad = M_PI / 180.0;

    Body::Body(const Node& frame) {
        const auto vec = [](const Node& n) { return Vector3d(n.number(), n.number(1), n.number(2)); };
        position       = vec(frame.require("pos").require("p"));
        const auto& q  = frame.require("quat").require("q");
        Eigen::Quaterniond quat(q.number(), q.number(1), q.number(2), q.number(3));
        if (quat.norm() < 1e-6 || !std::isfinite(quat.norm()))
            throw std::runtime_error("invalid torso quaternion");
        rpy               = utility::math::euler::mat_to_rpy_intrinsic(quat.normalized().toRotationMatrix());
        raw.accelerometer = vec(frame.require("ACC").require("a")).cast<float>();
        raw.gyroscope     = (vec(frame.require("GYR").require("rt")) * rad).cast<float>();

        std::bitset<std::size(joints)> seen;
        for (const auto& n : frame.children) {
            if (n.name != "HJ")
                continue;
            const auto& name = n.require("n").value();
            const auto* joint =
                std::find_if(std::begin(joints), std::end(joints), [&](const Joint& j) { return name == j.sensor; });
            if (joint == std::end(joints) || seen.test(joint - joints))
                throw std::runtime_error("bad HJ " + name);
            seen.set(joint - joints);
            auto& servo            = get_raw_servo(joint->id, raw);
            servo.present_position = n.require("ax").number() * rad;
            servo.present_velocity = n.require("vx").number() * rad;
            servo.torque_enabled   = true;
        }
        if (!seen.all())
            throw std::runtime_error("incomplete K1 feedback");
    }

    message::input::Sensors Odometry::update(Body& body, double dt) {
        auto& raw = body.raw;
        if (!initialised)
            initial_yaw = body.rpy.z();
        // Relative IMU heading only. The SRIF finds the field transform from landmarks.
        Vector3d attitude = body.rpy;
        attitude.z()      = std::remainder(attitude.z() - initial_yaw, 2 * M_PI);
        raw.imu_rpy       = attitude.cast<float>();
        Isometry3d Hwt    = Isometry3d::Identity();
        Hwt.linear()      = utility::math::euler::rpy_intrinsic_to_mat(attitude);
        const auto angle  = [&](unsigned i) { return double(get_raw_servo(joints[i].id, raw).present_position); };

        // K1/robot.xml serial chain. In the absence of foot switches, take the lower
        // sole as planted and integrate its opposite displacement in odometry axes.
        std::array<Vector3d, 2> current;
        for (int i = 0; i < 2; ++i) {
            const int sign  = i == 0 ? 1 : -1;
            const int leg   = 10 + 6 * i;
            Isometry3d foot = Hwt;
            foot.translate(Vector3d(0, sign * 0.096, -0.077)).rotate(AngleAxisd(angle(leg), Vector3d::UnitY()));
            foot.translate(Vector3d(0, 0, -0.026)).rotate(AngleAxisd(angle(leg + 1), Vector3d::UnitX()));
            foot.translate(Vector3d(0.012, 0, -0.0485)).rotate(AngleAxisd(angle(leg + 2), Vector3d::UnitZ()));
            foot.translate(Vector3d(-0.014, 0, -0.117)).rotate(AngleAxisd(angle(leg + 3), Vector3d::UnitY()));
            foot.translate(Vector3d(0.00019706, sign * 0.0002, -0.24519))
                .rotate(AngleAxisd(angle(leg + 4), Vector3d::UnitY()))
                .rotate(AngleAxisd(angle(leg + 5), Vector3d::UnitX()));
            // Ankle to lowest vertex of the K1 collision mesh at zero angles.
            current[i] = foot * Vector3d(0, 0, -0.038234);
        }
        const int support       = current[0].z() < current[1].z() ? 0 : 1;
        const Vector3d previous = torso;
        if (initialised)
            torso += feet[support] - current[support];
        torso.z()         = -current[support].z();
        feet              = current;
        Hwt.translation() = torso;
        Isometry3d Hwr    = Isometry3d::Identity();
        Hwr.translate(Vector3d(torso.x(), torso.y(), 0)).rotate(AngleAxisd(attitude.z(), Vector3d::UnitZ()));
        Isometry3d Hwc = Hwt;
        Hwc.translate(Vector3d(0.0056, 0, 0.2149))
            .rotate(AngleAxisd(angle(0), Vector3d::UnitZ()))
            .translate(Vector3d(0, 0, 0.033))
            .rotate(AngleAxisd(angle(1), Vector3d::UnitY()))
            .translate(Vector3d(0.0601, 0.0351, 0.0928));

        message::input::Sensors s;
        s.timestamp = raw.timestamp;
        s.Htw       = Hwt.inverse();
        s.Hrw       = Hwr.inverse();
        s.Hcw       = Hwc.inverse();
        s.vTw       = Vector3d::Zero();
        if (initialised && dt > 0)
            s.vTw = (torso - previous) / dt;
        initialised     = true;
        s.gyroscope     = raw.gyroscope.cast<double>();
        s.accelerometer = raw.accelerometer.cast<double>();
        for (unsigned id = 0; id < std::size(joints); ++id) {
            const auto& servo = get_raw_servo(id, raw);
            s.servo.emplace_back(0, id, true, servo.present_position, servo.present_velocity);
        }
        return s;
    }

    std::string motors(const message::booster::BoosterLowCmd& command) {
        using Cmd = message::booster::BoosterLowCmd;
        if (command.cmd_type != Cmd::CmdType::SERIAL || command.motor_cmd.size() != std::size(joints)) {
            throw std::runtime_error("expected K1 SERIAL motor command");
        }
        std::string out;
        for (size_t i = 0; i < std::size(joints); ++i) {
            const auto& m = command.motor_cmd[i];
            if (!std::isfinite(m.q + m.dq + m.kp + m.kd + m.tau))
                throw std::runtime_error("non-finite motor command");
            out += m.mode == 0 ? fmt::format("({} 0 0 0 0 0)", joints[i].motor)
                               : fmt::format("({} {:.6f} {:.6f} {} {} {})",
                                             joints[i].motor,
                                             m.q / rad,
                                             m.dq / rad,
                                             m.kp,
                                             m.kd,
                                             m.tau);
        }
        return out;
    }
}  // namespace module::platform::rcss
