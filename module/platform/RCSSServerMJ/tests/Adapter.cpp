#include <catch2/catch_test_macros.hpp>
#include <cstring>

#include "Body.hpp"
#include "Referee.hpp"
#include "Vision.hpp"

using namespace module::platform::rcss;

TEST_CASE("RCSS packets distinguish missing and empty vision", "[RCSSServerMJ]") {
    CHECK(parse("(time (now 1))").find("See") == nullptr);
    CHECK(parse("(See )").require("See").children.empty());
    CHECK_THROWS(parse("(time (now 1)"));
    CHECK_THROWS(parse("(time (now 1)))"));
    CHECK_THROWS(parse("(now nan)").require("now").number());
    CHECK_THROWS(parse("(error bad_init)"));
}

TEST_CASE("See preserves camera coordinates and distinguishes players and marks", "[RCSSServerMJ]") {
    message::input::Sensors sensors;
    sensors.Hcw      = Eigen::Isometry3d::Identity();
    const auto frame = parse(
        "(See (B (pol 2 30 0))(L (pol 1 0 0))(P (pol 2 0 0))"
        "(P (team 0)(id 1)(head (pol 1 0 0)))(P (team 1)(id 1)(head (pol 2 10 0))))");
    Detections d(frame.require("See"), sensors, 0, 1);
    REQUIRE(d.balls.balls.size() == 1);
    CHECK(d.balls.balls.front().measurements.front().rBCc.isApprox(Eigen::Vector3d(std::sqrt(3), 1, 0)));
    CHECK(d.robots.robots.size() == 1);
    REQUIRE(d.boxes.bounding_boxes.size() == 2);
    CHECK(d.boxes.bounding_boxes[0].name == "LCross");
    CHECK(d.boxes.bounding_boxes[1].name == "PenaltyPoint");
}

TEST_CASE("K1 joint order, units, release and measured odometry", "[RCSSServerMJ]") {
    std::string text = "(GYR (rt 0 0 90))(ACC (a 0 0 9.81))(quat (q 1 0 0 0))(pos (p 4 3 0.6))";
    CHECK_THROWS(Body(parse(text)));
    for (const auto* group : {"rl", "ll", "ra", "la", "h"}) {
        for (int i = group[0] == 'h' ? 2 : group[1] == 'a' ? 4 : 6; i > 0; --i) {
            const auto name = std::string(group) + "j" + std::to_string(i);
            text += "(HJ (n q_" + name + ")(ax " + (name == "hj1" ? "30" : "0") + ")(vx -90))";
        }
    }
    Body body(parse(text));
    CHECK(std::abs(body.raw.servo.head_pan.present_position - M_PI / 6) < 1e-6);
    CHECK(std::abs(body.raw.servo.r_knee.present_velocity + M_PI_2) < 1e-6);
    CHECK(std::abs(body.raw.gyroscope.z() - M_PI_2) < 1e-6);
    Odometry odo;
    const auto first = odo.update(body, 0.02);
    body.position.setZero();
    const auto next = odo.update(body, 0.02);
    CHECK(first.Htw.matrix().isApprox(next.Htw.matrix()));
    CHECK(next.vTw.isZero());
    CHECK_THROWS(Body(parse(text + "(HJ (n q_hj1)(ax 1)(vx 0))")));

    message::booster::BoosterLowCmd command;
    command.cmd_type = message::booster::BoosterLowCmd::CmdType::SERIAL;
    command.motor_cmd.resize(22);
    auto& knee       = command.motor_cmd[13];
    knee.mode        = 1;
    knee.q           = M_PI_2;
    knee.kp          = 30;
    const auto reply = parse(motors(command));
    CHECK(reply.children.size() == 22);
    CHECK(reply.require("lle4").children.size() == 5);
    CHECK(std::abs(reply.require("lle4").number() - 90) < 1e-4);
    CHECK(reply.require("lle4").number(2) == 30);
    CHECK(reply.require("rle4").number(2) == 0);
    knee.q = NAN;
    CHECK_THROWS(motors(command));
}

TEST_CASE("RCSS authenticates frame ID, camera name and RGB plane length", "[RCSSServerMJ]") {
    const auto frame = parse("(RGBD (n rgbd)(f 12))");
    const auto& a    = frame.require("RGBD");
    std::string packet(56, '\0');
    auto write = [&](size_t offset, auto value) { std::memcpy(packet.data() + offset, &value, sizeof(value)); };
    packet.replace(0, 4, "RGBD");
    packet[4] = packet[5] = 1;
    write(6, uint16_t(60));
    write(8, 1.25);
    write(16, uint32_t(12));
    write(20, uint16_t(2));
    write(22, uint16_t(2));
    write(24, 1.0f);
    write(28, 1.0f);
    write(44, uint32_t(12));
    write(52, uint32_t(4));
    packet += "rgbd0123456789ab";
    CameraFrame rgb(a, packet);
    CHECK(rgb.capture == 1.25);
    CHECK(rgb.image.data.size() == 12);
    CHECK_THROWS(CameraFrame(a, packet.substr(0, 71)));
    packet[56] = 'x';
    CHECK_THROWS(CameraFrame(a, packet));
    packet[56] = 'r';
    packet[16] = 13;
    CHECK_THROWS(CameraFrame(a, packet));
}

TEST_CASE("Beam once per half using GS order, never after kickoff", "[RCSSServerMJ]") {
    const auto frame = parse(
        "(GS (gp first_half)(s initial)(rt 600)(kt Blue)"
        "(TI (n Blue)(gk 1)(s 0)(RI (id 1)))"
        "(TI (n Red)(gk 1)(s 0)(RI (id 1)(p motion_in_set 0))))");
    Referee ref(frame.require("GS"), "Red", {1, 42}, NUClear::clock::now());
    CHECK_FALSE(ref.state.our_kick_off);
    CHECK(ref.state.self.penalty_reason == message::input::GameState::PenaltyReason::MOTION_IN_SET);
    Placement placement;
    const Eigen::Vector3d target(6.025, -4.475, 0.537);
    CHECK(placement.update(ref, 1, target, M_PI_2) == "(beam -6.025 -4.475 -90)");
    CHECK_FALSE(placement.confirmed);
    CHECK(placement.update(ref, 1.02, target, M_PI_2).empty());
    CHECK(placement.confirmed);
    ref.half             = "second_half";
    ref.state.first_half = false;
    CHECK(placement.update(ref, 2, target, M_PI_2) == "(beam -6.025 4.475 -90)");
    ref.state.phase = message::input::GameState::Phase::READY;
    CHECK_THROWS(placement.update(ref, 2.02, target, M_PI_2));
    Placement late;
    CHECK(late.update(ref, 2.02, target, M_PI_2).empty());
    CHECK(late.confirmed);
}
