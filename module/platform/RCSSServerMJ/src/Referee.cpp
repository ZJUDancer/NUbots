#include "Referee.hpp"

#include <cctype>
#include <cmath>
#include <fmt/format.h>

namespace module::platform::rcss {
    using message::input::GameState;

    static std::string upper(std::string str) {
        for (auto& c : str)
            c = std::toupper(static_cast<unsigned char>(c));
        return str;
    }

    Referee::Referee(const Node& gs,
                     const std::string& team,
                     const message::support::GlobalConfig& config,
                     NUClear::clock::time_point now) {
        half             = gs.require("gp").value();
        state.first_half = half == "first_half" || half == "first_extra_half";
        state.phase      = GameState::Phase(upper(gs.require("s").value()));
        state.mode       = GameState::Mode::NORMAL;
        if (half == "penalty_shootout")
            state.mode = GameState::Mode::PENALTY_SHOOTOUT;
        else if (half.ends_with("extra_half"))
            state.mode = GameState::Mode::OVERTIME;
        if (const auto* sp = gs.find("sp")) {
            auto play = upper(sp->value());
            if (play == "DIRECT_FREE_KICK" || play == "INDIRECT_FREE_KICK" || play == "PENALTY_KICK") {
                play.erase(play.size() - 5, 1);
            }
            if (play != "KICK_OFF" && play != "NONE")
                state.mode = GameState::Mode(play);
        }
        state.stopped        = gs.find("stop") != nullptr;
        state.our_kick_off   = gs.find("kt") && gs.require("kt").value() == team;
        state.primary_time   = now + std::chrono::seconds(gs.require("rt").integer());
        state.secondary_time = now + std::chrono::seconds(gs.find("st") ? gs.require("st").integer() : 0);
        unsigned teams       = 0;
        for (const auto& ti : gs.children) {
            if (ti.name != "TI")
                continue;
            const bool own = ti.require("n").value() == team;
            if (own)
                home = teams == 0;
            auto& side       = own ? state.team : state.opponent;
            side.team_colour = teams++ == 0 ? GameState::TeamColour::BLUE : GameState::TeamColour::RED;
            side.team_id     = own ? config.team_id : 0;
            side.score       = ti.require("s").integer();
            for (const auto& ri : ti.children) {
                if (ri.name != "RI")
                    continue;
                auto& player  = side.players.emplace_back();
                player.id     = ri.require("id").integer();
                player.goalie = player.id == ti.require("gk").integer();
                if (const auto* penalty = ri.find("p")) {
                    const auto reason     = upper(penalty->value());
                    player.penalty_reason = GameState::PenaltyReason(reason == "PUSHING" ? "PLAYER_PUSHING" : reason);
                    player.unpenalised    = now + std::chrono::seconds(penalty->integer(1));
                }
                if (own && player.id == config.player_id)
                    state.self = player;
            }
        }
        if (teams != 2 || !state.self.id)
            throw std::runtime_error("player missing from GS");
    }

    std::string Placement::update(const Referee& referee, double time, const Eigen::Vector3d& position, double yaw) {
        const auto& game   = referee.state;
        const bool initial = game.phase == GameState::Phase::INITIAL && referee.half != "penalty_shootout";
        if (half != referee.half) {
            half      = referee.half;
            sent      = -1;
            confirmed = !initial;
        }
        if (confirmed)
            return {};
        if (!initial)
            throw std::runtime_error("Initial ended before placement");
        // Home starts left. Server mirrors x and adds pi to yaw on the right.
        const double side = referee.home == game.first_half ? 1 : -1;
        const double x    = -std::array{6.025, 4.025, 1.475, 1.475, 4.025}.at(game.self.id - 1);
        const double line = game.self.id <= 3 ? 1 : -1;
        const double y    = line * side * 4.475;
        if (sent < 0) {
            sent = time;
            return fmt::format("(beam {} {} {})", x, y, -90 * line);
        }
        if (time - sent > 2)
            throw std::runtime_error("beam confirmation timeout");
        confirmed = time > sent && std::hypot(position.x() - side * x, position.y() - y) < 0.1
                    && std::abs(std::remainder(yaw + side * line * M_PI_2, 2 * M_PI)) < 0.1;
        return {};
    }
}  // namespace module::platform::rcss
