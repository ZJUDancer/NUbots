#include "RCSSServerMJ.hpp"

#include <atomic>
#include <deque>
#include <fmt/format.h>
#include <optional>
#include <regex>

#include "Body.hpp"
#include "Referee.hpp"
#include "Vision.hpp"

#include "message/input/GameEvents.hpp"
#include "message/localisation/Ball.hpp"
#include "message/localisation/Field.hpp"

namespace module::platform {
    using namespace rcss;
    using message::booster::BoosterLowCmd;
    using message::input::GameEvents;
    using message::input::GameState;
    using message::support::GlobalConfig;
    using NUClear::message::TimeTravel;
    using Clock = NUClear::clock;

    namespace {
        struct EndOfCycle {};

        struct Session {
            std::atomic<bool> due{true};
            std::unique_ptr<Connection> socket;
            std::string team;
            bool rgb = false;
            Placement placement;
            Odometry odometry;
            std::deque<std::pair<double, Eigen::Isometry3d>> cameras;
            std::optional<GameState> previous;
            Eigen::Vector3d last_position = Eigen::Vector3d::Zero();
            double time = -1, last_capture = -1, last_image = -1;
            unsigned cycles = 0, visuals = 0, commands = 0;
            std::string subscription;
            std::shared_ptr<const BoosterLowCmd> last_command;
            unsigned stale = 0;

            void reply() {
                // Several Director providers can run within a tick. Send only the final arbitrated command.
                const auto command = NUClear::dsl::store::DataStore<BoosterLowCmd>::get();
                if (command && command != last_command) {
                    stale = 0;
                    ++commands;
                }
                else if (++stale > 5)
                    throw std::runtime_error("K1 motor stream stalled");
                last_command = command;
                socket->send(subscription + (command ? motors(*command) : "") + "(syn)");
                subscription.clear();
            }

            std::unique_ptr<message::input::Image> match_image(std::optional<CameraFrame>& camera,
                                                               const message::input::Sensors& sensors) {
                cameras.emplace_back(time, sensors.Hcw);
                while (cameras.front().first < time - 2)
                    cameras.pop_front();
                if (!camera) {
                    if (time - last_image > 2)
                        throw std::runtime_error("RGB timeout: start server with --rgbd");
                    return nullptr;
                }
                const double capture = camera->capture;
                // Text time is truncated to hundredths, camera time is a double.
                constexpr double tolerance = 0.011;
                if (capture <= last_capture || capture > time + tolerance)
                    throw std::runtime_error("bad capture time");
                last_capture = capture;
                last_image   = time;
                const auto nearest =
                    std::min_element(cameras.begin(), cameras.end(), [capture](const auto& a, const auto& b) {
                        return std::abs(a.first - capture) < std::abs(b.first - capture);
                    });
                // Ignore delayed frames from before a beam or referee reset.
                if (std::abs(nearest->first - capture) > tolerance)
                    return nullptr;
                camera->image.Hcw = nearest->second;
                camera->image.timestamp =
                    sensors.timestamp - std::chrono::milliseconds(std::llround((time - capture) * 1000));
                return std::make_unique<message::input::Image>(std::move(camera->image));
            }

            void connect(const NUClear::message::CommandLineArguments& args, const GlobalConfig& config) {
                auto option = [&](const std::string& key, std::string fallback) {
                    auto it = std::find(args.begin(), args.end(), key);
                    return it == args.end() ? fallback : args.at(std::distance(args.begin(), it) + 1);
                };
                team              = option("--team", "NUbots");
                const auto vision = option("--vision", "rgb");
                rgb               = vision == "rgb";
                if ((!rgb && vision != "see") || !std::regex_match(team, std::regex("[A-Za-z0-9_]+"))
                    || config.player_id < 1 || config.player_id > 5) {
                    throw std::runtime_error("invalid --vision, --team or --player_id");
                }
                socket =
                    std::make_unique<Connection>(option("--host", "127.0.0.1"), std::stoul(option("--port", "60000")));
                socket->send(fmt::format("(init K1 {} {})", team, config.player_id));
            }
        };
    }  // namespace

    RCSSServerMJ::RCSSServerMJ(std::unique_ptr<NUClear::Environment> environment) : Reactor(std::move(environment)) {
        auto session = std::make_shared<Session>();
        on<Startup>().then([this] {
            emit<Scope::INLINE>(std::make_unique<TimeTravel>(Clock::now(), 0.0, TimeTravel::Action::RELATIVE));
        });

        on<Trigger<message::localisation::Ball>, Once>().then([this] { log<INFO>("First localised ball"); });

        // ChronoController dispatches timers on a separate thread. An idle pool alone
        // does not guarantee the 50 Hz policies have been scheduled for this timestamp.
        on<Trigger<EndOfCycle>>().then([session] { session->due = true; });

        // As in nbs::Player's sequential playback, let the NUClear graph finish
        // the current tick before replying and admitting the next sensor packet.
        on<Idle<>, Single, With<GlobalConfig>, With<NUClear::message::CommandLineArguments>>().then(
            [this, session](const GlobalConfig& config, const NUClear::message::CommandLineArguments& args) {
                auto& s = *session;
                if (!s.due.exchange(false))
                    return;
                try {
                    if (!s.socket)
                        s.connect(args, config);
                    else {
                        s.reply();
                    }
                    for (;;) {
                        const Node frame = parse(s.socket->receive());
                        std::optional<CameraFrame> camera;
                        for (const auto& item : frame.children) {
                            if (item.name == "RGBD") {
                                if (!s.rgb || camera)
                                    throw std::runtime_error("unexpected camera announcement");
                                camera.emplace(item, s.socket->receive());
                            }
                        }
                        if (!frame.find("time")) {
                            s.socket->send("(syn)");
                            continue;
                        }
                        const double time = frame.require("time").require("now").number();
                        if (time <= s.time)
                            throw std::runtime_error("simulation time did not advance");
                        const double dt = s.time < 0 ? 0.02 : time - s.time;
                        const auto now  = Clock::now() + std::chrono::milliseconds(std::llround(dt * 1000));
                        s.time          = time;
                        Body body(frame);
                        body.raw.timestamp = now;
                        const Referee referee(frame.require("GS"), s.team, config, now);
                        const auto& game     = referee.state;
                        const auto beam      = s.placement.update(referee, time, body.position, body.rpy.z());
                        const auto subscribe = s.rgb && s.last_image < 0 ? "(rgbd 1 rgb 0)" : "";
                        if (s.last_image < 0)
                            s.last_image = time;
                        if (!s.placement.confirmed) {
                            s.socket->send(beam + subscribe + "(syn)");
                            s.stale = 0;
                            s.previous.reset();
                            continue;
                        }
                        const bool penalised = game.self.penalty_reason != GameState::PenaltyReason::UNPENALISED;
                        const bool moved     = penalised && dt < 0.1 && (s.last_position - body.position).norm() > 0.3;
                        s.last_position      = body.position;
                        if (!s.previous || moved) {
                            log<INFO>("Placement complete",
                                      s.team,
                                      config.player_id,
                                      referee.half,
                                      referee.home ? "home" : "away");
                            s.odometry = Odometry{};
                            s.cameras.clear();
                            emit(std::make_unique<message::localisation::ResetFieldLocalisation>());
                        }

                        auto sensors = s.odometry.update(body, dt);
                        emit(std::make_unique<message::platform::RawSensors>(body.raw));
                        emit(std::make_unique<message::input::Sensors>(sensors));
                        emit(std::make_unique<GameState>(game));
                        if (!s.previous || s.previous->phase != game.phase) {
                            log<INFO>("Match", s.team, config.player_id, game.phase, "t", time);
                            emit(std::make_unique<GameState::Phase>(game.phase));
                        }
                        const bool was_penalised =
                            s.previous && s.previous->self.penalty_reason != GameState::PenaltyReason::UNPENALISED;
                        if (penalised && !was_penalised) {
                            emit(std::make_unique<GameEvents::Penalisation>(GameEvents::Context::SELF,
                                                                            config.player_id,
                                                                            game.self.unpenalised,
                                                                            game.self.penalty_reason));
                        }
                        else if (!penalised && was_penalised) {
                            emit(std::make_unique<GameEvents::Unpenalisation>(GameEvents::Context::SELF,
                                                                              config.player_id));
                        }
                        s.previous = game;
                        if (s.rgb) {
                            if (auto image = s.match_image(camera, sensors)) {
                                emit(std::move(image));
                                ++s.visuals;
                            }
                        }
                        else if (const auto* see = frame.find("See")) {
                            Detections d(*see, sensors, referee.home ? 0 : 1, config.player_id);
                            emit(std::make_unique<message::vision::Balls>(std::move(d.balls)));
                            emit(std::make_unique<message::vision::Robots>(std::move(d.robots)));
                            emit(std::make_unique<message::vision::BoundingBoxes>(std::move(d.boxes)));
                            ++s.visuals;
                        }
                        if (++s.cycles % 100 == 0) {
                            log<INFO>("Cycles",
                                      s.cycles,
                                      "visual",
                                      s.visuals,
                                      "motors",
                                      s.commands,
                                      "xyz",
                                      body.position.x(),
                                      body.position.y(),
                                      body.position.z());
                        }
                        emit<Scope::DELAY>(std::make_unique<EndOfCycle>(), now);
                        emit<Scope::INLINE>(std::make_unique<TimeTravel>(now, 0.0, TimeTravel::Action::ABSOLUTE));
                        s.subscription = subscribe;
                        return;
                    }
                }
                catch (const std::exception& e) {
                    log<ERROR>("RCSSServerMJ:", e.what());
                    powerplant.shutdown();
                }
            });
    }
}  // namespace module::platform
