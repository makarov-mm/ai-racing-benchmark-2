#include "game/self_test.hpp"

#include <format>
#include <fstream>

#include "core/log.hpp"
#include "sim/autopilot.hpp"

namespace kromka {

using platform::Key;

namespace {

double heading(const Vehicle& car) { return std::atan2(car.forward().x, -car.forward().z); }

}  // namespace

SelfTest::SelfTest(Application& app) : app_(app), directory_(platform::executableDirectory() / (app.options_.racing() ? "selftest_race" : "selftest")) {
    std::error_code error;
    std::filesystem::create_directories(directory_, error);
    app_.window_.useScript(true);
    report_ = std::format("Kromka self-test: {}\nGraphics card: {}\nFrame size: {}x{}\n{}\n\n", app_.options_.racing() ? "four-car race" : "time trial", app.device_->properties().deviceName,
                          app.renderer_->extent().width, app.renderer_->extent().height, app.reflectionText());
    if (app_.options_.racing()) writeRaceScript();
    else writeTimeTrialScript();
    quitSteps();
}

void SelfTest::remember() {
    const Simulation& sim = app_.session_->simulation();
    position_ = sim.vehicle().state().position;
    raceTime_ = sim.race().totalTime();
    frames_ = app_.framesRendered_;
    heading_ = heading(sim.vehicle());
    state_ = sim.stateHash();
    marks_ = app_.session_->skids().count();
    particles_ = app_.session_->particles().count();
}

void SelfTest::windowSteps() {
    for (const auto& [w, h] : {std::pair{1280, 720}, std::pair{900, 640}, std::pair{1920, 1080}})
        step(std::format("Window size {}x{}", w, h), 0.8, [this, w, h] { app_.window_.resizeClient(w, h); }, [=, this] {
            const VkExtent2D e = app_.renderer_->extent();
            check(int(e.width) == app_.window_.width() && int(e.height) == app_.window_.height(), std::format("swapchain {}x{}, window {}x{}", e.width, e.height, app_.window_.width(), app_.window_.height()));
            if (h < 1000) shot(std::format("04_menu_{}x{}", w, h));
        });
    step("Minimise", 0.8, [this] {
        remember();
        app_.window_.minimize();
    }, [this] { check(app_.window_.minimized(), "window is minimised, presentation stopped"); });
    step("Restore", 1.0, [this] {
        remember();
        app_.window_.restore();
    }, [this] {
        check(!app_.window_.minimized() && app_.framesRendered_ > frames_, "frames are presented again");
        check(app_.paused_, "the game stayed paused");
    });
    step("Full screen", 1.0, [this] { press(Key::F11); }, [this] {
        const VkExtent2D e = app_.renderer_->extent();
        check(app_.window_.fullscreen() && int(e.width) == app_.window_.width(), std::format("frame {}x{}", e.width, e.height));
    });
    step("Back to a window", 0.8, [this] { press(Key::F11); }, [this] { check(!app_.window_.fullscreen(), "windowed mode"); });
}

void SelfTest::quitSteps() {
    step("Pause menu", 0.4, [this] { press(Key::Escape); }, [this] { check(app_.paused_ && app_.menuSelection_ == 0, "opened on the first item"); });
    for (const auto& [key, name, expected] : {std::tuple{Key::S, "S", 1}, std::tuple{Key::Down, "down", 2}, std::tuple{Key::Up, "up", 1}, std::tuple{Key::W, "W", 0}})
        step(std::format("Key {}", name), 0.1, [this, key] { press(key); }, [this, expected] { check(app_.menuSelection_ == expected, std::format("item {} selected", app_.menuSelection_ + 1)); });
    step("Quit through the menu", 0.3, [this] { press(Key::W); }, [this] {  // up from the first item leads to the last one
        const bool exitSelected = app_.paused_ && app_.menuSelection_ == int(Application::MenuCommand::Exit);
        check(exitSelected, std::format("item {} selected: Quit", app_.menuSelection_ + 1));
        check(log::errorCount() == 0, std::format("errors in the log: {}", log::errorCount()));
        finished_ = true;
        if (exitSelected) press(Key::Enter);
        else app_.closing_ = true;
    });
}

// ---------------------------------------------------------------- time trial

void SelfTest::writeTimeTrialScript() {
    const auto car = [this]() -> const Vehicle& { return app_.session_->simulation().vehicle(); };
    const auto race = [this]() -> const RaceSession& { return app_.session_->simulation().race(); };

    step("The countdown holds the car", 2.2, [this] {
        remember();
        hold(Key::W, true);
    }, [=, this] {
        check(race().phase() == RacePhase::Countdown, "countdown is running");
        check(length(car().state().position - position_) < 0.03, std::format("car stays put under throttle: moved {:.4f} m", length(car().state().position - position_)));
        shot("01_grid");
    });
    step("Launch after GO", 4.6, [] {}, [=, this] {
        check(race().phase() == RacePhase::Running, "the race has started");
        check(car().forwardSpeed() * 3.6 > 45, std::format("speed {:.1f} km/h", car().forwardSpeed() * 3.6));
        shot("02_launch");
    });
    step("Steering", 0.35, [this] {
        remember();
        hold(Key::D, true);
    }, [=, this] {
        hold(Key::D, false);
        const double turned = wrapAngle(heading(car()) - heading_);
        check(turned > 0.01, std::format("right turn of {:.1f}°", degrees(turned)));
    });
    step("Focus loss", 0.6, [this] { app_.window_.sendFocusLost(); }, [this] {
        check(app_.paused_, "the game paused");
        check(!app_.window_.down(Key::W), "the held throttle was released");
        press(Key::Escape);
    });
    step("Pause", 0.6, [this] {
        check(!app_.paused_, "Esc returns to the race");
        press(Key::Escape);
    }, [this] {
        check(app_.paused_, "the pause menu is open");
        remember();
    });
    step("Paused time does not count", 1.0, [] {}, [=, this] {
        check(length(car().state().position - position_) < 1e-9 && race().totalTime() == raceTime_, "position and timer are unchanged");
        check(app_.framesRendered_ > frames_, "frames are still presented");
        shot("03_pause");
    });
    windowSteps();
    step("Resume", 0.3, [this] { press(Key::Escape); }, [this] { check(!app_.paused_, "the pause is over"); });
    step("Braking to a stop", 3.2, [this] { hold(Key::S, true); }, [=, this] { check(car().forwardSpeed() < 0.5, std::format("speed {:.2f} m/s", car().forwardSpeed())); });
    step("Reverse", 1.6, [] {}, [=, this] {
        check(car().state().gear < 0 && car().forwardSpeed() < -0.5, std::format("gear R, speed {:.1f} m/s", car().forwardSpeed()));
        shot("05_reverse");
        hold(Key::S, false);
    });
    step("Hood camera", 0.6, [this] { press(Key::C); }, [this] {
        check(app_.session_->camera().hood(), "the hood view is on");
        shot("06_hood");
    });
    step("Diagnostics", 0.8, [this] {
        press(Key::C);
        press(Key::F3);
    }, [this] {
        check(app_.diagnostics_ && !app_.session_->camera().hood(), "F3 is on, the camera is behind");
        shot("07_diagnostics");
    });
    step("Recovery to the track", 0.6, [this] {
        press(Key::F3);
        press(Key::R);
    }, [=, this] {
        check(race().lapPenalty() == RaceSession::kPenalty, std::format("penalty {:.0f} s", race().lapPenalty()));
        check(std::abs(car().forwardSpeed()) < 0.5, "the speed was cleared");
        shot("08_penalty");
    });
    step("Two laps by the autopilot", 1.4, [this] { finishRaceByAutopilot(); }, [=, this] {
        check(race().phase() == RacePhase::Finished, std::format("finish, total {}", formatTime(race().totalTime())));
        check(race().records().bestLap.has_value(), "the lap record was updated");
        check(app_.session_->skids().count() > 0, std::format("{} mark segments on the asphalt", app_.session_->skids().count()));
        shot("09_finish");
    });
    step("New race", 1.2, [this] { press(Key::Enter); }, [=, this] {
        check(race().phase() == RacePhase::Countdown && race().laps().empty() && race().totalPenalty() == 0, "countdown again, laps and penalties cleared");
        check(app_.session_->skids().count() == 0, "marks cleared");
        check(race().records().bestLap.has_value(), "the record was kept");
    });
}

// ---------------------------------------------------------------- four-car race

void SelfTest::writeRaceScript() {
    const auto sim = [this]() -> const Simulation& { return app_.session_->simulation(); };
    const auto slowestRival = [sim] {
        double v = 1e9;
        for (const Racer& r : sim().racers().subspan(1)) v = std::min(v, r.vehicle.forwardSpeed() * 3.6);
        return v;
    };
    const auto frozen = [=, this] { return sim().stateHash() == state_ && app_.session_->particles().count() == particles_ && app_.session_->skids().count() == marks_; };

    step("Four cars wait on the grid", 2.2, [this] {
        remember();
        hold(Key::W, true);
    }, [=, this] {
        check(sim().racers().size() == 4 && sim().race().phase() == RacePhase::Countdown, "four cars, the countdown is running");
        double moved = 0;
        for (std::size_t i = 0; i < 4; ++i) moved = std::max(moved, std::abs(wrapDelta(sim().racers()[i].coord.s, kGrid[3 - i].s, sim().track().length())));
        check(moved < 0.1, std::format("everybody holds the grid slot: at most {:.3f} m away", moved));
        check(sim().standings().positionOf(Simulation::kPlayer) == 4, "the player starts from the fourth place");
        shot("01_grid");
    });
    step("Launch after GO", 5.0, [] {}, [=, this] {
        check(sim().race().phase() == RacePhase::Running && sim().vehicle().forwardSpeed() * 3.6 > 45, std::format("the player drives at {:.0f} km/h", sim().vehicle().forwardSpeed() * 3.6));
        check(slowestRival() > 40, std::format("the slowest rival drives at {:.0f} km/h", slowestRival()));
        shot("02_launch");
    });
    step("Pause", 0.5, [this] { press(Key::Escape); }, [this] {
        check(app_.paused_, "the pause menu is open");
        remember();
    });
    step("Pause freezes all four cars, smoke and marks", 1.2, [] {}, [=, this] {
        check(frozen(), "cars, clocks, particles and marks are unchanged");
        check(app_.framesRendered_ > frames_, "frames are still presented");
        shot("03_pause");
    });

    // Reflection modes: AUTO, ON and OFF in turn while the race stands still.
    const auto select = [this](Application::MenuCommand command) {
        while (app_.menuSelection_ != int(command)) {
            press(Key::S);
            app_.handleMenu();
        }
    };
    step("Reflection modes in the menu", 0.4, [=] { select(Application::MenuCommand::RayTracing); }, [this] {
        check(app_.menuSelection_ == int(Application::MenuCommand::RayTracing), "the item is selected");
    });
    for (int i = 0; i < 4; ++i)
        step(std::format("Mode switch {}", i + 1), 1.0, [this] {
            frames_ = app_.framesRendered_;
            press(Key::D);
        }, [=, this] {
            const bool wanted = app_.settings_.rayTracing != gfx::RayTracingRequest::Off, able = app_.device_->judgeRayTracing().available;
            check(app_.renderer_->rayTraced() == (wanted && able), std::format("requested {}, active: {}", gfx::name(app_.settings_.rayTracing), app_.renderer_->rayTraced() ? "ray tracing" : "raster"));
            check(!wanted || able || !app_.fallbackReason().empty(), able || !wanted ? "no fallback" : "fallback explained: " + app_.fallbackReason());
            check(app_.framesRendered_ > frames_ && frozen(), "frames are presented, the race has not moved");
            shot(std::format("03_mode_{}", app_.renderer_->rayTraced() ? "raytraced" : "raster"));
        });
    windowSteps();
    step("Resume", 0.3, [this] {
        press(Key::Escape);
        hold(Key::W, true);
    }, [this] { check(!app_.paused_, "the pause is over"); });
    step("Focus loss", 0.6, [this] { app_.window_.sendFocusLost(); }, [this] {
        check(app_.paused_ && !app_.window_.down(Key::W), "the game paused, the throttle was released");
        press(Key::Escape);
    });
    step("Hood camera", 0.6, [this] { press(Key::C); }, [this] {
        check(app_.session_->camera().hood(), "the hood view is on");
        shot("06_hood");
    });
    step("Diagnostics", 0.8, [this] {
        press(Key::C);
        press(Key::F3);
    }, [this] {
        check(app_.diagnostics_ && !app_.session_->camera().hood(), "F3 is on, the camera is behind");
        shot("07_diagnostics");
    });
    step("Recovery to the track", 0.6, [this] {
        press(Key::F3);
        press(Key::R);
    }, [=, this] {
        check(sim().race().totalPenalty() == RaceSession::kPenalty, std::format("penalty {:.0f} s", sim().race().totalPenalty()));
        double nearest = 1e9;
        for (const Racer& r : sim().racers().subspan(1)) nearest = std::min(nearest, length(r.vehicle.state().position - sim().vehicle().state().position));
        check(nearest > 5, std::format("the free place is {:.0f} m from the nearest car", nearest));
        shot("08_penalty");
    });
    step("Race to the finish", 1.4, [this] { finishRaceByAutopilot(); }, [=, this] {
        const std::vector<ClassificationRow> table = sim().classify();
        check(sim().race().finished(), std::format("the player finishes after {}", formatTime(sim().race().totalTime())));
        check(sim().raceOver() && table.size() == 4, "all four drivers are classified");
        bool sorted = true;
        for (std::size_t i = 1; i < table.size(); ++i)
            sorted = sorted && (table[i].status != ClassificationRow::Status::Finished || (table[i - 1].status == ClassificationRow::Status::Finished && table[i].total >= table[i - 1].total));
        check(sorted, "the table is ordered by the total time with penalties");
        shot("09_results");
    });
    step("New race", 1.2, [this] { press(Key::Enter); }, [=, this] {
        bool clean = sim().race().phase() == RacePhase::Countdown;
        for (const Racer& r : sim().racers()) clean = clean && r.session.laps().empty() && r.session.totalPenalty() == 0 && r.session.holdOnGrid();
        check(clean, "countdown again for everybody, laps and penalties cleared");
        check(app_.session_->skids().count() == 0 && app_.session_->particles().count() == 0, "marks, wet prints and particles cleared");
        check(sim().standings().positionOf(Simulation::kPlayer) == 4, "the player is fourth again");
    });
}

void SelfTest::update() {
    // Own clock: a minimised game stands still while the script goes on.
    const double now = platform::now(), delta = std::min(now - lastTime_, kLongestFrame);
    lastTime_ = now;
    if (current_ >= steps_.size()) return;
    Step& step = steps_[current_];
    if (!started_) {
        started_ = true;
        clock_ = 0;
        report_ += step.name + "\n";
        writeReport("(running)");
        step.begin();
        return;
    }
    clock_ += delta;
    if (clock_ < step.duration) return;
    step.end();
    started_ = false;
    ++current_;
    writeReport(current_ == steps_.size() ? std::format("Total: {} checks, {} failed", checks_, failures_) : "(running)");
}

void SelfTest::check(bool condition, std::string text) {
    ++checks_;
    failures_ += condition ? 0 : 1;
    report_ += std::format("  [{}] {}\n", condition ? "OK" : "FAILED", text);
}

void SelfTest::shot(std::string_view name) { app_.renderer_->requestScreenshot(directory_ / std::format("{}.bmp", name)); }

void SelfTest::hold(Key key, bool down) { app_.window_.sendKey(key, down); }

void SelfTest::press(Key key) {
    app_.window_.sendKey(key, true);
    app_.window_.sendKey(key, false);
}

void SelfTest::finishRaceByAutopilot() {
    // The same physics and rules code, only the ticks run without waiting for real time.
    const Autopilot pilot(app_.world_->track, 0.90);
    Simulation& simulation = app_.session_->simulation();
    app_.restartRace();
    const auto over = [&] { return simulation.racing() ? simulation.raceOver() : simulation.race().phase() == RacePhase::Finished; };
    for (int i = 0; i < 120 * 400 && !over(); ++i) app_.session_->tick({pilot.drive(simulation.vehicle(), simulation.coord().s), false});
}

void SelfTest::writeReport(std::string_view last) {
    std::ofstream file(directory_ / "report.txt");
    file << report_ << "\n" << last << "\n";
}

}  // namespace kromka
