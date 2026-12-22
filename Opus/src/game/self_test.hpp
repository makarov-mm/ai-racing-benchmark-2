// Self-test in a real window: a script presses keys through Windows messages and checks the game state.
// The time trial and the four-car race have scripts of their own; --race selects the second one.
#pragma once

#include <filesystem>
#include <functional>
#include <string>
#include <vector>

#include "game/application.hpp"

namespace kromka {

class SelfTest {
public:
    // Script and game advance by no more than this per frame. Long frames on a loaded computer would shift the key presses.
    static constexpr double kLongestFrame = 1.0 / 30;

    explicit SelfTest(Application& app);
    void update();  // before the input of every frame is processed
    bool passed() const { return failures_ == 0 && finished_; }

private:
    struct Step {
        std::string name;
        double duration;
        std::function<void()> begin;
        std::function<void()> end;
    };
    void step(std::string name, double duration, std::function<void()> begin, std::function<void()> end) { steps_.push_back({std::move(name), duration, std::move(begin), std::move(end)}); }
    void writeTimeTrialScript();
    void writeRaceScript();
    void windowSteps();  // sizes, minimising, full screen: shared by both scripts
    void quitSteps();
    void remember();
    void check(bool condition, std::string text);
    void shot(std::string_view name);
    void press(platform::Key key);
    void hold(platform::Key key, bool down);
    void finishRaceByAutopilot();
    void writeReport(std::string_view last);

    Application& app_;
    std::filesystem::path directory_;
    std::vector<Step> steps_;
    std::size_t current_{};
    double clock_{}, lastTime_{};
    bool started_{}, finished_{};
    int failures_{}, checks_{};
    std::string report_;
    // Values remembered at the start of a step
    DVec3 position_;
    double raceTime_{}, heading_{};
    std::uint64_t frames_{}, state_{};
    std::uint32_t marks_{};
    std::size_t particles_{};
};

}  // namespace kromka
