// Application state and the main loop.
#pragma once

#include <memory>
#include <optional>

#include "game/benchmark.hpp"
#include "game/hud.hpp"
#include "game/session.hpp"
#include "game/storage.hpp"
#include "game/tour.hpp"
#include "gfx/loading_screen.hpp"
#include "platform/platform.hpp"

namespace kromka {

struct LaunchOptions {
    bool benchmark{}, selfTest{}, captures{};
    bool graphicsCheck{};  // starts the graphics, draws a few seconds of the race, reports the active reflection mode and ends
    bool interactive() const { return !benchmark && !selfTest && !captures && !graphicsCheck; }
    // The race is the normal game. The first benchmark, self-test and capture lists were made for the time trial and keep it.
    bool timeTrial{}, race{};
    bool racing() const { return race || ((interactive() || graphicsCheck) && !timeTrial); }
    std::optional<std::uint32_t> seed;
    std::optional<gfx::RayTracingRequest> rayTracing;
    std::string simulateMissing;                // ray tracing capability that is treated as absent
    std::optional<gfx::Validation> validation;  // without the option: standard validation in Debug, off in Release
    int gpu{-1};
    int width{}, height{};                      // 0 means fit to the desktop
    std::vector<std::string> problems;          // unknown options and bad values
    static LaunchOptions parse(const std::vector<std::string>& arguments);
};

class SelfTest;

class Application {
public:
    explicit Application(const LaunchOptions& options);
    ~Application();
    int run();

private:
    friend class SelfTest;  // presses keys and checks the state

    struct World {
        Track track;
        CollisionWorld collision;
        Terrain terrain;
        WorldData data;
        World();
    };
    enum class MenuCommand : std::uint8_t { Continue, Restart, RayTracing, TraceQuality, Reflections, Shadows, VSync, Fullscreen, Exit, Count };

    void load();
    void createDevice();
    void createRenderer();
    // New device and renderer: ray tracing has to be chosen before the device is created. The race goes on where it was.
    void rebuildGraphics(std::string_view caption);
    void applyGraphicsSettings();
    void drawSplash(gfx::LoadingScreen& screen, std::string_view caption);
    RaceSetup raceSetup() const;
    bool frame();  // false means it is time to close
    void handleKeys();
    void handleMenu();
    void setPaused(bool paused);
    void restartRace();
    TickInput playerInput();
    void changeSetting(MenuCommand command, int direction);
    std::vector<MenuItem> menuItems() const;
    std::string fallbackReason() const;  // empty while the requested reflection mode is active
    void reportGraphics() const;
    std::string reflectionText() const;
    void updateStatistics(double frameTime);
    void renderFrame();

    LaunchOptions options_;
    platform::Window window_;
    std::unique_ptr<gfx::Device> device_;
    std::unique_ptr<gfx::Swapchain> swapchain_;
    std::unique_ptr<World> world_;
    std::unique_ptr<RecordFile> records_;
    std::unique_ptr<gfx::Renderer> renderer_;
    std::unique_ptr<GameSession> session_;
    std::unique_ptr<Hud> hud_;
    std::unique_ptr<Benchmark> benchmark_;
    std::unique_ptr<SelfTest> selfTest_;
    std::unique_ptr<Tour> tour_;

    gfx::RenderSettings settings_;
    gfx::RayTracingRequest savedRequest_{gfx::RayTracingRequest::Auto};  // --rt holds for one run only and is not saved
    std::string deviceNote_;                                             // why ray tracing was given up during the game
    FixedStepper stepper_;
    bool paused_{}, diagnostics_{}, resetRequested_{}, closing_{};
    int menuSelection_{};
    std::uint32_t racesStarted_{};
    double lastTime_{}, benchmarkTime_{};
    float uiTime_{};
    int lastSteps_{};
    std::uint64_t framesRendered_{};
    // Moving averages for F3
    double statTime_{}, statCpu_{};
    int statFrames_{}, longFrames_{};
    float shownFps_{}, shownFrameMs_{}, shownCpuMs_{};
};

}  // namespace kromka
