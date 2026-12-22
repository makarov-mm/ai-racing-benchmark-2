#include "game/app.hpp"

#include <charconv>
#include <fstream>
#include <future>

#include "core/log.hpp"
#include "game/application.hpp"
#include "game/self_test.hpp"

namespace kromka {
namespace {

using platform::Key;

constexpr std::array<std::string_view, 3> kShadowNames{"FAST", "MEDIUM", "FINE"};
constexpr std::array<std::string_view, 3> kTraceNames{"HALF RESOLUTION", "3/4 RESOLUTION", "FULL RESOLUTION"};
constexpr std::array<int, 4> kReflectionSteps{1, 2, 3, 6};

#ifdef NDEBUG
constexpr bool kDebugBuild = false;
#else
constexpr bool kDebugBuild = true;
#endif

std::filesystem::path outputDirectory(std::string_view name) { return platform::executableDirectory() / name; }

}  // namespace

LaunchOptions LaunchOptions::parse(const std::vector<std::string>& arguments) {
    LaunchOptions o;
    for (std::size_t i = 0; i < arguments.size(); ++i) {
        const std::string& a = arguments[i];
        const auto value = [&]() -> std::string { return i + 1 < arguments.size() ? arguments[++i] : std::string{}; };
        const auto number = [&](int fallback) {
            const std::string text = value();
            int parsed = fallback;
            const auto [end, error] = std::from_chars(text.data(), text.data() + text.size(), parsed);
            if (error != std::errc{} || end != text.data() + text.size()) o.problems.push_back(std::format("{} expects a number, not '{}'", a, text));
            return parsed;
        };
        if (a == "--benchmark") o.benchmark = true;
        else if (a == "--selftest") o.selfTest = true;
        else if (a == "--captures" || a == "--tour") o.captures = true;
        else if (a == "--check-graphics") o.graphicsCheck = true;
        else if (a == "--time-trial") o.timeTrial = true;
        else if (a == "--race") o.race = true;
        else if (a == "--seed") o.seed = std::uint32_t(number(42));
        else if (a == "--rt") {
            const std::string text = value();
            o.rayTracing = gfx::parseRayTracingRequest(text);
            if (!o.rayTracing) o.problems.push_back(std::format("--rt expects auto, on or off, not '{}'", text));
        } else if (a == "--simulate-missing") {
            o.simulateMissing = value();
            gfx::RtProbe unused;
            if (!gfx::applyDefect(unused, o.simulateMissing)) o.problems.push_back(std::format("--simulate-missing does not know '{}'", o.simulateMissing));
        } else if (a == "--validation") o.validation = gfx::Validation::Synchronization;
        else if (a == "--no-validation") o.validation = gfx::Validation::Off;
        else if (a == "--gpu") o.gpu = number(-1);
        else if (a == "--width") o.width = number(0);
        else if (a == "--height") o.height = number(0);
        else o.problems.push_back(std::format("Unknown option {}", a));
    }
    if (o.timeTrial && o.race) {
        o.race = false;
        o.problems.emplace_back("--race is ignored because of --time-trial");
    }
    if (!o.interactive()) {
        if (o.width <= 0) o.width = 1920;
        if (o.height <= 0) o.height = 1080;
    }
    return o;
}

Application::World::World() : collision(track), terrain(track, worldSunDirection()), data(buildWorld(track, collision.ground(), *collision.water(), terrain)) {}

Application::Application(const LaunchOptions& options) : options_(options), window_("Kromka - building the world...", options.width, options.height) { load(); }

Application::~Application() = default;

RaceSetup Application::raceSetup() const {
    RaceSetup setup;
    setup.mode = options_.racing() ? RaceMode::Race : RaceMode::TimeTrial;
    // Automated runs repeat exactly; in the game the drivers make other small errors every time.
    setup.seed = options_.seed.value_or(options_.interactive() ? std::uint32_t(std::chrono::system_clock::now().time_since_epoch() / std::chrono::seconds(1)) % 100000 : 42u);
    if (options_.racing() && (options_.benchmark || options_.captures)) setup.playerDriver = &kTestDriver;
    return setup;
}

void Application::createDevice() {
    device_ = std::make_unique<gfx::Device>(
        window_, gfx::DeviceOptions{options_.validation.value_or(kDebugBuild ? gfx::Validation::Core : gfx::Validation::Off), options_.gpu, settings_.rayTracing, options_.simulateMissing});
    swapchain_ = std::make_unique<gfx::Swapchain>(*device_);
}

void Application::createRenderer() {
    renderer_ = std::make_unique<gfx::Renderer>(*device_, *swapchain_, world_->data, settings_, std::uint32_t(window_.width()), std::uint32_t(window_.height()), platform::executableDirectory() / "shaders");
}

void Application::drawSplash(gfx::LoadingScreen& screen, std::string_view caption) {
    if (!window_.poll()) closing_ = true;
    if (!closing_ && !window_.minimized()) screen.draw(std::uint32_t(window_.width()), std::uint32_t(window_.height()), platform::now(), caption);
}

void Application::rebuildGraphics(std::string_view caption) {
    device_->waitIdle();
    renderer_.reset();
    swapchain_.reset();
    device_.reset();
    createDevice();
    {
        gfx::LoadingScreen screen(*device_, *swapchain_);
        drawSplash(screen, caption);
    }
    createRenderer();
    session_->graphicsRebuilt();
    window_.takeTimeGap();
    lastTime_ = platform::now();
}

void Application::load() {
    const RaceSetup setup = raceSetup();
    if (options_.interactive()) loadSettings(platform::userDataDirectory(), settings_);
    savedRequest_ = settings_.rayTracing;
    if (options_.rayTracing) settings_.rayTracing = *options_.rayTracing;
    // The world is built in a separate thread: the window stays responsive and shows a splash screen.
    auto building = std::async(std::launch::async, [] { return std::make_unique<World>(); });
    createDevice();
    auto screen = std::make_unique<gfx::LoadingScreen>(*device_, *swapchain_);
    while (building.wait_for(std::chrono::milliseconds(8)) != std::future_status::ready) drawSplash(*screen, "BUILDING THE WORLD");
    world_ = building.get();
    if (closing_) return;  // the window was closed before the world was ready
    records_ = std::make_unique<RecordFile>(platform::userDataDirectory(), world_->track, setup.mode);
    if (options_.benchmark) {
        settings_.vsync = false;
        benchmark_ = std::make_unique<Benchmark>(world_->track, options_.racing(), device_->luid());
    }
    drawSplash(*screen, "PREPARING MATERIALS AND LIGHT");
    screen.reset();
    createRenderer();
    session_ = std::make_unique<GameSession>(world_->track, world_->collision, world_->terrain, world_->data, setup);
    if (options_.interactive()) session_->simulation().race().setRecords(records_->load());
    hud_ = std::make_unique<Hud>(world_->track);
    if (options_.selfTest) selfTest_ = std::make_unique<SelfTest>(*this);
    if (options_.captures) tour_ = std::make_unique<Tour>(outputDirectory("captures") / (options_.racing() ? renderer_->rayTraced() ? "race_raytraced" : "race_raster" : "time_trial"), options_.racing());
    window_.setTitle("Kromka");
    window_.takeFocusLost();
    window_.takeTimeGap();
    log::info("Ready: {}, seed {}, {} MB of video memory, present mode {}", options_.racing() ? "four-car race" : "time trial", setup.seed, device_->memoryInUse() >> 20, renderer_->swapchain().presentModeName());
    log::info("{}", reflectionText());
    if (settings_.rayTracing == gfx::RayTracingRequest::On && !renderer_->rayTraced()) platform::writeConsole("Warning: " + fallbackReason() + "\n");
}

int Application::run() {
    lastTime_ = platform::now();
    while (!closing_ && window_.poll() && frame()) {}
    device_->waitIdle();
    if (selfTest_) return selfTest_->passed() ? 0 : 1;
    return 0;
}

// One line per run: the verification script collects the simulated defects in one file.
void Application::reportGraphics() const {
    const gfx::FrameStats& f = renderer_->stats();
    const std::string line = std::format("defect {:<15} requested {:<5} active {:<11} device part {:<3} instances {:<6} errors {} warnings {}  {}", options_.simulateMissing.empty() ? "none" : options_.simulateMissing,
                                         gfx::name(options_.rayTracing.value_or(settings_.rayTracing)), renderer_->rayTraced() ? "RAY TRACING" : "RASTER", device_->rayTracing() ? "yes" : "no", f.instances,
                                         log::errorCount(), log::warningCount(), fallbackReason());
    std::error_code ignored;
    std::filesystem::create_directories(outputDirectory("graphics"), ignored);
    std::ofstream(outputDirectory("graphics") / "modes.txt", std::ios::app) << line << "\n";
    platform::writeConsole(line + "\n");
}

bool Application::frame() {
    constexpr std::uint64_t kCheckedFrames = 400;
    if (options_.graphicsCheck && framesRendered_ >= kCheckedFrames) {
        reportGraphics();
        return false;
    }
    const double now = platform::now();
    double elapsed = now - lastTime_;
    lastTime_ = now;
    if (window_.takeTimeGap()) elapsed = 0;  // the window was being dragged: this is not game time
    if (tour_) elapsed = 1.0 / 60;           // captures do not depend on the speed of the graphics card
    if (selfTest_) elapsed = std::min(elapsed, SelfTest::kLongestFrame);
    if (window_.takeFocusLost()) {
        window_.clearKeys();
        if (!options_.benchmark && !options_.captures && !options_.graphicsCheck) setPaused(true);
    }
    if (selfTest_) selfTest_->update();
    handleKeys();
    if (closing_) return false;
    if (window_.minimized()) {
        if (options_.interactive() || options_.selfTest) {
            window_.waitForMessage();
        } else {
            // Measurements, captures and checks cannot wait until somebody opens the window again.
            log::info("The window was minimised during an automated run and is opened again");
            window_.restore();
        }
        lastTime_ = platform::now();
        return true;
    }

    Simulation& simulation = session_->simulation();
    lastSteps_ = 0;
    if (tour_) {
        if (!tour_->next(*session_, *renderer_)) return false;
    } else if (!paused_) {
        lastSteps_ = stepper_.advance(elapsed);
        for (int i = 0; i < lastSteps_; ++i) {
            session_->tick(benchmark_ ? benchmark_->drive(simulation) : playerInput());
            if (benchmark_) benchmark_->ticked(simulation);
        }
    }
    if (benchmark_) {
        benchmarkTime_ += elapsed;
        if (benchmark_->measuring(benchmarkTime_) && framesRendered_ > 0) benchmark_->record(elapsed * 1000, simulation, renderer_->stats());
        if (benchmark_->finished(benchmarkTime_)) {
            const std::string report = benchmark_->report(outputDirectory("benchmark"), *device_, *renderer_, simulation,
                                                          {kDebugBuild ? "Debug x64" : "Release x64", stepper_.lostSteps(), log::errorCount(), log::warningCount(), device_->validationActive()});
            log::info("{}", report);
            platform::writeConsole("\n" + report);
            return false;
        }
        session_->overrideCamera(benchmark_->camera(*session_, benchmarkTime_));
    }
    if (!tour_) session_->present(paused_ ? 0.0f : float(std::min(elapsed, FixedStepper::kMaxFrame)), stepper_.alpha());  // captures present their frames themselves
    uiTime_ += float(elapsed);
    if (!paused_ && simulation.race().phase() == RacePhase::Running) hud_->enterSector(simulation.coord().s, uiTime_);
    if (options_.interactive() && simulation.race().takeRecordChanged()) records_->save(simulation.race().records());
    renderFrame();
    updateStatistics(elapsed);
    return true;
}

std::string Application::reflectionText() const {
    return std::format("REFLECTIONS: {} (REQUESTED {})", renderer_->rayTraced() ? "HARDWARE RAY TRACING" : "RASTER", gfx::name(settings_.rayTracing));
}

std::string Application::fallbackReason() const {
    if (!deviceNote_.empty()) return deviceNote_;
    if (renderer_->rayTracingNote().empty()) return {};
    return std::format("hardware ray tracing is not active, because {}. Raster reflections are used instead.", renderer_->rayTracingNote());
}

void Application::renderFrame() {
    HudState state;
    state.simulation = &session_->simulation();
    state.time = uiTime_;
    state.paused = paused_;
    const std::vector<MenuItem> menu = paused_ ? menuItems() : std::vector<MenuItem>{};
    const std::vector<std::string> fallback = wrapText(fallbackReason(), 78);
    state.menu = menu;
    state.fallback = fallback;
    state.menuSelection = menuSelection_;
    state.diagnostics = diagnostics_ || (tour_ && tour_->diagnostics());
    state.info = {shownFps_, shownFrameMs_, shownCpuMs_, lastSteps_, stepper_.lostSteps(), session_->skids().count(), std::uint32_t(session_->particles().count()), device_->properties().deviceName,
                  std::string(renderer_->swapchain().presentModeName()), reflectionText(), renderer_->stats()};
    // An explicit wish for ray tracing that cannot be met is answered on the screen as well, not only in the menu and the log.
    state.warn = options_.interactive() && uiTime_ < 12 && (settings_.rayTracing == gfx::RayTracingRequest::On || !deviceNote_.empty()) && !renderer_->rayTraced();
    state.capture = tour_ != nullptr;
    state.benchmark = benchmark_ != nullptr;
    if (benchmark_) state.benchmarkText = benchmark_->caption(benchmarkTime_);

    const auto width = std::uint32_t(window_.width()), height = std::uint32_t(window_.height());
    renderer_->resize(width, height);
    const auto items = tour_ && !tour_->hud() ? std::span<const gfx::HudItem>{} : hud_->build(state, width, height);
    try {
        if (renderer_->render(session_->frame(items))) {
            session_->frameSubmitted();
            ++framesRendered_;
        }
    } catch (const gfx::DeviceLost& error) {
        // One new attempt without ray tracing. A second loss, or a loss in the raster mode, ends the program with a message.
        if (!renderer_->rayTraced() || !deviceNote_.empty()) throw;
        log::error("{}. The graphics are started again with raster reflections.", error.what());
        settings_.rayTracing = gfx::RayTracingRequest::Off;
        deviceNote_ = "the graphics device was lost while ray tracing was active. Raster reflections are used instead.";
        rebuildGraphics("RESTARTING THE GRAPHICS");
    }
}

void Application::updateStatistics(double frameTime) {
    statTime_ += frameTime;
    const double spent = (platform::now() - lastTime_) * 1000, waited = double(renderer_->stats().waitMs);
    statCpu_ += spent - waited;
    if (spent > 250 && longFrames_ < 20) {
        ++longFrames_;
        log::info("Long frame {}: {:.0f} ms, of which waiting for the GPU and presentation {:.0f} ms", framesRendered_, spent, waited);
    }
    if (++statFrames_; statTime_ >= 0.4) {
        shownFps_ = float(statFrames_ / statTime_);
        shownFrameMs_ = float(statTime_ * 1000 / statFrames_);
        shownCpuMs_ = float(statCpu_ / statFrames_);
        statTime_ = statCpu_ = 0;
        statFrames_ = 0;
    }
}

// ---------------------------------------------------------------- input

TickInput Application::playerInput() {
    TickInput input;
    const auto held = [&](Key a, Key b) { return window_.down(a) || window_.down(b) ? 1.0 : 0.0; };
    input.controls = {held(Key::W, Key::Up), held(Key::S, Key::Down), held(Key::D, Key::Right) - held(Key::A, Key::Left), window_.down(Key::Space)};
    input.resetToTrack = std::exchange(resetRequested_, false);
    return input;
}

void Application::handleKeys() {
    if (window_.takePressed(Key::F3)) diagnostics_ = !diagnostics_;
    if (window_.takePressed(Key::F11)) window_.toggleFullscreen();
    if (options_.benchmark || options_.captures) {
        if (window_.takePressed(Key::Escape)) closing_ = true;
        return;
    }
    if (paused_) {
        handleMenu();
        return;
    }
    if (window_.takePressed(Key::Escape)) setPaused(true);
    if (window_.takePressed(Key::Enter)) restartRace();
    if (window_.takePressed(Key::C)) {
        session_->camera().toggle();
        session_->camera().snap();
    }
    if (window_.takePressed(Key::R)) resetRequested_ = true;
    // Key presses meant for the menu have no meaning in the race.
    for (const Key k : {Key::W, Key::S, Key::A, Key::D, Key::Up, Key::Down, Key::Left, Key::Right}) window_.takePressed(k);
}

void Application::setPaused(bool paused) {
    if (paused_ == paused) return;
    paused_ = paused;
    menuSelection_ = 0;
    window_.clearKeys();
    resetRequested_ = false;
}

void Application::restartRace() {
    // Without a fixed seed every race runs a little differently; the log names the seed, so a race can be repeated.
    Simulation& simulation = session_->simulation();
    if (options_.interactive() && !options_.seed && simulation.racing()) {
        const std::uint32_t seed = (simulation.setup().seed * 7919u + 104729u * ++racesStarted_) % 100000u;
        session_->restart(seed);
        log::info("New race, seed {}", seed);
    } else {
        session_->restart();
    }
    stepper_.reset();
    resetRequested_ = false;
}

void Application::handleMenu() {
    constexpr int count = int(MenuCommand::Count);
    if (window_.takePressed(Key::Escape)) {
        setPaused(false);
        return;
    }
    const auto pressed = [&](Key a, Key b) {
        const bool first = window_.takePressed(a), second = window_.takePressed(b);
        return first || second;
    };
    if (pressed(Key::S, Key::Down)) menuSelection_ = (menuSelection_ + 1) % count;
    if (pressed(Key::W, Key::Up)) menuSelection_ = (menuSelection_ + count - 1) % count;
    const auto command = MenuCommand(menuSelection_);
    const int direction = (pressed(Key::D, Key::Right) ? 1 : 0) - (pressed(Key::A, Key::Left) ? 1 : 0);
    if (direction != 0) changeSetting(command, direction);
    if (!window_.takePressed(Key::Enter)) return;
    switch (command) {
        case MenuCommand::Continue: setPaused(false); break;
        case MenuCommand::Restart:
            restartRace();
            setPaused(false);
            break;
        case MenuCommand::Exit: closing_ = true; break;
        default: changeSetting(command, 1); break;
    }
}

void Application::changeSetting(MenuCommand command, int direction) {
    const auto cycle = [&](int value, int count) { return (value + direction + count) % count; };
    switch (command) {
        case MenuCommand::Shadows: settings_.shadowQuality = cycle(settings_.shadowQuality, 3); break;
        case MenuCommand::Reflections: {
            const auto it = std::ranges::find(kReflectionSteps, settings_.reflectionFaces);
            const int index = it == kReflectionSteps.end() ? 1 : int(it - kReflectionSteps.begin());
            settings_.reflectionFaces = kReflectionSteps[std::size_t(cycle(index, int(kReflectionSteps.size())))];
            break;
        }
        case MenuCommand::RayTracing: settings_.rayTracing = gfx::RayTracingRequest(cycle(int(settings_.rayTracing), 3)); break;
        case MenuCommand::TraceQuality: settings_.traceQuality = cycle(settings_.traceQuality, 3); break;
        case MenuCommand::VSync: settings_.vsync = !settings_.vsync; break;
        case MenuCommand::Fullscreen: window_.toggleFullscreen(); return;
        default: return;
    }
    if (command == MenuCommand::RayTracing) {
        savedRequest_ = settings_.rayTracing;
        deviceNote_.clear();
    }
    applyGraphicsSettings();
    if (options_.interactive()) {
        gfx::RenderSettings saved = settings_;
        saved.rayTracing = savedRequest_;
        saveSettings(platform::userDataDirectory(), saved);
    }
}

void Application::applyGraphicsSettings() {
    // A device that was created without ray tracing has to be replaced first, provided that the graphics card can do it at all.
    if (settings_.rayTracing != gfx::RayTracingRequest::Off && !device_->rayTracing() && device_->rayTracingNote().empty() && device_->judgeRayTracing().available)
        rebuildGraphics("PREPARING HARDWARE RAY TRACING");
    else
        renderer_->applySettings(settings_);
}

std::vector<MenuItem> Application::menuItems() const {
    return {{"RESUME", ""},
            {"RESTART", ""},
            {"RAY-TRACED REFLECTIONS", std::format("{}: {}", gfx::name(settings_.rayTracing), renderer_->rayTraced() ? "RAY TRACED" : "RASTER")},
            {"RAY TRACING DETAIL", std::string(kTraceNames[std::size_t(settings_.traceQuality)])},
            {"RASTER REFLECTIONS", std::format("{} CUBE FACE{} PER FRAME", settings_.reflectionFaces, settings_.reflectionFaces == 1 ? "" : "S")},
            {"SHADOWS", std::string(kShadowNames[std::size_t(settings_.shadowQuality)])},
            {"VERTICAL SYNC", settings_.vsync ? "ON" : "OFF"},
            {"FULL SCREEN (F11)", window_.fullscreen() ? "YES" : "NO"},
            {"QUIT", ""}};
}

// ---------------------------------------------------------------- startup

int runGame(const std::vector<std::string>& arguments) {
    const LaunchOptions options = LaunchOptions::parse(arguments);
    // Benchmark, capture and self-test logs lie next to their reports, the usual one in the user profile.
    std::filesystem::path logs = platform::userDataDirectory();
    if (!options.interactive()) {
        logs = outputDirectory(options.benchmark ? "benchmark" : options.captures ? "captures" : options.graphicsCheck ? "graphics" : options.racing() ? "selftest_race" : "selftest");
        std::error_code ignored;
        std::filesystem::create_directories(logs, ignored);
    }
    log::open(logs / "kromka.log");
    for (const std::string& problem : options.problems) {
        log::warning("{}", problem);
        platform::writeConsole("Warning: " + problem + "\n");
    }
    try {
        if (!platform::loaderAvailable()) throw std::runtime_error("No Vulkan loader (vulkan-1.dll) was found. Install a recent graphics driver with Vulkan 1.3 support.");
        Application app(options);
        return app.run();
    } catch (const std::exception& error) {
        std::string reason = error.what();
        if (!reason.empty() && reason[0] >= 'a' && reason[0] <= 'z') reason[0] = char(reason[0] - 'a' + 'A');
        log::error("{}", reason);
        platform::writeConsole("Error: " + reason + "\n");
        if (options.interactive()) platform::showError(reason);  // an automated run must not wait for a button press
        return 2;
    }
}

}  // namespace kromka
