// Application layer shared by every platform front end: game loop glue, input actions,
// effects, cameras, HUD, pause menu, diagnostics, benchmarks and the capture mode.
#pragma once
#include <functional>
#include <string>
#include <vector>

#include "../core/game.h"
#include "../gen/car_gen.h"
#include "../gen/textures.h"
#include "../gen/world_gen.h"
#include "../render/renderer.h"
#include "effects.h"

namespace hr {

// Game actions. The platform layer maps physical keys (scan codes, layout independent) to them.
enum class Key { Gas, Brake, Left, Right, Handbrake, Respawn, Restart, Pause, Camera, Diag, ShadowQuality, ReflectionRate, Count };

struct AppConfig {
    std::string exeDir;                 // folder of the executable: shaders\, records and reports live there
    bool timeTrial = false;             // --time-trial: the original solo mode (own records file)
    bool benchmark = false;             // --benchmark: fly-by lap on a prescribed path (the round-one benchmark)
    bool benchRace = false;             // --benchmark --race: the real four-car race with the test driver at the wheel
    bool autopilot = false;             // --autopilot: the test driver steers the player's car (verification runs)
    bool vsync = true;
    float benchSeconds = 60.0f;         // measured part of the benchmark
    float benchWarmup = 3.0f;           // excluded from the statistics
    int textureSize = 512;
    int shadowRes = 2048;
    int cubeFaces = 2;
    uint64_t seed = 1;                  // driving random stream (the errors of the AI drivers)
    bool seedGiven = false;             // --seed: every restart repeats the same race
    RtRequest rt = RtRequest::Auto;     // --rt auto|on|off
};

// One capture of the off-screen verification mode (--shots).
struct Shot {
    const char* name = "shot";
    float s = 0.0f, d = 0.0f;           // car position on the track
    int cam = 0;                        // 0 chase, 1 hood, 2 orbit around the car, 3 free
    float yaw = 0.0f, pitch = 0.2f, dist = 6.0f, fovDeg = 50.0f;   // orbit: yaw 0 = from behind
    Vec3 pos, target;                   // free camera
    int scene = 0;                      // 0 parked on the grid, 1 at speed, 2 handbrake slide, 3 pause, 4 results, 5 diagnostics
    float speed = 0.0f;
    int afterTicks = 30;                // scene 2: physics ticks simulated after the handbrake is released
    bool hud = true;
    int orbitCar = 0;                   // cam 2: which car the camera circles
};

class App {
public:
    bool init(Gpu& gpu, const AppConfig& cfg, uint32_t width, uint32_t height, std::string& error);
    void shutdown();

    // ---- platform hooks (set before init)
    Gpu::InitInfo gpuInfo;                       // how the device was created; needed to recreate it when the reflection mode changes
    std::function<uint64_t()> processMemory;     // working set of the process in bytes (optional)

    // ---- platform events
    void onKey(Key k, bool down);
    void onFocus(bool focused);
    void onResize(uint32_t width, uint32_t height);    // 0 x 0 = minimised
    // One frame; 'dt' is the real time since the previous call. Returns false when the game should close.
    bool frame(double dt);
    bool minimized() const { return minimized_; }
    int exitCode() const { return exitCode_; }
    // What the scripted window test (--window-test) looks at after each of its steps.
    struct Status {
        bool paused = false, minimized = false, hoodCamera = false, diagnostics = false, rayTracing = false;
        uint32_t width = 0, height = 0;          // size of the swap chain images
        uint32_t raceTick = 0, raceNumber = 0;
        uint64_t framesDrawn = 0;
        int menuIndex = 0;
        int penalties = 0;                       // the player's
        int rtRequested = 0;                     // RtRequest as a number
    };
    Status status() const;

    // ---- off-screen verification
    bool renderShot(const Shot& shot, const std::string& file, std::string& error);
    // Solo frames from fixed places on the track (the views of the round-one baseline).
    // 'only' (optional): render just the frames whose name contains this text.
    bool renderShots(const std::string& dir, std::string& error, const char* only = nullptr);
    // Runs a real four-car race with the test driver at the wheel and saves a frame whenever one of
    // the situations of the capture list occurs (grid, close overtake, puddle in the braking zone, ...).
    bool renderRaceShots(const std::string& dir, std::string& error, const char* only = nullptr);
    // Changes the requested reflection path (recreates the device and the renderer).
    bool setReflectionMode(RtRequest request, std::string& error);

    Game game;
    Renderer renderer;
    bool debugNoParticles = false;      // verification frames only

private:
    struct Notice {
        char text[96] = {};
        float left = 0.0f;
        HudColor color;
    };
    // start-up
    bool initRenderer(uint32_t width, uint32_t height, std::string& error);
    // simulation glue
    void simulate(double dt);
    void afterTick();
    void restartRace();
    void handleTeleport(bool restart);
    void setPaused(bool p);
    void pollEvents();
    void notice(HudColor color, const char* fmt, ...);
    DriverInput keyboardInput() const;
    // frame building
    CarRender carRender(int car, const VehiclePose& pose) const;
    void buildInstances(const CarRender* cars, int count, Vec3 camPos);
    bool renderFrame(float simDt, const CameraView& cam);
    CameraView updateCamera(float dt);
    void updatePoses();
    // HUD
    void buildHud(float w, float h);
    void hudPanel(float x, float y, float w, float h, float alpha = 0.42f);
    float hudMono(const char* text, float x, float y, float size, HudColor c, int align);
    void hudRace(float w, float h, float ui);
    void hudTimeTrial(float w, float h, float ui);
    void hudGauges(float w, float h, float ui);
    void hudMap(float w, float h, float ui);
    void hudMessages(float w, float h, float ui);
    void hudPause(float w, float h, float ui);
    void hudResults(float w, float h, float ui);
    void hudResultsTimeTrial(float w, float h, float ui);
    void hudDiagnostics(float w, float h, float ui);
    void hudBenchmark(float w, float h, float ui);
    // benchmarks
    void prepareBenchmark();
    bool benchmarkFrame(double dt);
    bool benchmarkRaceFrame(double dt);
    void finishBenchmark();
    // captures
    bool captureFrame(const std::string& file, const CameraView& cam, std::string& error);

    Gpu* gpu_ = nullptr;
    AppConfig cfg_;
    World world_;
    TextureSet tex_;
    CarModel carModels_[kCarCount];
    SkidMarks skids_;
    Particles particles_;
    HudBatch hud_;
    ChaseCamera camera_;
    std::vector<ParticleInstance> instances_;
    std::vector<Vec2> mapPts_;          // track centre line
    Vec2 mapMin_, mapSize_;
    float mapScale_ = 1.0f;

    bool keys_[static_cast<int>(Key::Count)] = {};
    bool paused_ = false, showDiag_ = false, quit_ = false, minimized_ = false, focused_ = true;
    bool needResize_ = false, resetHistory_ = true, forceHud_ = true;
    int menuIndex_ = 0, exitCode_ = 0;
    uint32_t winW_ = 0, winH_ = 0;
    uint32_t lastRespawn_[kMaxCars] = {};
    uint32_t raceNumber_ = 0;
    uint64_t framesDrawn_ = 0;          // frames handed to the renderer since start-up
    size_t eventCursor_ = 0;
    float animTime_ = 0.0f, settingsFlash_ = 0.0f, lapFlash_ = 0.0f;
    int shownLaps_ = 0, shownPosition_ = 0;
    Notice notices_[4];
    std::string menuError_;             // why the last change of the reflection mode failed (empty = fine)
    CameraView lastCam_;
    VehiclePose poses_[kMaxCars];       // interpolated poses of this frame
    // frame statistics
    double fpsTime_ = 0.0;
    int fpsFrames_ = 0;
    float fps_ = 0.0f, frameMs_ = 0.0f, frameMsMax_ = 0.0f, frameMsMaxAcc_ = 0.0f;
    // benchmark
    std::vector<float> benchSpeed_;     // target speed per track sample (fly-by benchmark)
    std::vector<float> benchFrames_;    // frame times in ms (measured part only)
    double benchClock_ = 0.0, benchMeasured_ = 0.0;
    float benchS_ = 0.0f;
    bool benchStarted_ = false;
    // race benchmark report
    uint32_t benchPasses_ = 0, benchContacts_ = 0, benchWetTicks_ = 0, benchSprayPeak_ = 0;
    double benchGpuFrame_ = 0.0, benchGpuAs_ = 0.0, benchGpuRefl_ = 0.0, benchGpuMain_ = 0.0;
    uint32_t benchGpuSamples_ = 0;
    uint64_t benchMemPeak_ = 0, benchGpuMemPeak_ = 0;
    std::string benchPassLog_;
};

// Writes a 24-bit BMP (own writer, no library). Pixels are tightly packed RGBA8, top row first.
bool writeBmp(const std::string& path, const std::vector<uint8_t>& rgba, uint32_t w, uint32_t h);

}  // namespace hr
