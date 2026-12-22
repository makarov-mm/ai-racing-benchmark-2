#include "app.h"

#include <algorithm>
#include <cstdarg>
#include <cstdio>
#include <cstring>

#include "../core/log.h"

namespace hr {
namespace {

const Vec3 kWind{1.3f, 0.0f, 0.7f};

// 'only' is an optional comma-separated list of name fragments (captures to render).
bool wantedName(const char* name, const char* only) {
    if (!only || !*only) return true;
    std::string list = only;
    size_t pos = 0;
    while (pos <= list.size()) {
        size_t end = list.find(',', pos);
        if (end == std::string::npos) end = list.size();
        if (end > pos && std::strstr(name, list.substr(pos, end - pos).c_str())) return true;
        pos = end + 1;
    }
    return false;
}

const char* modeFileTag(const Renderer& r) {
    if (r.rayTracing()) return "rt";
    return r.rtDecision.requested == RtRequest::On ? "rt_requested_raster_fallback" : "raster";
}

}  // namespace

// ==========================================================================================
// Start-up / shutdown
// ==========================================================================================
bool App::init(Gpu& gpu, const AppConfig& cfg, uint32_t width, uint32_t height, std::string& error) {
    gpu_ = &gpu;
    cfg_ = cfg;
    winW_ = width;
    winH_ = height;
    gpuInfo.rtRequest = cfg.rt;
    const bool solo = cfg.timeTrial || (cfg.benchmark && !cfg.benchRace);
    const bool robot = cfg.autopilot || cfg.benchRace;
    // The two modes keep separate record files; a race driven by the test driver never touches them.
    std::string records;
    if (!cfg.exeDir.empty() && !robot) records = cfg.exeDir + (solo ? "/halcyon_ridge_records.txt" : "/halcyon_ridge_race_records.txt");
    game.init(records, solo ? RaceMode::TimeTrial : RaceMode::Race, cfg.seed);
    game.playerAutopilot = robot;
    buildWorld(world_, game.track, 20260u);
    size_t carTris = 0;
    for (int i = 0; i < kCarCount; ++i) {
        buildCar(carModels_[i], i);
        carTris += carModels_[i].mesh.i.size() / 3;
    }
    generateTextures(tex_, cfg.textureSize, 7u);
    logf("Mode: %s, seed %llu%s.", solo ? "time trial (solo)" : "four-car race, two laps", static_cast<unsigned long long>(cfg.seed), robot ? ", test driver at the wheel" : "");
    logf("World: %zu vertices, %zu triangles, %zu batches, %zu trees. Cars: %d models, %zu triangles.", world_.mesh.v.size(), world_.mesh.i.size() / 3, world_.batches.size(),
         world_.trees.size(), kCarCount, carTris);
    for (const WetZone& z : game.track.water().zones())
        logf("Wet zone %-24s %7.1f - %7.1f m from the start line, deepest %.1f mm, dry passage %.1f m", z.name, static_cast<double>(z.s0), static_cast<double>(z.s1),
             static_cast<double>(z.maxDepthMm), static_cast<double>(z.dryCorridor));
    if (!initRenderer(width, height, error)) return false;

    // mini-map: the centre line of the track, north up
    {
        const Track& t = game.track;
        Vec2 lo{1e9f, 1e9f}, hi{-1e9f, -1e9f};
        for (int i = 0; i < t.count(); ++i) {
            Vec3 p = t.sample(i).pos;
            lo.x = std::min(lo.x, p.x); lo.y = std::min(lo.y, p.z);
            hi.x = std::max(hi.x, p.x); hi.y = std::max(hi.y, p.z);
        }
        mapMin_ = lo;
        mapSize_ = hi - lo;
        mapScale_ = 1.0f / std::max(mapSize_.x, mapSize_.y);
        mapPts_.clear();
        for (int i = 0; i < t.count(); i += 6) {
            Vec3 p = t.sample(i).pos;
            mapPts_.push_back(Vec2{p.x, p.z});
        }
    }
    for (int i = 0; i < kMaxCars; ++i) lastRespawn_[i] = game.cars[i].st.respawnCount;
    shownPosition_ = game.me.position;
    camera_.snap();
    updatePoses();
    lastCam_ = updateCamera(1.0f / 60.0f);
    if (cfg.benchmark && !cfg.benchRace) prepareBenchmark();
    if (cfg.benchRace) {
        benchFrames_.reserve(120000);
        logf("Race benchmark: %.0f s warm-up (the countdown) + %.0f s measured, four cars, seed %llu, frame limiter off.", static_cast<double>(cfg.benchWarmup),
             static_cast<double>(cfg.benchSeconds), static_cast<unsigned long long>(cfg.seed));
    }
    return true;
}

bool App::initRenderer(uint32_t width, uint32_t height, std::string& error) {
    RenderSettings rs;
    rs.vsync = cfg_.vsync;
    rs.shadowRes = cfg_.shadowRes;
    rs.cubeFacesPerFrame = cfg_.cubeFaces;
    rs.rtRequest = cfg_.rt;
    const WaterField& wf = game.track.water();
    RenderInit ri;
    ri.world = &world_;
    ri.cars = carModels_;
    ri.carCount = kCarCount;
    ri.tex = &tex_;
    ri.water = wf.texels().data();
    ri.waterW = WaterField::kNs;
    ri.waterH = WaterField::kNd;
    ri.trackLength = game.track.totalLength();
    ri.waterDMin = WaterField::kDMin;
    ri.waterDMax = WaterField::kDMax;
    if (!renderer.init(*gpu_, cfg_.exeDir + "/shaders", ri, width, height, rs, error)) return false;
    skids_.dirtyAll = true;         // the tyre marks have to be uploaded to the new device
    resetHistory_ = true;
    return true;
}

// The ray-traced and the raster path use devices created with different extensions and feature
// chains, so a change of the requested mode recreates the device and everything that lives on it.
bool App::setReflectionMode(RtRequest request, std::string& error) {
    const RenderSettings keep = renderer.settings;
    renderer.shutdown();
    gpu_->shutdown();
    gpuInfo.rtRequest = request;
    cfg_.rt = request;
    cfg_.shadowRes = keep.shadowRes;
    cfg_.cubeFaces = keep.cubeFacesPerFrame;
    if (!gpu_->init(gpuInfo, error)) return false;
    if (!initRenderer(winW_, winH_, error)) return false;
    logf("Reflection mode changed: requested %s, active %s.", rtRequestName(request), rtPathName(renderer.rtDecision.effective));
    return true;
}

void App::shutdown() {
    renderer.shutdown();
}

// ==========================================================================================
// Platform events
// ==========================================================================================
void App::onKey(Key k, bool down) {
    const int i = static_cast<int>(k);
    const bool was = keys_[i];
    keys_[i] = down;
    if (!down || was) return;                 // act once per press; auto-repeat is ignored
    if (cfg_.benchmark) {
        if (k == Key::Pause) quit_ = true;
        return;
    }
    const int kItems = 4;                     // resume, restart, reflections, quit
    auto cycleReflections = [&](int step) {
        const RtRequest order[3] = {RtRequest::Auto, RtRequest::On, RtRequest::Off};
        int cur = 0;
        for (int n = 0; n < 3; ++n)
            if (order[n] == cfg_.rt) cur = n;
        std::string err;
        menuError_.clear();
        if (!setReflectionMode(order[(cur + step + 3) % 3], err)) {
            // the renderer is gone: there is nothing left to draw with
            logf("FATAL: could not recreate the renderer: %s", err.c_str());
            menuError_ = err;
            quit_ = true;
            exitCode_ = 3;
        }
    };
    switch (k) {
        case Key::Pause:
            setPaused(!paused_);
            break;
        case Key::Restart:
            if (!paused_) {
                restartRace();
            } else if (menuIndex_ == 0) {
                setPaused(false);
            } else if (menuIndex_ == 1) {
                restartRace();
            } else if (menuIndex_ == 2) {
                cycleReflections(1);
            } else {
                quit_ = true;
            }
            break;
        case Key::Gas:
            if (paused_) menuIndex_ = (menuIndex_ + kItems - 1) % kItems;
            break;
        case Key::Brake:
            if (paused_) menuIndex_ = (menuIndex_ + 1) % kItems;
            break;
        case Key::Left:
            if (paused_ && menuIndex_ == 2) cycleReflections(-1);
            break;
        case Key::Right:
            if (paused_ && menuIndex_ == 2) cycleReflections(1);
            break;
        case Key::Respawn:
            // safe recovery: a clear spot behind the last valid progress point, +3 s
            if (!paused_ && game.race.phase == RacePhase::Racing && !game.me.finished && game.respawn(0)) handleTeleport(false);
            break;
        case Key::Camera:
            camera_.hood = !camera_.hood;
            camera_.snap();
            if (paused_) lastCam_ = updateCamera(0.0f);
            break;
        case Key::Diag:
            showDiag_ = !showDiag_;
            break;
        case Key::ShadowQuality: {
            int r = renderer.settings.shadowRes;
            r = r >= 4096 ? 1024 : r * 2;
            renderer.setShadowResolution(r);
            settingsFlash_ = 2.5f;
            break;
        }
        case Key::ReflectionRate: {
            int f = renderer.settings.cubeFacesPerFrame;
            f = f == 1 ? 2 : (f == 2 ? 3 : (f == 3 ? 6 : 1));
            renderer.settings.cubeFacesPerFrame = f;
            settingsFlash_ = 2.5f;
            break;
        }
        default: break;
    }
}

void App::setPaused(bool p) {
    if (p == paused_) return;
    paused_ = p;
    game.paused = p;                          // cars, clocks, AI, contacts: everything stops together
    menuIndex_ = 0;
    if (!p) game.clearAccumulator();          // the paused time never reaches the simulation
}

void App::onFocus(bool focused) {
    focused_ = focused;
    if (!focused) {
        std::memset(keys_, 0, sizeof(keys_));  // nothing stays "held" while the window is in the background
        if (!cfg_.benchmark) setPaused(true);
    }
}

App::Status App::status() const {
    Status st;
    st.paused = paused_;
    st.minimized = minimized_;
    st.hoodCamera = camera_.hood;
    st.diagnostics = showDiag_;
    st.rayTracing = renderer.rayTracing();
    st.width = renderer.width();
    st.height = renderer.height();
    st.raceTick = game.race.tick;
    st.raceNumber = raceNumber_;
    st.framesDrawn = framesDrawn_;
    st.menuIndex = menuIndex_;
    st.penalties = game.me.penaltiesTotal;
    st.rtRequested = static_cast<int>(renderer.rtDecision.requested);
    return st;
}

void App::onResize(uint32_t width, uint32_t height) {
    if (width == 0 || height == 0) {
        minimized_ = true;
        return;
    }
    minimized_ = false;
    if (width != winW_ || height != winH_ || renderer.width() == 0) {
        winW_ = width;
        winH_ = height;
        needResize_ = true;
    }
}

// ==========================================================================================
// Simulation glue
// ==========================================================================================
void App::restartRace() {
    ++raceNumber_;
    // Without --seed every new race gets its own driving seed, so the rivals do not repeat themselves.
    if (!cfg_.seedGiven && !cfg_.benchmark) game.setSeed(cfg_.seed + raceNumber_);
    game.restart();
    game.events.clear();
    setPaused(false);
    menuIndex_ = 0;
    for (Notice& n : notices_) n.left = 0.0f;
    shownPosition_ = game.me.position;
    handleTeleport(true);
}

// restart = true: a new race (every trace of the old one goes); false: the player's car was put back on the track.
void App::handleTeleport(bool restart) {
    for (int i = 0; i < kMaxCars; ++i) lastRespawn_[i] = game.cars[i].st.respawnCount;
    if (restart) {
        skids_.reset();                       // rubber and the damp tracks of wet tyres
        particles_.clear();                   // smoke, dust, spray, rings on the water
        shownLaps_ = 0;
        lapFlash_ = 0.0f;
    } else {
        skids_.cut(0);
    }
    camera_.snap();
    resetHistory_ = true;                     // refresh every reflection probe, restart the exposure
    game.clearAccumulator();
    updatePoses();
    lastCam_ = updateCamera(0.0f);
}

// Runs after every physics tick: effects are driven by the same contact data as the tyres.
// Nothing here feeds back into the simulation (its own random stream, read-only access to the cars).
void App::afterTick() {
    for (int i = 0; i < game.carCount; ++i) {
        const Vehicle& car = game.cars[i].car;
        if (game.cars[i].st.respawnCount != lastRespawn_[i]) {     // a reset inside the game logic
            lastRespawn_[i] = game.cars[i].st.respawnCount;
            if (i == 0) handleTeleport(false);
            else skids_.cut(i);
        }
        skids_.update(i, car, game.track, animTime_);
        particles_.emitFromCar(i, car, kPhysicsDt);
    }
    const Vehicle& car = game.car;
    float shake = 0.0f;
    float speedK = saturate(car.speed() / 35.0f);
    for (const WheelState& w : car.wheel)
        if (w.contact && w.surface == Surface::Kerb) shake += 0.010f * speedK;
        else if (w.contact && (w.surface == Surface::Gravel || w.surface == Surface::Grass)) shake += 0.004f * speedK;
    if (car.impact.valid) shake += std::min(0.7f, car.impact.deltaV * 0.10f);
    if (car.carImpact.valid) shake += std::min(0.6f, car.carImpact.deltaV * 0.12f);
    if (shake > 0.0f) camera_.addShake(shake);
    if (cfg_.benchRace && benchStarted_) {
        bool wet = false;
        for (int i = 0; i < game.carCount; ++i)
            for (const WheelState& w : game.cars[i].car.wheel) wet = wet || (w.contact && w.waterMm > 0.3f);
        if (wet) ++benchWetTicks_;
    }
}

DriverInput App::keyboardInput() const {
    DriverInput in;
    in.gas = keys_[static_cast<int>(Key::Gas)];
    in.brake = keys_[static_cast<int>(Key::Brake)];
    in.left = keys_[static_cast<int>(Key::Left)];
    in.right = keys_[static_cast<int>(Key::Right)];
    in.handbrake = keys_[static_cast<int>(Key::Handbrake)];
    return in;
}

void App::notice(HudColor color, const char* fmt, ...) {
    for (int i = 3; i > 0; --i) notices_[i] = notices_[i - 1];
    Notice& n = notices_[0];
    va_list ap;
    va_start(ap, fmt);
    std::vsnprintf(n.text, sizeof(n.text), fmt, ap);
    va_end(ap);
    n.left = 4.0f;
    n.color = color;
}

// Turns the race events of the last ticks into short notices: every change of the player's
// position is explained (who was passed, who came past, who was penalised).
void App::pollEvents() {
    const HudColor good = hudRgb(0.42f, 0.95f, 0.48f), bad = hudRgb(1.0f, 0.80f, 0.22f), info = hudRgb(0.85f, 0.88f, 0.92f);
    for (const RaceEvent& e : game.events) {
        switch (e.type) {
            case RaceEvent::Pass:
                if (cfg_.benchRace && benchStarted_) {
                    ++benchPasses_;
                    char line[96];
                    std::snprintf(line, sizeof(line), "  %6.2f s  %s passed %s\n", e.time, driverName(game.cars[e.car].id), driverName(game.cars[e.other].id));
                    if (benchPassLog_.size() < 1500) benchPassLog_ += line;
                }
                if (e.car == 0) notice(good, "P%d - YOU PASSED %s", game.me.position, driverName(game.cars[e.other].id));
                else if (e.other == 0) notice(bad, "P%d - %s CAME PAST", game.me.position, driverName(game.cars[e.car].id));
                break;
            case RaceEvent::Reset:
                if (e.car != 0) notice(info, "%s WAS PUT BACK ON THE TRACK: +%d S", driverName(game.cars[e.car].id), static_cast<int>(kRespawnPenalty));
                break;
            case RaceEvent::Finished:
                if (e.car != 0 && game.race.phase != RacePhase::Finished) notice(info, "%s HAS FINISHED", driverName(game.cars[e.car].id));
                break;
            case RaceEvent::Contact:
                if (cfg_.benchRace && benchStarted_) ++benchContacts_;
                break;
            default: break;
        }
    }
    game.events.clear();
}

void App::simulate(double dt) {
    const DriverInput in = keyboardInput();
    bool pending = false;
    auto fn = [&](uint32_t) {
        if (pending) afterTick();
        pending = true;
        return in;
    };
    game.advance(dt, fn);
    if (pending) afterTick();
    pollEvents();
    particles_.update(static_cast<float>(dt), kWind);
    if (game.me.lapsDone != shownLaps_) {
        shownLaps_ = game.me.lapsDone;
        lapFlash_ = 4.0f;
    }
    if (lapFlash_ > 0.0f) lapFlash_ -= static_cast<float>(dt);
    for (Notice& n : notices_)
        if (n.left > 0.0f) n.left -= static_cast<float>(dt);
}

// ==========================================================================================
// Frame
// ==========================================================================================
void App::updatePoses() {
    for (int i = 0; i < game.carCount; ++i) poses_[i] = game.renderPose(i);
}

CameraView App::updateCamera(float dt) {
    CameraObstacle obs[kMaxCars];
    int n = 0;
    for (int i = 1; i < game.carCount; ++i) {
        const Vehicle& v = game.cars[i].car;
        const VehiclePose& p = poses_[i];
        CameraObstacle& o = obs[n++];
        o.fwd = rotate(p.rot, {1, 0, 0});
        o.right = rotate(p.rot, {0, 0, 1});
        o.center = p.pos + rotate(p.rot, v.modelOriginLocal());
        o.halfLength = v.P.halfLength;
        o.halfWidth = v.P.halfWidth;
        o.height = v.P.bodyHeight;
    }
    return camera_.update(dt, poses_[0], game.car, game.track, world_, obs, n);
}

CarRender App::carRender(int ci, const VehiclePose& pose) const {
    const Vehicle& car = game.cars[ci].car;
    const VehicleParams& P = car.P;
    const CarModel& model = carModels_[game.cars[ci].id];
    CarRender cr;
    cr.model = game.cars[ci].id;
    cr.paint = carPaint(cr.model);
    cr.half = Vec3{P.halfLength, 0.17f, P.halfWidth};
    const Mat4 bodyCg = fromQuatTrans(pose.rot, pose.pos);
    cr.body = bodyCg * translation(car.modelOriginLocal());
    cr.fwd = rotate(pose.rot, {1, 0, 0});
    cr.up = rotate(pose.rot, {0, 1, 0});
    cr.right = rotate(pose.rot, {0, 0, 1});
    cr.groundPos = transformPoint(cr.body, Vec3{});
    for (int i = 0; i < 4; ++i) {
        const bool left = i == kFL || i == kRL, front = i < 2;
        // the visual wheel never goes deeper into the arch than the bodywork allows
        float len = std::max(pose.suspLen[i], P.staticLength - 0.06f);
        Mat4 base = bodyCg * translation(car.wheelCenterLocal(i, len));
        if (front) base = base * rotationAxis({0, 1, 0}, -pose.steer);
        if (left) base = base * rotationAxis({0, 1, 0}, kPi);
        cr.wheel[i] = base * rotationAxis({0, 0, 1}, left ? pose.spin[i] : -pose.spin[i]);
        const float calAngle = (front != left) ? 155.0f * kDeg2Rad : 25.0f * kDeg2Rad;
        cr.caliper[i] = base * rotationAxis({0, 0, 1}, calAngle);
    }
    float wheelAngle = clampf(pose.steer * 7.5f, -2.4f, 2.4f);
    cr.steering = cr.body * translation(model.steeringPivot) * rotationAxis(model.steeringAxis, -wheelAngle) * translation(model.steeringPivot * -1.0f);
    for (int i = 0; i < 2; ++i) {
        cr.headPos[i] = transformPoint(cr.body, model.headlight[i]);
        cr.tailPos[i] = transformPoint(cr.body, model.taillight[i]);
    }
    cr.speed = car.speed();
    {   // in daylight the beams hardly show; under the gallery roof they light the road ahead
        const Track& t = game.track;
        float mid = (t.galleryS0() + t.galleryS1()) * 0.5f, half = (t.galleryS1() - t.galleryS0()) * 0.5f;
        float d = std::fabs(t.deltaS(t.sample(car.trackHint).s, mid));
        const float inside = 1.0f - smoothstep(half - 8.0f, half + 12.0f, d);
        cr.beam = lerpf(0.5f, 7.0f, inside);
        cr.tail = lerpf(0.05f, 0.30f, inside);      // in daylight the tail lamps are red lenses, not light sources
    }
    cr.head = 1.0f;
    cr.brake = car.brake > 0.03f ? 1.0f : 0.0f;
    cr.reverse = car.gear < 0 ? 1.0f : 0.0f;
    return cr;
}

void App::buildInstances(const CarRender* cars, int count, Vec3 camPos) {
    instances_.clear();
    for (const GlowDef& gl : world_.glows)
        if (length(gl.pos - camPos) < 700.0f) Particles::addGlow(instances_, gl.pos, gl.color, gl.size);
    // lamps of the cars: a small glow just in front of each lens, only when it faces the camera.
    // In daylight the tail lamps do not glow at all; the brake lights do.
    auto lamp = [&](Vec3 p, Vec3 facing, Vec3 color, float size) {
        Vec3 toCam = normalize(camPos - p);
        float f = saturate(dot(facing, toCam) * 1.4f - 0.1f);
        if (f > 0.01f && color.x + color.y + color.z > 0.01f) Particles::addGlow(instances_, p + toCam * 0.30f, color * f, size);
    };
    for (int c = 0; c < count; ++c) {
        const CarRender& cr = cars[c];
        if (length(cr.groundPos - camPos) > 260.0f) continue;
        for (int i = 0; i < 2; ++i) {
            lamp(cr.headPos[i], cr.fwd, Vec3{1.0f, 0.95f, 0.85f} * (0.40f * cr.head), 0.26f);
            lamp(cr.tailPos[i], cr.fwd * -1.0f, Vec3{1.0f, 0.05f, 0.02f} * (1.5f * cr.brake), 0.22f);
        }
    }
    const TrackSample& ts = game.track.sample(game.car.trackHint);
    Vec3 light = game.track.inGallery(ts.s) ? Vec3{0.50f, 0.46f, 0.42f} : Vec3{1.35f, 1.28f, 1.20f};
    if (!debugNoParticles) particles_.build(instances_, light);
}

bool App::renderFrame(float simDt, const CameraView& cam) {
    FrameParams fp;
    fp.carCount = game.carCount;
    const Vec3 camFwd = normalize(cam.target - cam.pos);
    for (int i = 0; i < game.carCount; ++i) {
        fp.cars[i] = carRender(i, poses_[i]);
        // reflection-probe priority: the player's car always, the others by distance and by being in view
        Vec3 to = fp.cars[i].groundPos - cam.pos;
        float dist = length(to);
        float inView = dot(to, camFwd) > 0.0f ? 1.0f : 0.25f;
        fp.cars[i].importance = i == 0 ? 1.0f : clampf(28.0f / std::max(dist, 1.0f), 0.04f, 1.0f) * inView;
    }
    buildInstances(fp.cars, fp.carCount, cam.pos);
    hud_.clear();
    if (forceHud_) buildHud(static_cast<float>(renderer.width()), static_cast<float>(renderer.height()));
    fp.cam = cam;
    fp.time = animTime_;
    fp.dt = simDt;
    fp.trackLength = game.track.totalLength();
    if (game.race.phase == RacePhase::Countdown && !(cfg_.benchmark && !cfg_.benchRace)) {
        float done = 1.0f - static_cast<float>(game.race.countdownTicks) / static_cast<float>(3 * kPhysicsHz);
        fp.startLights = std::min(5.0f, std::floor(done * 5.0f) + 1.0f);
    }
    fp.resetHistory = resetHistory_;
    fp.particles = &instances_;
    fp.hud = &hud_;
    fp.skids = &skids_;
    Renderer::Result r = renderer.render(fp);
    if (r == Renderer::Result::Ok) { resetHistory_ = false; ++framesDrawn_; }
    if (r == Renderer::Result::NeedResize) needResize_ = true;
    if (r == Renderer::Result::Error) {
        quit_ = true;
        exitCode_ = 4;
        return false;
    }
    return true;
}

bool App::frame(double dt) {
    if (quit_) return false;
    if (dt < 0.0) dt = 0.0;
    // ---- frame statistics (real time, before any clamping)
    fpsTime_ += dt;
    ++fpsFrames_;
    frameMsMaxAcc_ = std::max(frameMsMaxAcc_, static_cast<float>(dt * 1000.0));
    if (fpsTime_ >= 0.5) {
        fps_ = static_cast<float>(fpsFrames_ / fpsTime_);
        frameMs_ = static_cast<float>(fpsTime_ * 1000.0 / fpsFrames_);
        frameMsMax_ = frameMsMaxAcc_;
        fpsTime_ = 0.0;
        fpsFrames_ = 0;
        frameMsMaxAcc_ = 0.0f;
    }
    if (minimized_) return true;
    if (needResize_) {
        std::string err;
        if (renderer.resize(winW_, winH_, err)) {
            needResize_ = false;
            resetHistory_ = true;
        } else if (!err.empty()) {
            logf("Could not recreate the swap chain: %s", err.c_str());
            quit_ = true;
            exitCode_ = 3;
            return false;
        } else {
            return true;   // zero-sized surface: wait for the window to come back
        }
    }
    if (cfg_.benchmark) return cfg_.benchRace ? benchmarkRaceFrame(dt) : benchmarkFrame(dt);

    float simDt = 0.0f;
    if (!paused_) {
        simulate(dt);
        simDt = static_cast<float>(std::min(dt, 0.1));
        animTime_ += simDt;
        updatePoses();
        lastCam_ = updateCamera(simDt);
    }
    if (settingsFlash_ > 0.0f) settingsFlash_ -= static_cast<float>(dt);
    renderFrame(simDt, lastCam_);
    return !quit_;
}

// ==========================================================================================
// Benchmark 1 (--benchmark): one lap along the track in cfg.benchSeconds with the normal renderer.
// Only here the car follows a prescribed trajectory (the round-one benchmark, kept as it was).
// ==========================================================================================
void App::prepareBenchmark() {
    const Track& t = game.track;
    const int n = t.count();
    std::vector<float> base(static_cast<size_t>(n)), tmp(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i) base[static_cast<size_t>(i)] = clampf(std::sqrt(9.0f / std::max(std::fabs(t.sample(i).curvature), 1e-4f)), 15.0f, 58.0f);
    const int win = std::max(1, static_cast<int>(30.0f / t.spacing()));
    for (int i = 0; i < n; ++i) {   // slow down before the corner, not in it
        float m = 1e9f;
        for (int k = -win / 3; k <= win; ++k) m = std::min(m, base[static_cast<size_t>(((i + k) % n + n) % n)]);
        tmp[static_cast<size_t>(i)] = m;
    }
    for (int i = 0; i < n; ++i) {   // smooth
        float s = 0.0f;
        for (int k = -win; k <= win; ++k) s += tmp[static_cast<size_t>(((i + k) % n + n) % n)];
        base[static_cast<size_t>(i)] = s / static_cast<float>(2 * win + 1);
    }
    double lapTime = 0.0;
    for (int i = 0; i < n; ++i) lapTime += static_cast<double>(t.spacing()) / static_cast<double>(base[static_cast<size_t>(i)]);
    const float scale = static_cast<float>(lapTime / static_cast<double>(cfg_.benchSeconds));
    benchSpeed_.resize(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i) benchSpeed_[static_cast<size_t>(i)] = base[static_cast<size_t>(i)] * scale;
    // the warm-up ends on the starting grid, the measured lap begins there
    float s = t.gridS();
    double back = 0.0;
    while (back < static_cast<double>(cfg_.benchWarmup)) {
        int idx = (static_cast<int>(s / t.spacing()) % n + n) % n;
        s = t.wrapS(s - t.spacing());
        back += static_cast<double>(t.spacing()) / static_cast<double>(benchSpeed_[static_cast<size_t>(idx)]);
    }
    benchS_ = s;
    benchFrames_.reserve(60000);
    game.race.phase = RacePhase::Racing;
    game.car.setKinematic(t, benchS_, 0.0f, 20.0f, 1.0f / 60.0f);
    camera_.snap();
    logf("Benchmark: %.0f s warm-up + %.0f s measured, one lap of %.0f m (solo fly-by).", static_cast<double>(cfg_.benchWarmup), static_cast<double>(cfg_.benchSeconds),
         static_cast<double>(t.totalLength()));
}

bool App::benchmarkFrame(double dt) {
    const Track& t = game.track;
    benchClock_ += dt;
    if (benchClock_ >= static_cast<double>(cfg_.benchWarmup)) {
        if (!benchStarted_) {
            benchStarted_ = true;            // the frame that crosses the boundary is not counted
        } else {
            benchFrames_.push_back(static_cast<float>(dt * 1000.0));
            benchMeasured_ += dt;
        }
    }
    const int n = t.count();
    int idx = (static_cast<int>(benchS_ / t.spacing()) % n + n) % n;
    float v = benchSpeed_[static_cast<size_t>(idx)];
    float step = static_cast<float>(std::min(dt, 0.1));
    benchS_ = t.wrapS(benchS_ + v * step);
    game.car.setKinematic(t, benchS_, 0.0f, v, step);
    animTime_ += step;
    particles_.update(step, kWind);
    poses_[0] = game.car.pose();
    lastCam_ = updateCamera(step);
    renderFrame(step, lastCam_);
    if (benchMeasured_ >= static_cast<double>(cfg_.benchSeconds)) {
        finishBenchmark();
        return false;
    }
    return !quit_;
}

// ==========================================================================================
// Benchmark 2 (--benchmark --race): the real race. The countdown is the warm-up; then the frame
// times of cfg.benchSeconds of racing are recorded. The test driver steers the player's car, so
// every run with the same seed simulates the same race whatever the frame rate or reflection mode.
// ==========================================================================================
bool App::benchmarkRaceFrame(double dt) {
    benchClock_ += dt;
    if (benchClock_ >= static_cast<double>(cfg_.benchWarmup)) {
        if (!benchStarted_) {
            benchStarted_ = true;            // the frame that crosses the boundary is not counted
        } else {
            benchFrames_.push_back(static_cast<float>(dt * 1000.0));
            benchMeasured_ += dt;
            const RenderStats& st = renderer.stats;
            if (st.gpuFrameMs >= 0.0f) {
                benchGpuFrame_ += static_cast<double>(st.gpuFrameMs);
                benchGpuAs_ += static_cast<double>(std::max(st.gpuAsMs, 0.0f));
                benchGpuRefl_ += static_cast<double>(st.gpuReflectionMs);
                benchGpuMain_ += static_cast<double>(st.gpuMainMs);
                ++benchGpuSamples_;
            }
            benchSprayPeak_ = std::max(benchSprayPeak_, static_cast<uint32_t>(particles_.count(4) + particles_.count(6)));
            if ((benchFrames_.size() & 63u) == 0u) {
                if (processMemory) benchMemPeak_ = std::max(benchMemPeak_, processMemory());
                benchGpuMemPeak_ = std::max(benchGpuMemPeak_, gpu_->deviceLocalUsage());
            }
        }
    }
    simulate(dt);
    float simDt = static_cast<float>(std::min(dt, 0.1));
    animTime_ += simDt;
    updatePoses();
    lastCam_ = updateCamera(simDt);
    renderFrame(simDt, lastCam_);
    if (benchMeasured_ >= static_cast<double>(cfg_.benchSeconds)) {
        finishBenchmark();
        return false;
    }
    return !quit_;
}

void App::finishBenchmark() {
    if (benchFrames_.empty()) return;
    std::vector<float> sorted = benchFrames_;
    std::sort(sorted.begin(), sorted.end());
    const size_t n = sorted.size();
    double total = 0.0;
    for (float f : benchFrames_) total += static_cast<double>(f);
    const double avgMs = total / static_cast<double>(n);
    const double avgFps = 1000.0 / avgMs;
    auto pct = [&](double p) { return static_cast<double>(sorted[std::min(n - 1, static_cast<size_t>(std::ceil(p * static_cast<double>(n))) - (p > 0.0 ? 1 : 0))]); };
    const double p99 = pct(0.99), p50 = pct(0.50);
    // separate files for the fly-by, the raster race and the ray-traced race; a run that asked for
    // ray tracing but fell back to raster gets its own name and is never filed as a ray-tracing result
    std::string stem = "benchmark";
    if (cfg_.benchRace) stem = std::string("benchmark_race_") + modeFileTag(renderer);
    const std::string csv = cfg_.exeDir + "/" + stem + "_frames.csv";
    if (FILE* f = std::fopen(csv.c_str(), "wb")) {
        std::fprintf(f, "frame,time_s,frame_ms\n");
        double tt = 0.0;
        for (size_t i = 0; i < n; ++i) {
            tt += static_cast<double>(benchFrames_[i]) * 0.001;
            std::fprintf(f, "%zu,%.6f,%.4f\n", i, tt, static_cast<double>(benchFrames_[i]));
        }
        std::fclose(f);
    } else {
        logf("Could not write %s", csv.c_str());
    }
    std::string text;
    char buf[2400];
    std::snprintf(buf, sizeof(buf),
                  "HALCYON RIDGE benchmark: %s\n"
                  "GPU:                 %s\n"
                  "Driver / API:        %s\n"
                  "Resolution:          %ux%u\n"
                  "Present mode:        %s\n"
                  "Frame limiter:       off\n"
                  "Reflections:         requested %s, active path %s\n"
                  "                     %s\n"
                  "Reflection detail:   %s\n"
                  "Shadow maps:         4 x %d px\n"
                  "Reflection probes:   %d cars x %d px cube, %d face(s) per frame\n"
                  "Warm-up (excluded):  %.1f s\n"
                  "Measured time:       %.2f s\n"
                  "Frames:              %zu\n"
                  "Average FPS:         %.2f\n"
                  "Average frame time:  %.3f ms\n"
                  "Median frame time:   %.3f ms\n"
                  "99th percentile:     %.3f ms\n"
                  "Slowest frame:       %.3f ms\n"
                  "Fastest frame:       %.3f ms\n"
                  "Validation messages: %u\n",
                  cfg_.benchRace ? "four-car race, test driver at the wheel" : "solo fly-by lap", gpu_->gpuName.c_str(), gpu_->driverInfo.c_str(), renderer.width(), renderer.height(),
                  renderer.offscreen() ? "off-screen (no presentation)" : Gpu::presentModeName(gpu_->swap.presentMode), rtRequestName(renderer.rtDecision.requested),
                  rtPathName(renderer.rtDecision.effective), renderer.rtDecision.reason.c_str(),
                  renderer.rayTracing() ? "ray-traced at the output resolution, one ray per reflective pixel, no upscaling or history"
                                        : "per-car cube probes; puddles from a mirrored camera at half the output resolution",
                  renderer.settings.shadowRes, game.carCount, renderer.settings.cubeSize, renderer.rayTracing() ? 1 : renderer.settings.cubeFacesPerFrame,
                  static_cast<double>(cfg_.benchWarmup), total * 0.001, n, avgFps, avgMs, p50, p99, static_cast<double>(sorted.back()), static_cast<double>(sorted.front()),
                  gpu_->validationMessages);
    text = buf;
    {   // A frame of more than 100 ms on a machine that averages a few milliseconds means that something outside the
        // game took the GPU or the CPU away (another program rendering, the window being hidden): say so instead of
        // letting such a run pass as a measurement.
        int longFrames = 0;
        for (float ms : benchFrames_)
            if (ms > 100.0f) ++longFrames;
        const uint32_t lost = cfg_.benchRace ? game.lostSteps() : 0;
        if (longFrames == 0 && lost == 0) std::snprintf(buf, sizeof(buf), "Run status:          clean (no frame longer than 100 ms, no physics step lost)\n");
        else
            std::snprintf(buf, sizeof(buf), "Run status:          DISTURBED: %d frame(s) longer than 100 ms, %u physics step(s) lost - the machine was busy with something else; repeat the run\n", longFrames,
                          lost);
        text += buf;
    }
    if (cfg_.benchRace) {
        ResultRow rows[kMaxCars];
        game.classification(rows);
        std::string order;
        for (int i = 0; i < game.carCount; ++i) {
            if (i) order += ", ";
            order += driverName(game.cars[rows[i].car].id);
        }
        std::snprintf(buf, sizeof(buf),
                      "Seed:                %llu\n"
                      "Simulated:           %u physics ticks (%.2f s of race), %u lost steps\n"
                      "State hash:          %016llx at tick %u\n"
                      "Running order:       %s\n"
                      "Overtakes measured:  %u\n%s"
                      "Car contacts:        %u\n"
                      "Wet running:         %.1f s with at least one tyre in standing water\n"
                      "Spray particles:     peak %u (pool limit %zu)\n",
                      static_cast<unsigned long long>(game.seed()), game.race.tick, game.race.raceTime, game.lostSteps(), static_cast<unsigned long long>(game.stateHash()),
                      game.race.tick, order.c_str(), benchPasses_, benchPassLog_.c_str(), benchContacts_, static_cast<double>(benchWetTicks_) * static_cast<double>(kPhysicsDt),
                      benchSprayPeak_, Particles::kMax);
        text += buf;
        if (benchGpuSamples_ > 0) {
            const double k = 1.0 / static_cast<double>(benchGpuSamples_);
            std::snprintf(buf, sizeof(buf),
                          "GPU time per frame:  %.3f ms (timestamps; average of %u frames)\n"
                          "  main view pass:    %.3f ms%s\n"
                          "  reflection passes: %.3f ms (probe faces%s)\n",
                          benchGpuFrame_ * k, benchGpuSamples_, benchGpuMain_ * k, renderer.rayTracing() ? " (includes the inline reflection rays)" : "", benchGpuRefl_ * k,
                          renderer.rayTracing() ? "" : " and the mirrored puddle camera");
            text += buf;
            if (renderer.rayTracing()) {
                std::snprintf(buf, sizeof(buf),
                              "  top-level rebuild: %.3f ms\n"
                              "Ray tracing scene:   %u instances per frame, %u bottom-level structures, %.1f MB\n",
                              benchGpuAs_ * k, renderer.stats.rtInstances, renderer.stats.rtBlas, static_cast<double>(renderer.stats.rtMemoryBytes) / (1024.0 * 1024.0));
                text += buf;
            }
        } else {
            text += "GPU time per frame:  not available (the device has no usable timestamp queries)\n";
        }
        if (benchGpuMemPeak_ > 0) {
            std::snprintf(buf, sizeof(buf), "GPU memory in use:   %.0f MB peak (VK_EXT_memory_budget, this process)\n", static_cast<double>(benchGpuMemPeak_) / (1024.0 * 1024.0));
            text += buf;
        } else {
            text += "GPU memory in use:   not available (VK_EXT_memory_budget is not supported)\n";
        }
        if (benchMemPeak_ > 0) {
            std::snprintf(buf, sizeof(buf), "Process memory:      %.0f MB peak working set\n", static_cast<double>(benchMemPeak_) / (1024.0 * 1024.0));
            text += buf;
        }
    }
    const std::string txt = cfg_.exeDir + "/" + stem + "_result.txt";
    if (FILE* f = std::fopen(txt.c_str(), "wb")) {
        std::fputs(text.c_str(), f);
        std::fclose(f);
    }
    logf("%s", text.c_str());
    logf("Benchmark files: %s, %s", csv.c_str(), txt.c_str());
}

// ==========================================================================================
// Off-screen verification frames
// ==========================================================================================
bool writeBmp(const std::string& path, const std::vector<uint8_t>& rgba, uint32_t w, uint32_t h) {
    FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) return false;
    const uint32_t row = (w * 3 + 3) & ~3u, dataSize = row * h;
    uint8_t hdr[54] = {};
    auto put32 = [&](int o, uint32_t v) { hdr[o] = static_cast<uint8_t>(v); hdr[o + 1] = static_cast<uint8_t>(v >> 8); hdr[o + 2] = static_cast<uint8_t>(v >> 16); hdr[o + 3] = static_cast<uint8_t>(v >> 24); };
    hdr[0] = 'B'; hdr[1] = 'M';
    put32(2, 54 + dataSize);
    put32(10, 54);
    put32(14, 40);
    put32(18, w);
    put32(22, h);
    hdr[26] = 1;
    hdr[28] = 24;
    put32(34, dataSize);
    std::fwrite(hdr, 1, 54, f);
    std::vector<uint8_t> line(row, 0);
    for (uint32_t y = 0; y < h; ++y) {
        const uint8_t* src = &rgba[static_cast<size_t>(h - 1 - y) * w * 4];
        for (uint32_t x = 0; x < w; ++x) {
            line[x * 3 + 0] = src[x * 4 + 2];
            line[x * 3 + 1] = src[x * 4 + 1];
            line[x * 3 + 2] = src[x * 4 + 0];
        }
        std::fwrite(line.data(), 1, row, f);
    }
    std::fclose(f);
    return true;
}

// Renders the current state a few times (probes, exposure) and saves the last frame.
bool App::captureFrame(const std::string& file, const CameraView& cam, std::string& error) {
    resetHistory_ = true;
    for (int i = 0; i < 4; ++i) {
        if (!renderFrame(1.0f / 60.0f, cam)) {
            error = "Rendering failed.";
            return false;
        }
    }
    std::vector<uint8_t> px;
    uint32_t w = 0, h = 0;
    if (!renderer.readPixels(px, w, h) || !writeBmp(file, px, w, h)) {
        error = "Could not write " + file;
        return false;
    }
    return true;
}

bool App::renderShot(const Shot& shot, const std::string& file, std::string& error) {
    if (!renderer.offscreen()) {
        error = "Test frames need the off-screen renderer.";
        return false;
    }
    const Track& t = game.track;
    Vehicle& car = game.car;
    const float fdt = 1.0f / 60.0f;
    showDiag_ = false;
    restartRace();
    camera_.hood = shot.cam == 1;
    forceHud_ = shot.hud;
    auto syncPoses = [&]() {
        for (int i = 0; i < game.carCount; ++i) {
            game.cars[i].prevPose = game.cars[i].curPose = game.cars[i].car.pose();
            poses_[i] = game.cars[i].curPose;
        }
    };

    if (shot.scene == 0) {
        if (shot.s != 0.0f || shot.d != 0.0f) car.reset(t, shot.s, shot.d);
        for (int i = 0; i < 90; ++i)
            for (int c = 0; c < game.carCount; ++c) game.cars[c].car.step(t, DriverInput{}, kPhysicsDt, true);
        syncPoses();
        camera_.snap();
    } else if (shot.scene == 2) {
        // scripted handbrake slide on the main straight: launch, turn in, pull the handbrake while steering,
        // then release and counter-steer the way a keyboard driver would
        game.race.countdownTicks = 1;
        int frameTick = 0;
        auto step = [&](const DriverInput& in) {
            game.tick(in);
            afterTick();
            if (++frameTick % 2 == 0) {
                particles_.update(fdt, kWind);
                animTime_ += fdt;
                syncPoses();
                updateCamera(fdt);
            }
        };
        DriverInput in;
        in.gas = true;
        for (int i = 0; i < 120 * 12 && car.speed() * 3.6f < 88.0f; ++i) step(in);
        in = DriverInput{};
        in.right = true;
        for (int i = 0; i < 24; ++i) step(in);
        in.handbrake = true;
        in.gas = true;
        for (int i = 0; i < 50; ++i) step(in);
        for (int i = 0; i < shot.afterTicks; ++i) {
            float beta = std::atan2(dot(car.vel, car.right()), std::max(dot(car.vel, car.forward()), 0.1f));
            float predicted = beta + 0.25f * dot(car.angVel, car.up());
            in = DriverInput{};
            in.left = predicted < -0.04f;
            in.right = predicted > 0.04f;
            in.gas = i > 60;
            step(in);
        }
        game.events.clear();
    } else {
        // at speed on the track: approach the spot for a second and a half so the chase camera settles
        game.race.phase = RacePhase::Racing;
        game.race.countdownTicks = 0;
        game.race.raceTime = 47.318;
        game.me.lapRunning = true;
        car.handbrake = 0.0f;          // the grid restraint is over (the staged car is moved, not driven)
        float s = t.wrapS(shot.s - shot.speed * 1.5f);
        for (int i = 0; i < 90; ++i) {
            s = t.wrapS(s + shot.speed * fdt);
            car.setKinematic(t, s, shot.d, shot.speed, fdt);
            if (i == 0) camera_.snap();
            syncPoses();
            updateCamera(fdt);
            animTime_ += fdt;
        }
        syncPoses();
        if (shot.scene == 3) { paused_ = true; menuIndex_ = 1; }
        if (shot.scene == 4) {
            game.race.phase = RacePhase::Finished;
            game.race.complete = true;
            game.me.finished = true;
            game.me.lapsDone = kLapsPerRace;
            game.me.lapTimes[0] = 91.204f;
            game.me.lapTimes[1] = 86.871f;
            game.me.totalTime = 178.075f;
            game.me.bestLap = 86.871f;
            game.race.newLapRecord = true;
        }
        if (shot.scene == 5) showDiag_ = true;
    }

    syncPoses();
    CameraView cam = updateCamera(fdt);
    const VehiclePose& pose = poses_[std::clamp(shot.orbitCar, 0, game.carCount - 1)];
    if (shot.cam == 2) {
        Vec3 f = rotate(pose.rot, {1, 0, 0}), r = rotate(pose.rot, {0, 0, 1});
        Vec3 fh = normalize(Vec3{f.x, 0, f.z}), rh = normalize(Vec3{r.x, 0, r.z});
        float cy = std::cos(shot.yaw), sy = std::sin(shot.yaw), cp = std::cos(shot.pitch), sp = std::sin(shot.pitch);
        Vec3 dir = (fh * -cy + rh * sy) * cp + Vec3{0, sp, 0};
        cam.target = pose.pos + Vec3{0, 0.15f, 0};
        cam.pos = cam.target + dir * shot.dist;
        cam.up = {0, 1, 0};
        cam.fovY = shot.fovDeg * kDeg2Rad;
    } else if (shot.cam == 3) {
        cam.pos = shot.pos;
        cam.target = shot.target;
        cam.up = {0, 1, 0};
        cam.fovY = shot.fovDeg * kDeg2Rad;
    }
    lastCam_ = cam;
    bool ok = captureFrame(file, cam, error);
    paused_ = false;
    game.paused = false;
    showDiag_ = false;
    forceHud_ = true;
    return ok;
}

bool App::renderShots(const std::string& dir, std::string& error, const char* only) {
    const Track& t = game.track;
    std::vector<Shot> shots;
    shots.reserve(40);
    auto add = [&](const char* name, float s, int scene, int cam, float speed) {
        Shot sh;
        sh.name = name;
        sh.s = s;
        sh.scene = scene;
        sh.cam = cam;
        sh.speed = speed;
        shots.push_back(sh);
        return &shots.back();
    };
    add("01_grid_chase", 0.0f, 0, 0, 0.0f);
    {
        Shot* s = add("02_car_rear_quarter", 0.0f, 0, 2, 0.0f);
        s->yaw = 0.62f; s->pitch = 0.20f; s->dist = 5.4f; s->fovDeg = 42.0f; s->hud = false;
        s = add("03_car_front_quarter", 0.0f, 0, 2, 0.0f);
        s->yaw = 2.45f; s->pitch = 0.16f; s->dist = 5.6f; s->fovDeg = 42.0f; s->hud = false;
        s = add("04_car_side", 0.0f, 0, 2, 0.0f);
        s->yaw = 1.5708f; s->pitch = 0.07f; s->dist = 6.0f; s->fovDeg = 40.0f; s->hud = false;
    }
    add("05_sweeper", t.segmentStart(1) + 150.0f, 1, 0, 45.0f);
    add("06_gallery", t.galleryS0() + 45.0f, 1, 0, 30.0f);
    add("07_s_bends", t.segmentStart(6) + 20.0f, 1, 0, 30.0f);
    add("08_braking_boards", t.hairpinS() - 135.0f, 1, 0, 42.0f);
    add("09_hairpin", t.hairpinS(), 1, 0, 16.0f);
    add("10_damp_patch", t.hairpin2S() + 62.0f, 1, 0, 22.0f);
    add("11_climb", t.segmentStart(14) + 60.0f, 1, 0, 40.0f);
    add("12_hood_camera", t.segmentStart(8) + 80.0f, 1, 1, 50.0f);
    add("13_handbrake_slide", 0.0f, 2, 0, 0.0f);
    {
        Shot* s = add("13b_tyre_marks", 0.0f, 2, 2, 0.0f);
        s->afterTicks = 200;
        s->yaw = 2.75f; s->pitch = 0.42f; s->dist = 10.0f; s->fovDeg = 55.0f;
    }
    add("14_pause_menu", t.segmentStart(1) + 60.0f, 3, 0, 40.0f);
    add("15_results", 12.0f, 4, 0, 20.0f);
    add("16_diagnostics", t.segmentStart(9) + 20.0f, 5, 0, 18.0f);
    {
        Shot* s = add("17_overview", 0.0f, 0, 3, 0.0f);
        Vec3 c = (t.bounds().lo + t.bounds().hi) * 0.5f;
        s->pos = c + Vec3{-260.0f, 620.0f, 520.0f};
        s->target = c;
        s->fovDeg = 55.0f;
        s->hud = false;
    }
    // close views of the cars on the grid (race mode: the three rivals as well)
    static const char* kNames[kMaxCars][2] = {{"20_avocet_front", "21_avocet_rear"}, {"22_kestrel_front", "23_kestrel_rear"}, {"24_merlin_front", "25_merlin_rear"}, {"26_wren_front", "27_wren_rear"}};
    for (int c = 1; c < game.carCount; ++c) {
        Shot* s = add(kNames[c][0], 0.0f, 0, 2, 0.0f);
        s->orbitCar = c; s->yaw = 2.45f; s->pitch = 0.16f; s->dist = 5.6f; s->fovDeg = 42.0f; s->hud = false;
        s = add(kNames[c][1], 0.0f, 0, 2, 0.0f);
        s->orbitCar = c; s->yaw = 0.62f; s->pitch = 0.20f; s->dist = 5.4f; s->fovDeg = 42.0f; s->hud = false;
    }
    for (const Shot& s : shots) {
        if (!wantedName(s.name, only)) continue;
        std::string file = dir + "/" + s.name + ".bmp";
        if (!renderShot(s, file, error)) return false;
        logf("Test frame written: %s (%u draw calls, %u triangles)", file.c_str(), renderer.stats.drawCalls, renderer.stats.triangles);
    }
    return true;
}

// ==========================================================================================
// Race captures: a real race (test driver in the player's car, the three AI rivals), stepped at
// exactly two physics ticks per frame. Nothing is placed by hand except in the last, staged
// reflection scene. The race is run twice with the same seed: the first run only looks for the
// best moment of each situation of the capture list (closest rival in a puddle, cars side by
// side, ...), the second run - the identical race - saves the frames. The same seed therefore
// gives the same captures in every reflection mode; the log records the tick and the hash of the
// simulation state of every capture.
// ==========================================================================================
bool App::renderRaceShots(const std::string& dir, std::string& error, const char* only) {
    if (!renderer.offscreen()) {
        error = "Captures need the off-screen renderer.";
        return false;
    }
    if (game.race.mode != RaceMode::Race) {
        error = "The race captures need the race mode (do not combine --shots with --time-trial for this set).";
        return false;
    }
    const Track& t = game.track;
    const float fdt = 1.0f / 60.0f;
    game.playerAutopilot = true;
    showDiag_ = false;
    forceHud_ = true;
    game.setSeed(cfg_.seed);
    const bool seedWasGiven = cfg_.seedGiven;

    enum { kGrid, kStart, kSpray, kOvertake, kBraking, kHood, kWetTracks, kPause, kDiag, kFinish, kCount };
    static const char* kName[kCount] = {"01_grid_four_cars",      "02_start_first_corner", "03_rival_spray",   "04_close_overtake", "05_braking_zone_puddle",
                                        "06_hood_view",           "07_wet_tyre_tracks",    "08_pause_menu",    "09_diagnostics",    "10_finish_table"};
    auto wanted = [&](int k) { return wantedName(kName[k], only); };
    const float hp = t.hairpinS();
    int bestFrame[kCount];
    float bestScore[kCount];
    for (int k = 0; k < kCount; ++k) { bestFrame[k] = -1; bestScore[k] = 0.0f; }
    bool taken[kCount] = {};

    for (int pass = 0; pass < 2; ++pass) {
        cfg_.seedGiven = true;                 // the restart must not pick another seed
        restartRace();
        cfg_.seedGiven = seedWasGiven;
        camera_.hood = false;
        uint64_t wetQuadsBefore = 0;
        int wetQuadsRecent = 0, finishFrames = 0;
        bool done = false;
        for (int frame = 0; frame < 60 * 400 && !done; ++frame) {
            for (int k = 0; k < 2; ++k) {
                game.tick(DriverInput{});
                afterTick();
            }
            pollEvents();
            particles_.update(fdt, kWind);
            animTime_ += fdt;
            if (game.me.lapsDone != shownLaps_) { shownLaps_ = game.me.lapsDone; lapFlash_ = 4.0f; }
            if (lapFlash_ > 0.0f) lapFlash_ -= fdt;
            for (Notice& n : notices_)
                if (n.left > 0.0f) n.left -= fdt;
            for (int i = 0; i < game.carCount; ++i) poses_[i] = game.cars[i].curPose;
            lastCam_ = updateCamera(fdt);

            // ---- what is happening in this frame
            const RaceState& r = game.race;
            CarObservation o[kMaxCars];
            for (int i = 0; i < game.carCount; ++i) o[i] = observeCar(t, game.cars[i].car);
            const float sp = o[0].s, speed = game.car.speed();
            float score[kCount] = {};
            wetQuadsRecent = wetQuadsRecent * 19 / 20 + static_cast<int>(skids_.wetQuads - wetQuadsBefore) * 4;
            wetQuadsBefore = skids_.wetQuads;
            if (r.phase == RacePhase::Countdown && r.countdownTicks <= 170 && r.countdownTicks > 160) score[kGrid] = 1.0f;
            if (r.phase == RacePhase::Racing) {
                if (r.raceTime > 5.2 && r.raceTime < 5.3) score[kStart] = 1.0f;
                const float drops = static_cast<float>(std::min<size_t>(particles_.count(4), 160));
                const float filmEnd = t.water().zones().empty() ? 0.0f : t.water().zones()[0].s1;
                const bool pastFilm = t.deltaS(sp, filmEnd) > 0.0f && t.deltaS(sp, filmEnd) < 90.0f;     // the whole field has just crossed the same water
                float ownWater = 0.0f;                 // deepest water under the player's own tyres
                for (const WheelState& w : game.car.wheel) ownWater = std::max(ownWater, w.contact ? w.waterMm : 0.0f);
                for (int j = 1; j < game.carCount; ++j) {
                    const Vehicle& v = game.cars[j].car;
                    const float gap = t.deltaS(o[j].s, sp);          // > 0: the rival is ahead
                    const float lat = std::fabs(o[j].d - o[0].d);
                    float water = 0.0f, wetTyre = 0.0f;
                    for (const WheelState& w : v.wheel) {
                        if (w.contact) water = std::max(water, w.waterMm);
                        if (w.contact && w.waterMm <= 0.0f && w.wet < 0.35f) wetTyre = std::max(wetTyre, w.tyreWet);
                    }
                    const float near = 1.0f / std::max(gap, 7.0f);
                    // a rival a little way ahead with its tyres in standing water, at speed: spray in the air
                    // (what the camera sees shrinks with the square of the distance, so a close car in a film beats a far one in a pool)
                    const float haze = static_cast<float>(std::min<size_t>(particles_.count(6), 400));
                    if (gap > 6.0f && gap < 28.0f && lat < 5.0f && water > 0.3f && v.speed() > 14.0f)
                        score[kSpray] = std::max(score[kSpray], (drops + haze) * near * near * std::min(water + 0.5f, 3.0f) * std::min(v.speed() / 30.0f, 1.5f));
                    // a rival just out of the water: its tyres draw dark tracks on the dry asphalt
                    if (gap > 5.0f && gap < 40.0f && lat < 6.0f && wetTyre > 0.25f && water <= 0.0f && v.speed() > 10.0f)
                        score[kWetTracks] = std::max(score[kWetTracks], static_cast<float>(std::min(wetQuadsRecent, 200)) * near * wetTyre * (ownWater <= 0.0f && pastFilm ? 6.0f : 1.0f));   // best seen from the dry road behind the start film
                    // side by side at speed
                    if (gap > -1.5f && gap < 5.5f && lat > 1.9f && lat < 4.4f && speed > 16.0f && r.raceTime > 8.0) score[kOvertake] = std::max(score[kOvertake], 1.0f / (0.6f + std::fabs(gap - 1.5f)));
                    // hood camera: a rival close ahead
                    if (gap > 8.0f && gap < 40.0f && lat < 4.5f && speed > 22.0f && r.raceTime > 12.0) score[kHood] = std::max(score[kHood], near);
                }
                // the partially wet braking zone before the first hairpin, with the brakes on
                const float toHairpin = t.deltaS(hp, sp);
                if (toHairpin < 84.0f && toHairpin > 50.0f && game.car.brake > 0.15f) score[kBraking] = 1.0f / (1.0f + std::fabs(toHairpin - 72.0f));
                score[kPause] = score[kBraking];
                // diagnostics panel while the player's own tyres are in the water
                if (r.raceTime > 15.0 && ownWater > 0.5f) score[kDiag] = ownWater;
            }
            if (r.phase == RacePhase::Finished) {
                finishFrames = r.complete ? finishFrames + 1 : 0;
                if (finishFrames == 90) score[kFinish] = 1.0f;
                if (finishFrames > 90) done = true;
            }

            if (pass == 0) {
                for (int k = 0; k < kCount; ++k)
                    if (score[k] > bestScore[k]) { bestScore[k] = score[k]; bestFrame[k] = frame; }
                continue;
            }
            // ---- second run: save the frames found in the first
            // Motion check (only with --only sequence): 16 consecutive stills, 0.1 s apart, around the spray moment.
            // They show what a single frame cannot: whether spray, ripples and reflections change smoothly.
            if (only && std::strstr(only, "sequence") && bestFrame[kSpray] >= 0) {
                const int rel = frame - (bestFrame[kSpray] - 30);
                if (rel >= 0 && rel % 6 == 0 && rel / 6 < 16) {
                    char name[64];
                    std::snprintf(name, sizeof(name), "/sequence_spray_%02d.bmp", rel / 6);
                    std::string file = dir + name;
                    if (!captureFrame(file, lastCam_, error)) return false;
                    logf("Capture %s: tick %u, race time %.3f s, state hash %016llx, reflections: %s", file.c_str(), game.race.tick, game.race.raceTime, static_cast<unsigned long long>(game.stateHash()),
                         rtPathName(renderer.rtDecision.effective));
                }
            }
            for (int k = 0; k < kCount; ++k) {
                if (frame != bestFrame[k] || taken[k]) continue;
                taken[k] = true;
                if (!wanted(k)) continue;
                CameraView cam = lastCam_;
                if (k == kHood) {
                    camera_.hood = true;
                    camera_.snap();
                    cam = updateCamera(fdt);
                }
                if (k == kPause) { paused_ = true; menuIndex_ = 2; }
                if (k == kDiag) showDiag_ = true;
                std::string file = dir + "/" + kName[k] + ".bmp";
                const bool ok = captureFrame(file, cam, error);
                paused_ = false;
                showDiag_ = false;
                if (k == kHood) {
                    camera_.hood = false;
                    camera_.snap();
                    lastCam_ = updateCamera(fdt);
                }
                if (!ok) return false;
                logf("Capture %s: tick %u, race time %.3f s, state hash %016llx, reflections: %s, %u draw calls, %u triangles", file.c_str(), game.race.tick, game.race.raceTime,
                     static_cast<unsigned long long>(game.stateHash()), rtPathName(renderer.rtDecision.effective), renderer.stats.drawCalls, renderer.stats.triangles);
            }
        }
        if (pass == 0)
            logf("Capture scan: race of seed %llu simulated (%u ticks); best moments found for %d of %d situations.", static_cast<unsigned long long>(game.seed()), game.race.tick,
                 static_cast<int>(std::count_if(bestFrame, bestFrame + kCount, [](int f) { return f >= 0; })), static_cast<int>(kCount));
    }
    ResultRow rows[kMaxCars];
    game.classification(rows);
    for (int i = 0; i < game.carCount; ++i) {
        const DriverState& st = game.cars[rows[i].car].st;
        logf("Capture race result: P%d %-6s total %.3f s, best lap %.3f s, penalties %d, contacts %u, off-track %u, resets %u, passes made %u%s", rows[i].place,
             driverName(game.cars[rows[i].car].id), static_cast<double>(rows[i].total), static_cast<double>(rows[i].bestLap), rows[i].penalties, st.contacts, st.offTrack, st.resets,
             st.passesMade, rows[i].dnf ? " (DNF)" : "");
    }
    for (int k = 0; k < kCount; ++k)
        if (!taken[k] && wanted(k)) logf("Capture %s: the situation did not occur in this race (seed %llu); no frame was written.", kName[k], static_cast<unsigned long long>(game.seed()));

    // ---- staged scene: the same parked cars and the same camera in every reflection mode.
    // A yellow car stands beyond the top edge of the frame; only its reflection in the pool is in view.
    if (wantedName("11_reflection_offscreen_car", only) || wantedName("12_reflection_paint_glass", only)) {
        cfg_.seedGiven = true;
        restartRace();
        cfg_.seedGiven = seedWasGiven;
        forceHud_ = false;
        const WetZone* pool = nullptr;
        for (const WetZone& z : t.water().zones())
            if (std::strstr(z.name, "Z4")) pool = &z;
        if (pool) {
            const float s0 = pool->s0;
            // The camera stands in the pool and looks down at the water in front of it. The yellow car is parked
            // 9 m ahead, beyond the top edge of the frame: only its mirror image in the water is in view. The blue
            // car stands beside the pool (second view: paint and glass), green and red further back.
            const float camS = s0 + 5.0f, poolD = -2.9f;
            const float place[kMaxCars][2] = {{s0 - 14.0f, 2.4f}, {camS + 6.5f, 1.9f}, {s0 - 26.0f, -2.2f}, {camS + 13.4f, poolD}};
            for (int c = 0; c < game.carCount; ++c) game.cars[c].car.reset(t, t.wrapS(place[c][0]), place[c][1]);
            for (int i = 0; i < 120; ++i)
                for (int c = 0; c < game.carCount; ++c) game.cars[c].car.step(t, DriverInput{}, kPhysicsDt, true);
            for (int c = 0; c < game.carCount; ++c) {
                game.cars[c].prevPose = game.cars[c].curPose = game.cars[c].car.pose();
                poses_[c] = game.cars[c].curPose;
            }
            const uint64_t hash = game.stateHash();
            auto at = [&](float s, float d, float h) {
                TrackSample f = t.frameAt(t.wrapS(s));
                return f.pos + f.right * d + f.up * h;
            };
            struct View { const char* name; Vec3 pos, target; float fov; };
            // Second view: from behind the blue car, skimming along its left flank. At this grazing angle the paint
            // and the side glass mirror what lies ahead on the left: the pool, the bank and the yellow car.
            const View views[2] = {
                {"11_reflection_offscreen_car", at(camS, poolD, 1.50f), at(camS + 2.85f, poolD, 0.0f), 36.0f},
                {"12_reflection_paint_glass", at(camS + 2.7f, 0.34f, 0.98f), at(camS + 12.0f, 1.02f, 0.74f), 38.0f},
            };
            for (const View& v : views) {
                if (!wantedName(v.name, only)) continue;
                CameraView cam;
                cam.pos = v.pos;
                cam.target = v.target;
                cam.up = {0, 1, 0};
                cam.fovY = v.fov * kDeg2Rad;
                lastCam_ = cam;
                std::string file = dir + "/" + v.name + ".bmp";
                if (!captureFrame(file, cam, error)) return false;
                logf("Capture %s: staged scene at the back-straight pool, state hash %016llx, reflections: %s, %u draw calls, %u triangles", file.c_str(),
                     static_cast<unsigned long long>(hash), rtPathName(renderer.rtDecision.effective), renderer.stats.drawCalls, renderer.stats.triangles);
            }
        }
        forceHud_ = true;
    }
    return true;
}

}  // namespace hr
