// CPU side of the effects: tyre marks, particles, HUD batching and the cameras.
#pragma once
#include <vector>

#include "../core/font.h"
#include "../core/game.h"
#include "../gen/world_gen.h"
#include "../render/gpu_types.h"

namespace hr {

// ------------------------------------------------------------------ tyre marks
// One strip per wheel and car, built from the physics contacts (position, normal, load, slip).
// Quads are stored in a ring buffer; each quad is independent so strips can be cut anywhere.
// Two kinds of strip share the buffer: rubber laid down by sliding tyres, and the damp tracks
// that wet tyres leave on dry asphalt (these fade within seconds; see shaders/skid.vert).
class SkidMarks {
public:
    static constexpr uint32_t kCapacity = 49152;   // quads; a two-lap race of four cars uses about 20000
    std::vector<SkidVertex> verts;                  // kCapacity * 4
    uint64_t written = 0;                           // quads written since the last reset
    uint32_t dirtyFirst = 0, dirtyCount = 0;        // quads changed since the renderer last uploaded
    bool dirtyAll = true;

    SkidMarks();
    void reset();                                    // restart: remove everything
    void cut();                                      // end all running strips
    void cut(int carIndex);                          // respawn / teleport of one car: end its strips
    void update(int carIndex, const Vehicle& car, const Track& track, float time);   // once per physics tick and car
    uint64_t wetQuads = 0;                           // damp-track quads written since the last reset (diagnostics, tests)
    uint32_t quadCount() const { return static_cast<uint32_t>(std::min<uint64_t>(written, kCapacity)); }
    void clearDirty() { dirtyFirst = 0; dirtyCount = 0; dirtyAll = false; }

private:
    struct Strip {
        bool active = false;
        Vec3 left, right, centre, normal;
        float alpha = 0.0f, v = 0.0f, intensity = 0.0f;
        uint32_t lastQuad = 0;
        bool hasQuad = false;
        Surface surface = Surface::Asphalt;
    };
    Strip strip_[kMaxCars][4];      // rubber
    Strip wet_[kMaxCars][4];        // damp tracks
    void endStrip(Strip& s);
    void pushQuad(Strip& s, Vec3 l, Vec3 r, Vec3 n, float alpha, float v, float wetTime);
    void extend(Strip& s, const WheelState& w, const Track& track, bool want, float intensity, float halfWidth, float pieceLength, float wetTime);
    void markDirty(uint32_t quad);
};

// ------------------------------------------------------------------ particles
struct Particle {
    Vec3 pos, vel;
    float size = 0.1f, growth = 0.0f, life = 0.0f, maxLife = 1.0f, rot = 0.0f, rotVel = 0.0f;
    float r = 1, g = 1, b = 1, a = 1;
    float drag = 1.0f, gravity = 0.0f, soft = 0.3f, hdr = 1.0f, floorY = -1e9f;
    Vec3 normal{0, 1, 0};   // rings: the road surface they lie on
    uint8_t kind = 0;   // 0 puff, 2 chip, 3 spark, 4 water droplet, 5 ring on the water, 6 mist
};

class Particles {
public:
    static constexpr size_t kMax = 7000;            // hard limit of the pool: nothing is allocated while the game runs
    std::vector<Particle> list;
    Rng rng{0xC0FFEE1234ull};                       // visual stream: never touches the driving random numbers
    Particles() { list.reserve(kMax); }
    void clear();
    void emitFromCar(int carIndex, const Vehicle& car, float dt);
    size_t count(uint8_t kind) const;               // live particles of one kind
    uint32_t refused = 0;                           // particles not spawned because the pool was full
    void update(float dt, Vec3 wind);
    // Appends GPU instances; 'light' is the colour of the light falling on the puffs.
    void build(std::vector<ParticleInstance>& out, Vec3 light) const;
    static void addGlow(std::vector<ParticleInstance>& out, Vec3 pos, Vec3 color, float size);

private:
    float carry_[kMaxCars][4] = {}, drops_[kMaxCars][4] = {}, mist_[kMaxCars][4] = {}, ring_[kMaxCars][4] = {};
    void spawn(const Particle& p) { if (list.size() < kMax) list.push_back(p); else ++refused; }
};

// ------------------------------------------------------------------ HUD batch
struct HudColor {
    uint8_t r = 255, g = 255, b = 255, a = 255;
};
inline HudColor hudRgb(float r, float g, float b, float a = 1.0f) {
    auto q = [](float v) { return static_cast<uint8_t>(clampf(v, 0.0f, 1.0f) * 255.0f + 0.5f); };
    return {q(r), q(g), q(b), q(a)};
}

class HudBatch {
public:
    std::vector<HudVertex> v;
    void clear() { v.clear(); }
    void rect(float x, float y, float w, float h, HudColor c);
    void quad(Vec2 a, Vec2 b, Vec2 c2, Vec2 d, HudColor c);
    void tri(Vec2 a, Vec2 b, Vec2 c2, HudColor c);
    // anti-aliased thick line / poly-line / ring segment (angles in radians, clockwise from "up")
    void line(Vec2 a, Vec2 b, float width, HudColor c);
    void polyline(const std::vector<Vec2>& pts, float width, HudColor c, bool closed);
    void arc(Vec2 centre, float radius, float width, float a0, float a1, HudColor c, int segments = 48);
    // text: 'size' is the cap height in pixels; align: 0 left, 1 centre, 2 right. Returns the width.
    float text(const char* utf8, float x, float y, float size, HudColor c, int align = 0, float weight = 0.45f, float outline = 0.8f);
    static float textWidth(const char* utf8, float size);
};

// ------------------------------------------------------------------ cameras
struct CameraView {
    Vec3 pos, target, up{0, 1, 0};
    float fovY = 1.0f;
};

struct CameraObstacle {      // another car, as an oriented box
    Vec3 center, fwd{1, 0, 0}, right{0, 0, 1};
    float halfLength = 2.3f, halfWidth = 1.0f, height = 1.4f;
};
class ChaseCamera {
public:
    bool hood = false;
    void snap() { needSnap_ = true; }
    void addShake(float amount) { shake_ = std::min(shake_ + amount, 1.0f); }
    // 'others': the rival cars; the camera never ends up inside one of them or behind a wall.
    CameraView update(float dt, const VehiclePose& pose, const Vehicle& car, const Track& track, const World& world, const CameraObstacle* others = nullptr, int otherCount = 0);
    float obstruction() const { return 1.0f - distScale_; }   // 0 = free, towards 1 = pulled in close

private:
    bool needSnap_ = true;
    Vec3 pos_, posVel_, look_, lookVel_;
    float yaw_ = 0.0f, yawVel_ = 0.0f, distScale_ = 1.0f, shake_ = 0.0f, time_ = 0.0f, roll_ = 0.0f, fov_ = 1.0f;
    Vec3 hoodUp_{0, 1, 0}, hoodFwd_{1, 0, 0};
};

}  // namespace hr
