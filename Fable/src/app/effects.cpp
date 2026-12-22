#include "effects.h"

#include <cstring>

namespace hr {

// ==========================================================================================
// Tyre marks
// ==========================================================================================
SkidMarks::SkidMarks() : verts(static_cast<size_t>(kCapacity) * 4) { reset(); }

void SkidMarks::reset() {
    std::memset(verts.data(), 0, verts.size() * sizeof(SkidVertex));
    written = 0;
    wetQuads = 0;
    dirtyAll = true;
    for (auto& car : strip_) for (Strip& s : car) s = Strip{};
    for (auto& car : wet_) for (Strip& s : car) s = Strip{};
}

void SkidMarks::cut() {
    for (auto& car : strip_) for (Strip& s : car) endStrip(s);
    for (auto& car : wet_) for (Strip& s : car) endStrip(s);
}

void SkidMarks::markDirty(uint32_t quad) {
    if (dirtyCount == 0) { dirtyFirst = quad; dirtyCount = 1; return; }
    uint32_t end = dirtyFirst + dirtyCount;   // exclusive, may run past the capacity (ring)
    uint32_t q = quad < dirtyFirst ? quad + kCapacity : quad;
    if (q >= end) dirtyCount = q - dirtyFirst + 1;
    if (dirtyCount >= kCapacity) dirtyAll = true;
}

void SkidMarks::endStrip(Strip& s) {
    if (s.active && s.hasQuad) {   // fade the last quad out so the strip ends softly
        SkidVertex* q = &verts[static_cast<size_t>(s.lastQuad) * 4];
        q[2].alpha = 0.0f;
        q[3].alpha = 0.0f;
        markDirty(s.lastQuad);
    }
    s.active = false;
    s.hasQuad = false;
    s.intensity = 0.0f;
}

void SkidMarks::cut(int carIndex) {
    for (Strip& st : strip_[carIndex]) endStrip(st);
    for (Strip& st : wet_[carIndex]) endStrip(st);
}

void SkidMarks::pushQuad(Strip& s, Vec3 l, Vec3 r, Vec3 n, float alpha, float v, float wetTime) {
    uint32_t slot = static_cast<uint32_t>(written % kCapacity);
    SkidVertex* q = &verts[static_cast<size_t>(slot) * 4];
    auto put = [&](SkidVertex& o, Vec3 p, float a, float u, float vv, Vec3 nn) {
        Vec3 pp = p + nn * 0.008f;   // just above the surface; the pipeline adds a depth bias as well
        o.x = pp.x; o.y = pp.y; o.z = pp.z; o.alpha = a;
        o.u = u; o.v = vv; o.seq = static_cast<float>(written); o.pad = wetTime > 0.0f ? 1.0f + wetTime : 0.0f;
        o.nx = static_cast<int8_t>(nn.x * 127.0f); o.ny = static_cast<int8_t>(nn.y * 127.0f); o.nz = static_cast<int8_t>(nn.z * 127.0f); o.nw = 0;
    };
    put(q[0], s.left, s.alpha, 0.0f, s.v, s.normal);
    put(q[1], s.right, s.alpha, 1.0f, s.v, s.normal);
    put(q[2], l, alpha, 0.0f, v, n);
    put(q[3], r, alpha, 1.0f, v, n);
    markDirty(slot);
    s.lastQuad = slot;
    s.hasQuad = true;
    ++written;
    if (wetTime > 0.0f) ++wetQuads;
    s.left = l; s.right = r; s.normal = n; s.alpha = alpha; s.v = v;
}

// Continues (or starts / ends) one strip at the current contact patch of a wheel.
void SkidMarks::extend(Strip& s, const WheelState& w, const Track& track, bool want, float intensity, float halfW, float pieceLength, float wetTime) {
    if (s.active && (!want || w.surface != s.surface)) { endStrip(s); if (!want) return; }
    if (!want) return;
    // strip direction = path of the contact patch over the ground
    Vec3 n = w.contactNormal;
    Vec3 path = w.contactVel - n * dot(w.contactVel, n);
    float sp = length(path);
    if (sp < 0.3f) path = w.rollDir; else path = path * (1.0f / sp);
    Vec3 side = normalize(cross(n, path));
    Vec3 c = w.contactPos;
    if (!s.active) {   // start a new strip with zero opacity (soft start)
        s.active = true;
        s.hasQuad = false;
        s.left = c + side * halfW; s.right = c - side * halfW; s.centre = c; s.normal = n;
        s.alpha = 0.0f; s.v = 0.0f; s.surface = w.surface;
        return;
    }
    float d = length(c - s.centre);
    if (d < (wetTime > 0.0f ? 0.5f * pieceLength : 0.10f)) return;   // wait until the patch has moved a little
    if (d > 3.0f) { endStrip(s); return; }                           // teleport-sized jump: never draw a streak across the track
    // split long steps so the strip follows the surface (project every point onto the real road)
    int pieces = std::max(1, static_cast<int>(std::ceil(d / pieceLength)));
    Vec3 l0 = s.left, r0 = s.right;
    float a0 = s.alpha, v0 = s.v;
    Vec3 l1 = c + side * halfW, r1 = c - side * halfW;
    bool cutHere = false;
    for (int k = 1; k <= pieces && !cutHere; ++k) {
        float t = static_cast<float>(k) / static_cast<float>(pieces);
        Vec3 l = lerp(l0, l1, t), r = lerp(r0, r1, t);
        Vec3 nn = n;
        for (Vec3* p : {&l, &r}) {
            SurfaceHit h;
            if (track.raycast(*p + n * 0.35f, -n, 0.8f, h)) {
                bool ok = h.surface == Surface::Asphalt || h.surface == Surface::WetAsphalt || h.surface == Surface::Kerb || h.surface == Surface::Concrete;
                if (!ok) { cutHere = true; break; }   // clip at the edge of the pavement
                *p = h.pos;
                nn = h.normal;
            } else {
                cutHere = true;
                break;
            }
        }
        if (cutHere) break;
        pushQuad(s, l, r, nn, lerpf(a0, intensity, t), v0 + d * t, wetTime);
    }
    if (cutHere) { endStrip(s); return; }
    s.centre = c;
}

void SkidMarks::update(int carIndex, const Vehicle& car, const Track& track, float time) {
    for (int i = 0; i < 4; ++i) {
        const WheelState& w = car.wheel[i];
        const bool paved = w.contact && (w.surface == Surface::Asphalt || w.surface == Surface::WetAsphalt || w.surface == Surface::Kerb || w.surface == Surface::Concrete);
        const float tyreW = (i < 2 ? 0.235f : 0.265f) * car.P.halfWidth / 0.955f;
        // ---- rubber: how hard the tyre is being scrubbed (past the friction peak, actually sliding, loaded)
        {
            Strip& s = strip_[carIndex][i];
            float target = 0.0f;
            if (paved) {
                target = saturate((w.slipNorm - 0.9f) / 1.1f) * saturate(w.slipSpeed / 3.0f) * saturate(w.load / 2200.0f);
                target *= 1.0f - 0.75f * saturate(w.waterMm / 1.5f);          // water between tyre and road: hardly any rubber stays
            }
            s.intensity += (target - s.intensity) * 0.3f;
            Vec3 n = w.contactNormal;
            Vec3 path = w.contactVel - n * dot(w.contactVel, n);
            float sp = length(path);
            if (sp < 0.3f) path = w.rollDir; else path = path * (1.0f / sp);
            float ca = std::fabs(dot(path, w.rollDir)), sa = std::sqrt(std::max(0.0f, 1.0f - ca * ca));
            extend(s, w, track, paved && s.intensity > 0.035f, s.intensity, 0.5f * (tyreW * ca + 0.17f * sa), 0.35f, 0.0f);
        }
        // ---- damp track: a wet tyre rolling on asphalt that is not under water itself
        {
            Strip& s = wet_[carIndex][i];
            float target = paved && w.waterMm <= 0.05f ? saturate(w.tyreWet * 1.3f) * (1.0f - 0.85f * w.wet) : 0.0f;   // hardly visible on asphalt that is damp anyway
            if (car.speed() < 0.5f) target = 0.0f;
            s.intensity += (target - s.intensity) * 0.25f;
            extend(s, w, track, paved && w.waterMm <= 0.05f && s.intensity > 0.05f, s.intensity, 0.5f * tyreW, 1.1f, std::max(time, 0.001f));
        }
    }
}

// ==========================================================================================
// Particles
// ==========================================================================================
void Particles::clear() {
    list.clear();
    rng = Rng{0xC0FFEE1234ull};          // a restarted race shows the same spray again
    refused = 0;
    for (auto& c : carry_) for (float& v : c) v = 0.0f;
    for (auto& c : drops_) for (float& v : c) v = 0.0f;
    for (auto& c : mist_) for (float& v : c) v = 0.0f;
    for (auto& c : ring_) for (float& v : c) v = 0.0f;
}

size_t Particles::count(uint8_t kind) const {
    size_t n = 0;
    for (const Particle& p : list)
        if (p.kind == kind) ++n;
    return n;
}

void Particles::emitFromCar(int ci, const Vehicle& car, float dt) {
    ci = std::clamp(ci, 0, kMaxCars - 1);
    Vec3 up = car.up();
    float speed = car.speed();
    for (int i = 0; i < 4; ++i) {
        const WheelState& w = car.wheel[i];
        if (!w.contact) {            // a wheel in the air throws nothing
            carry_[ci][i] = drops_[ci][i] = mist_[ci][i] = 0.0f;
            continue;
        }
        float slide = saturate((w.slipNorm - 1.0f) / 1.5f) * saturate(w.slipSpeed / 4.0f);
        Vec3 base = w.contactPos + up * 0.05f;
        auto jitter = [&](float s) { return Vec3{rng.range(-s, s), rng.range(-s, s), rng.range(-s, s)}; };

        // ---- water displaced by a loaded, moving tyre: the amount follows depth x contact width x speed
        const bool paved = w.surface == Surface::Asphalt || w.surface == Surface::WetAsphalt || w.surface == Surface::Kerb || w.surface == Surface::Concrete;
        Vec3 patchVel = w.contactVel - w.contactNormal * dot(w.contactVel, w.contactNormal);    // how the patch moves over the road (sign: reversing works too)
        float patchSpeed = length(patchVel);
        if (paved && w.waterMm > 0.25f && patchSpeed > 1.5f && w.load > 250.0f) {
            const float width = (i < 2 ? 0.235f : 0.265f) * car.P.halfWidth / 0.955f;
            const float loadK = saturate(w.load / 3200.0f);
            const float flux = std::min(w.waterMm, 10.0f) * width * patchSpeed * (0.55f + 0.45f * loadK) * (1.0f + 0.6f * slide);   // litres per second, roughly
            Vec3 travel = patchVel * (1.0f / patchSpeed);
            Vec3 sideOut = w.sideDir * ((i == kFL || i == kRL) ? -1.0f : 1.0f);     // away from the car
            Vec3 lateralSlip = w.sideDir * dot(travel, w.sideDir);                    // a sliding tyre ploughs the water sideways
            // 1. low fan of larger drops thrown outwards, and 2. the sheet flung up behind the tyre, breaking into small drops
            drops_[ci][i] += std::min(flux * 9.0f, 150.0f) * dt;
            while (drops_[ci][i] >= 1.0f) {
                drops_[ci][i] -= 1.0f;
                Particle p;
                p.kind = 4;
                const bool fan = rng.uniform() < 0.45f;
                if (fan) {
                    float out = patchSpeed * rng.range(0.10f, 0.26f) + 0.6f;
                    p.pos = base + sideOut * (width * 0.5f) + travel * rng.range(-0.12f, 0.12f);
                    p.vel = car.vel * 0.72f + sideOut * out + lateralSlip * patchSpeed * 0.5f + up * rng.range(0.5f, 1.9f) + jitter(0.5f);
                    p.size = rng.range(0.013f, 0.026f);
                    p.maxLife = rng.range(0.30f, 0.62f);
                } else {
                    float fling = patchSpeed * rng.range(0.18f, 0.42f);
                    p.pos = base - travel * (0.18f + rng.range(0.0f, 0.2f)) + w.sideDir * rng.range(-0.5f, 0.5f) * width;
                    p.vel = car.vel * 0.82f - travel * fling * 0.55f + up * (0.6f + fling * rng.range(0.20f, 0.42f)) + sideOut * rng.range(-0.4f, 1.0f) + jitter(0.4f);
                    p.size = rng.range(0.007f, 0.016f);
                    p.maxLife = rng.range(0.38f, 0.85f);
                }
                p.r = 0.80f; p.g = 0.86f; p.b = 0.93f; p.a = rng.range(0.30f, 0.50f);
                p.drag = 0.9f; p.gravity = 1.0f; p.soft = 0.10f;
                p.floorY = w.contactPos.y + 0.01f;
                spawn(p);
            }
            // 3. fine mist that hangs in the air behind the car. Unlike the drops it does not need deep water: the tread
            // lifts a thin film just as well, so the amount saturates with depth and follows the speed instead.
            const float lifted = (1.0f - std::exp(-w.waterMm / 0.8f)) * saturate((w.waterMm - 0.2f) / 0.4f);
            mist_[ci][i] += std::min(42.0f * lifted * (width / 0.25f) * saturate((patchSpeed - 8.0f) / 20.0f) * (0.55f + 0.45f * loadK), 30.0f) * dt;
            while (mist_[ci][i] >= 1.0f) {
                mist_[ci][i] -= 1.0f;
                Particle p;
                p.kind = 6;
                p.pos = base - travel * rng.range(0.3f, 0.9f) + up * rng.range(0.10f, 0.35f) + jitter(0.12f);
                p.vel = car.vel * rng.range(0.38f, 0.55f) + up * rng.range(0.3f, 1.0f) + sideOut * rng.range(-0.3f, 0.9f) + jitter(0.4f);
                p.rot = rng.range(0.0f, kTwoPi);
                p.rotVel = rng.range(-0.8f, 0.8f);
                p.size = rng.range(0.18f, 0.30f); p.growth = rng.range(0.8f, 1.4f);
                p.maxLife = rng.range(0.9f, 1.7f);
                p.r = 0.80f; p.g = 0.85f; p.b = 0.92f; p.a = 0.085f + 0.05f * saturate(flux / 25.0f);
                p.drag = 2.4f; p.gravity = 0.05f; p.soft = 0.45f;
                spawn(p);
            }
            // 4. the disturbed water: rings left behind every 0.6 m that spread and fade (a short wake)
            ring_[ci][i] += patchSpeed * dt;
            if (ring_[ci][i] >= 0.6f && w.waterMm > 0.8f) {
                ring_[ci][i] = 0.0f;
                Particle p;
                p.kind = 5;
                p.pos = w.contactPos;
                p.normal = w.contactNormal;
                p.vel = Vec3{};
                p.size = width * 0.9f; p.growth = 0.55f + patchSpeed * 0.012f;
                p.maxLife = rng.range(0.7f, 1.1f);
                p.r = p.g = p.b = 1.0f; p.a = 0.20f * saturate(w.waterMm / 3.0f);
                p.drag = 0.0f; p.gravity = 0.0f; p.soft = 0.05f;
                spawn(p);
            }
        } else {
            drops_[ci][i] = mist_[ci][i] = 0.0f;
        }

        // ---- smoke, dust and pebbles (no tyre smoke where the contact is wet)
        float rate = 0.0f;
        const float dryK = 1.0f - saturate(std::max(w.wet * 1.4f, w.waterMm * 4.0f));
        switch (w.surface) {
            case Surface::Asphalt: case Surface::WetAsphalt: case Surface::Kerb: case Surface::Concrete: rate = slide * 70.0f * dryK; break;
            case Surface::Gravel: rate = saturate(speed / 12.0f) * 45.0f + slide * 60.0f; break;
            case Surface::Grass: rate = saturate(speed / 15.0f) * 22.0f + slide * 45.0f; break;
            default: break;
        }
        carry_[ci][i] += rate * dt;
        while (carry_[ci][i] >= 1.0f) {
            carry_[ci][i] -= 1.0f;
            Particle p;
            p.pos = base + jitter(0.08f);
            p.rot = rng.range(0.0f, kTwoPi);
            p.rotVel = rng.range(-1.2f, 1.2f);
            if (paved) {   // tyre smoke: many small puffs instead of a few large ones
                p.vel = w.contactVel * 0.18f + up * rng.range(0.4f, 1.3f) + jitter(0.5f);
                p.size = rng.range(0.16f, 0.26f); p.growth = rng.range(0.7f, 1.2f);
                p.maxLife = rng.range(0.9f, 1.6f);
                p.r = p.g = 0.86f; p.b = 0.9f; p.a = 0.17f * (0.4f + 0.6f * slide);
                p.drag = 1.6f; p.gravity = -0.06f; p.soft = 0.6f;
            } else {
                bool chip = rng.uniform() < 0.32f;
                bool gravel = w.surface == Surface::Gravel;
                if (chip) {   // pebbles / clods: small opaque chips on a ballistic path that land on the ground
                    p.kind = 2;
                    p.vel = w.contactVel * 0.25f - w.rollDir * rng.range(1.0f, 5.0f) + up * rng.range(1.5f, 4.5f) + jitter(1.4f);
                    p.size = gravel ? rng.range(0.012f, 0.03f) : rng.range(0.02f, 0.045f);
                    p.maxLife = rng.range(0.6f, 1.2f);
                    if (gravel) { p.r = 0.50f; p.g = 0.47f; p.b = 0.42f; } else { p.r = 0.20f; p.g = 0.25f; p.b = 0.10f; }
                    p.a = 1.0f; p.drag = 0.3f; p.gravity = 1.0f; p.soft = 0.05f;
                    p.floorY = w.contactPos.y + 0.01f;
                } else {      // dust
                    p.vel = w.contactVel * 0.22f + up * rng.range(0.3f, 1.2f) + jitter(0.7f);
                    p.size = rng.range(0.25f, 0.45f); p.growth = rng.range(1.0f, 2.0f);
                    p.maxLife = rng.range(1.0f, 2.2f);
                    if (gravel) { p.r = 0.72f; p.g = 0.64f; p.b = 0.52f; } else { p.r = 0.50f; p.g = 0.46f; p.b = 0.32f; }
                    p.a = gravel ? 0.20f : 0.12f;
                    p.drag = 1.4f; p.gravity = 0.03f; p.soft = 0.6f;
                }
            }
            spawn(p);
        }
    }
    // sparks when metal scrapes along a barrier
    if (car.impact.valid && car.impact.slideSpeed > 7.0f && car.impact.deltaV > 0.05f &&
        (car.impact.type == WallType::Guardrail || car.impact.type == WallType::Concrete || car.impact.type == WallType::GalleryWall || car.impact.type == WallType::GalleryColumns)) {
        int n = std::min(14, 3 + static_cast<int>(car.impact.slideSpeed * 0.25f));
        Vec3 slide = car.vel - car.impact.normal * dot(car.vel, car.impact.normal);
        for (int k = 0; k < n; ++k) {
            Particle p;
            p.kind = 3;
            p.pos = car.impact.pos + Vec3{rng.range(-0.15f, 0.15f), rng.range(-0.15f, 0.25f), rng.range(-0.15f, 0.15f)};
            p.vel = slide * rng.range(0.35f, 0.8f) + car.impact.normal * rng.range(1.0f, 5.0f) + Vec3{rng.range(-2.0f, 2.0f), rng.range(0.5f, 4.5f), rng.range(-2.0f, 2.0f)};
            p.size = rng.range(0.008f, 0.016f);
            p.maxLife = rng.range(0.22f, 0.6f);
            p.r = 1.0f; p.g = rng.range(0.55f, 0.8f); p.b = 0.25f; p.a = 1.0f;
            p.drag = 0.6f; p.gravity = 1.0f; p.hdr = 26.0f;
            spawn(p);
        }
    }
}

void Particles::update(float dt, Vec3 wind) {
    size_t n = 0;
    for (size_t i = 0; i < list.size(); ++i) {
        Particle p = list[i];
        p.life += dt;
        if (p.life >= p.maxLife) continue;
        float dragK = std::exp(-p.drag * dt);
        const float windK = (p.kind == 0 || p.kind == 6) ? 1.0f : (p.kind == 5 ? 0.0f : 0.15f);
        Vec3 rel = p.vel - wind * windK;
        p.vel = wind * windK + rel * dragK;
        p.vel.y -= 9.81f * p.gravity * dt;
        p.pos += p.vel * dt;
        if (p.kind == 4 && p.pos.y < p.floorY) continue;   // a droplet ends where it lands
        if (p.pos.y < p.floorY) {   // chips bounce once and come to rest
            p.pos.y = p.floorY;
            p.vel.y = -p.vel.y * 0.3f;
            p.vel.x *= 0.5f; p.vel.z *= 0.5f;
        }
        p.size += p.growth * dt;
        p.rot += p.rotVel * dt;
        list[n++] = p;
    }
    list.resize(n);
}

void Particles::build(std::vector<ParticleInstance>& out, Vec3 light) const {
    auto q = [](float v) { return static_cast<uint8_t>(clampf(v, 0.0f, 1.0f) * 255.0f + 0.5f); };
    for (const Particle& p : list) {
        ParticleInstance pi{};
        float t = p.life / p.maxLife;
        float fade = (p.kind == 0 || p.kind == 6) ? smoothstep(0.0f, 0.12f, t) * (1.0f - t) * (1.0f - t)
                     : (p.kind == 3 ? 1.0f - t : (p.kind == 5 ? (1.0f - t) * smoothstep(0.0f, 0.15f, t) : 1.0f - smoothstep(0.75f, 1.0f, t)));
        pi.x = p.pos.x; pi.y = p.pos.y; pi.z = p.pos.z; pi.size = p.size;
        Vec3 col{p.r, p.g, p.b};
        float hdr = p.hdr;
        if (p.kind != 3) {   // lit by the scene: store the colour in an HDR range of 0..8
            col = col * light;
            hdr = 8.0f;
            col = col * (1.0f / 8.0f);
        }
        if (p.kind == 3) { Vec3 ax = p.vel * 0.035f; pi.ax = ax.x; pi.ay = ax.y; pi.az = ax.z; }
        if (p.kind == 4) { Vec3 ax = p.vel * 0.016f; pi.ax = ax.x; pi.ay = ax.y; pi.az = ax.z; }      // short motion streak
        if (p.kind == 5) { pi.ax = p.normal.x; pi.ay = p.normal.y; pi.az = p.normal.z; }
        pi.rot = p.rot;
        pi.r = q(col.x); pi.g = q(col.y); pi.b = q(col.z); pi.a = q(p.a * fade);
        pi.kind = p.kind;
        pi.soft = q(p.soft / 4.0f);
        pi.hdr = q(hdr / 64.0f);
        out.push_back(pi);
    }
}

void Particles::addGlow(std::vector<ParticleInstance>& out, Vec3 pos, Vec3 color, float size) {
    auto q = [](float v) { return static_cast<uint8_t>(clampf(v, 0.0f, 1.0f) * 255.0f + 0.5f); };
    float m = std::max(color.x, std::max(color.y, color.z));
    if (m <= 1e-4f) return;
    float hdr = std::min(m, 64.0f);
    ParticleInstance pi{};
    pi.x = pos.x; pi.y = pos.y; pi.z = pos.z; pi.size = size;
    pi.r = q(color.x / hdr); pi.g = q(color.y / hdr); pi.b = q(color.z / hdr); pi.a = 255;
    pi.kind = 1;
    pi.soft = q(0.25f / 4.0f);
    pi.hdr = q(hdr / 64.0f);
    out.push_back(pi);
}

// ==========================================================================================
// HUD batch
// ==========================================================================================
namespace {
HudVertex hv(Vec2 p, Vec2 uv, HudColor c, uint8_t mode, uint8_t weight = 0, uint8_t outline = 0) {
    return {p.x, p.y, uv.x, uv.y, c.r, c.g, c.b, c.a, mode, weight, outline, 0};
}
}  // namespace

void HudBatch::quad(Vec2 a, Vec2 b, Vec2 c2, Vec2 d, HudColor c) {
    v.push_back(hv(a, {0, 0}, c, 0)); v.push_back(hv(b, {1, 0}, c, 0)); v.push_back(hv(c2, {1, 1}, c, 0));
    v.push_back(hv(a, {0, 0}, c, 0)); v.push_back(hv(c2, {1, 1}, c, 0)); v.push_back(hv(d, {0, 1}, c, 0));
}
void HudBatch::rect(float x, float y, float w, float h, HudColor c) { quad({x, y}, {x + w, y}, {x + w, y + h}, {x, y + h}, c); }
void HudBatch::tri(Vec2 a, Vec2 b, Vec2 c2, HudColor c) {
    v.push_back(hv(a, {0, 0}, c, 0)); v.push_back(hv(b, {0, 0}, c, 0)); v.push_back(hv(c2, {0, 0}, c, 0));
}
void HudBatch::line(Vec2 a, Vec2 b, float width, HudColor c) {
    Vec2 d = normalize(b - a);
    Vec2 n{-d.y, d.x};
    float h = width * 0.5f + 1.0f;                 // one extra pixel for the anti-aliased fringe
    float e = h / std::max(width * 0.5f, 0.5f);    // uv.y range so that |uv.y| = 1 lies on the visual edge + fringe
    Vec2 p0 = a + n * h, p1 = b + n * h, p2 = b - n * h, p3 = a - n * h;
    v.push_back(hv(p0, {0, e}, c, 2)); v.push_back(hv(p1, {1, e}, c, 2)); v.push_back(hv(p2, {1, -e}, c, 2));
    v.push_back(hv(p0, {0, e}, c, 2)); v.push_back(hv(p2, {1, -e}, c, 2)); v.push_back(hv(p3, {0, -e}, c, 2));
}
void HudBatch::polyline(const std::vector<Vec2>& pts, float width, HudColor c, bool closed) {
    size_t n = pts.size();
    if (n < 2) return;
    float h = width * 0.5f + 1.0f, e = h / std::max(width * 0.5f, 0.5f);
    std::vector<Vec2> L(n), R(n);
    for (size_t i = 0; i < n; ++i) {
        bool hasPrev = closed || i > 0, hasNext = closed || i + 1 < n;
        Vec2 d0 = hasPrev ? normalize(pts[i] - pts[(i + n - 1) % n]) : normalize(pts[i + 1] - pts[i]);
        Vec2 d1 = hasNext ? normalize(pts[(i + 1) % n] - pts[i]) : d0;
        Vec2 n0{-d0.y, d0.x}, n1{-d1.y, d1.x};
        Vec2 m = normalize(n0 + n1);
        float s = 1.0f / std::max(dot(m, n0), 0.4f);
        L[i] = pts[i] + m * (h * s);
        R[i] = pts[i] - m * (h * s);
    }
    size_t segs = closed ? n : n - 1;
    for (size_t i = 0; i < segs; ++i) {
        size_t j = (i + 1) % n;
        v.push_back(hv(L[i], {0, e}, c, 2)); v.push_back(hv(L[j], {1, e}, c, 2)); v.push_back(hv(R[j], {1, -e}, c, 2));
        v.push_back(hv(L[i], {0, e}, c, 2)); v.push_back(hv(R[j], {1, -e}, c, 2)); v.push_back(hv(R[i], {0, -e}, c, 2));
    }
}
void HudBatch::arc(Vec2 centre, float radius, float width, float a0, float a1, HudColor c, int segments) {
    std::vector<Vec2> pts;
    int n = std::max(2, static_cast<int>(std::ceil(std::fabs(a1 - a0) / kTwoPi * static_cast<float>(segments))));
    for (int i = 0; i <= n; ++i) {
        float a = lerpf(a0, a1, static_cast<float>(i) / static_cast<float>(n));
        pts.push_back(centre + Vec2{std::sin(a), -std::cos(a)} * radius);
    }
    polyline(pts, width, c, false);
}
float HudBatch::textWidth(const char* utf8, float size) { return font::textWidth(utf8) * size; }
float HudBatch::text(const char* utf8, float x, float y, float size, HudColor c, int align, float weight, float outline) {
    float w = textWidth(utf8, size);
    if (align == 1) x -= w * 0.5f; else if (align == 2) x -= w;
    const float unit = size / font::kCap;          // pixels per design unit
    float pen = x;
    const char* p = utf8;
    bool first = true;
    uint8_t wq = static_cast<uint8_t>(clampf(weight, 0.0f, 1.0f) * 255.0f), oq = static_cast<uint8_t>(clampf(outline, 0.0f, 1.0f) * 255.0f);
    while (uint32_t cp = font::nextCodepoint(p)) {
        int gi = font::glyphIndex(cp);
        if (!first) pen += font::kLetterGap * unit;
        first = false;
        if (gi < 0) { pen += font::spaceWidth() * unit; continue; }
        const font::GlyphInfo& g = font::glyph(gi);
        // the atlas cell covers x in [-2, 10] and y in [-4, 14] design units (y up); y is the baseline
        float x0 = pen - 2.0f * unit, x1 = pen + 10.0f * unit;
        float y0 = y - 14.0f * unit, y1 = y + 4.0f * unit;
        v.push_back(hv({x0, y0}, {g.u0, g.v0}, c, 1, wq, oq)); v.push_back(hv({x1, y0}, {g.u1, g.v0}, c, 1, wq, oq)); v.push_back(hv({x1, y1}, {g.u1, g.v1}, c, 1, wq, oq));
        v.push_back(hv({x0, y0}, {g.u0, g.v0}, c, 1, wq, oq)); v.push_back(hv({x1, y1}, {g.u1, g.v1}, c, 1, wq, oq)); v.push_back(hv({x0, y1}, {g.u0, g.v1}, c, 1, wq, oq));
        pen += g.width * unit;
    }
    return w;
}

// ==========================================================================================
// Cameras
// ==========================================================================================
CameraView ChaseCamera::update(float dt, const VehiclePose& pose, const Vehicle& car, const Track& track, const World& world, const CameraObstacle* others, int otherCount) {
    time_ += dt;
    shake_ *= std::exp(-5.5f * dt);
    Vec3 f = rotate(pose.rot, {1, 0, 0}), u = rotate(pose.rot, {0, 1, 0}), r = rotate(pose.rot, {0, 0, 1});
    float speed = car.speed();
    float targetFov = (58.0f + 13.0f * saturate(speed / 70.0f)) * kDeg2Rad;
    if (needSnap_) fov_ = targetFov;
    fov_ += (targetFov - fov_) * expBlend(4.0f, dt);
    // decaying shake from kerbs and impacts
    Vec3 jitter{(valueNoise(time_ * 31.0f, 1.3f) - 0.5f), (valueNoise(time_ * 37.0f, 7.7f) - 0.5f), (valueNoise(time_ * 29.0f, 4.1f) - 0.5f)};
    jitter = jitter * (shake_ * 0.09f);
    CameraView cv;
    cv.fovY = fov_;

    if (hood) {
        // bonnet camera: rigid position, slightly smoothed orientation
        if (needSnap_) { hoodUp_ = u; hoodFwd_ = f; }
        hoodUp_ = normalize(lerp(hoodUp_, u, expBlend(14.0f, dt)));
        hoodFwd_ = normalize(lerp(hoodFwd_, f, expBlend(22.0f, dt)));
        Vec3 origin = pose.pos + rotate(pose.rot, car.modelOriginLocal());
        cv.pos = origin + f * 1.02f + u * 1.10f + jitter * 0.5f;
        cv.target = cv.pos + hoodFwd_ * 10.0f - hoodUp_ * 1.25f;
        cv.up = hoodUp_;
        cv.fovY = fov_ + 6.0f * kDeg2Rad;
        needSnap_ = false;
        pos_ = cv.pos;
        return cv;
    }

    // --- direction the camera sits behind: body heading blended towards the direction of travel
    Vec3 fh = normalize(Vec3{f.x, 0.0f, f.z}, {1, 0, 0});
    Vec3 dir = fh;
    float fwdSpeed = dot(car.vel, f);
    Vec3 vh{car.vel.x, 0.0f, car.vel.z};
    float vhl = length(vh);
    if (fwdSpeed > 1.0f && vhl > 4.0f) {
        float w = saturate((vhl - 4.0f) / 10.0f) * 0.55f;   // in a slide: half-way between car and motion
        dir = normalize(lerp(fh, vh * (1.0f / vhl), w), fh);
    }
    float targetYaw = std::atan2(dir.z, dir.x);
    if (needSnap_) { yaw_ = targetYaw; yawVel_ = 0.0f; }
    float diff = wrapAngle(targetYaw - yaw_);
    float yawTarget = yaw_ + diff;
    yaw_ = springDamp(yaw_, yawTarget, yawVel_, 0.085f, dt);
    Vec3 back{std::cos(yaw_), 0.0f, std::sin(yaw_)};

    // --- desired position: 5.5..7 m behind, about 2 m above the road, following the gradient a little
    const TrackSample& ts = track.sample(car.trackHint);
    float grade = ts.tangent.y * dot(back, normalize(Vec3{ts.tangent.x, 0, ts.tangent.z}));
    float dist = 5.7f + 1.1f * saturate(speed / 60.0f);
    Vec3 anchor = pose.pos + Vec3{0.0f, 0.45f, 0.0f};
    Vec3 offs = back * (-dist) + Vec3{0.0f, 1.22f - grade * dist * 0.75f, 0.0f};
    // --- keep the camera inside the barriers and under the gallery roof
    float tHit = 1.0f;
    float wallT;
    if (track.segmentHitsWall(anchor, anchor + offs, car.trackHint, wallT)) tHit = std::min(tHit, wallT * 0.9f - 0.04f);
    // ...and out of the other cars: the line of sight is cut where it enters a rival's box (grown by 0.45 m)
    for (int k = 0; k < otherCount; ++k) {
        const CameraObstacle& o = others[k];
        const float grow = 0.45f;
        Vec3 a = anchor - o.center, d = offs;
        float t0 = 0.0f, t1 = 1.0f;
        bool hit = true;
        const Vec3 axes[3] = {o.fwd, cross(o.fwd, o.right) * -1.0f, o.right};
        const float half[3] = {o.halfLength + grow, o.height * 0.5f + grow, o.halfWidth + grow};
        const float centreOff[3] = {0.0f, o.height * 0.5f, 0.0f};
        for (int ax = 0; ax < 3 && hit; ++ax) {
            float pa = dot(a, axes[ax]) - centreOff[ax], pd = dot(d, axes[ax]);
            if (std::fabs(pd) < 1e-5f) { hit = std::fabs(pa) <= half[ax]; continue; }
            float ta = (-half[ax] - pa) / pd, tb = (half[ax] - pa) / pd;
            if (ta > tb) std::swap(ta, tb);
            t0 = std::max(t0, ta);
            t1 = std::min(t1, tb);
            hit = t0 <= t1;
        }
        if (hit) tHit = std::min(tHit, t0 * 0.92f - 0.03f);
    }
    // never closer than just behind the own tail: when there is no room the camera rises instead of entering the car
    const float minScale = (car.P.halfLength + 0.55f) / dist;
    tHit = std::max(minScale, tHit);
    if (needSnap_ || tHit < distScale_) distScale_ = tHit;                 // pull in immediately...
    else distScale_ += (tHit - distScale_) * expBlend(1.8f, dt);           // ...and ease back out
    Vec3 desired = anchor + offs * distScale_;
    desired.y += (1.0f - distScale_) * 1.25f;                              // look over the roof when squeezed
    float ground = world.heightAt(desired.x, desired.z);
    SurfaceHit sh;
    if (track.raycast(desired + Vec3{0, 3.0f, 0}, {0, -1, 0}, 8.0f, sh)) ground = sh.pos.y;
    desired.y = std::max(desired.y, ground + 0.7f);
    if (track.inGallery(ts.s)) desired.y = std::min(desired.y, ts.pos.y + 4.3f);

    Vec3 lookAt = pose.pos + f * (2.6f + speed * 0.055f) + Vec3{0.0f, 0.65f, 0.0f};
    if (needSnap_) { pos_ = desired; posVel_ = {}; look_ = lookAt; lookVel_ = {}; roll_ = 0.0f; }
    pos_ = springDamp(pos_, desired, posVel_, 0.055f, dt);
    look_ = springDamp(look_, lookAt, lookVel_, 0.045f, dt);
    // --- a few degrees of roll with the car, never more
    float targetRoll = clampf(std::asin(clampf(r.y, -1.0f, 1.0f)) * 0.45f, -0.05f, 0.05f);
    roll_ += (targetRoll - roll_) * expBlend(5.0f, dt);
    Vec3 viewDir = normalize(look_ - pos_, fh);
    Vec3 right = normalize(cross(viewDir, Vec3{0, 1, 0}), {0, 0, 1});
    cv.pos = pos_ + jitter;
    cv.target = look_ + jitter * 0.5f;
    cv.up = normalize(Vec3{0, 1, 0} * std::cos(roll_) + right * std::sin(roll_));
    needSnap_ = false;
    return cv;
}

}  // namespace hr
