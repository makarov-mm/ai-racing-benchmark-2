#include "effects/EffectsSystem.h"
#include <cmath>
#include <algorithm>

namespace sc {

EffectsSystem::EffectsSystem() {
    skidVerts_.resize(static_cast<size_t>(MAX_SKID_QUADS) * 6);
    particles_.resize(MAX_PARTICLES);
    clearAll();
}

void EffectsSystem::clearAll(uint64_t seed) {
    breakAllStrips();
    skidWriteHead_ = 0;
    activeSkidQuads_ = 0;
    skidDirty_ = true;
    for (auto& v : skidVerts_) v = {};
    for (auto& p : particles_) p.alive = false;
    for (int c = 0; c < MAX_CARS; ++c) {
        emitAccum_[static_cast<size_t>(c)].fill(0.0f);
        sprayFanAccum_[static_cast<size_t>(c)].fill(0.0f);
        spraySheetAccum_[static_cast<size_t>(c)].fill(0.0f);
        sprayMistAccum_[static_cast<size_t>(c)].fill(0.0f);
        wakeAccum_[static_cast<size_t>(c)].fill(0.0f);
    }
    telemetry_ = {};
    rng_ = Rng(seed ? seed : 0x5EEDEFEC75ULL);
}

void EffectsSystem::breakAllStrips() {
    for (int c = 0; c < MAX_CARS; ++c) breakCarStrips(c);
}

void EffectsSystem::breakCarStrips(int carIndex) {
    if (carIndex < 0 || carIndex >= MAX_CARS) return;
    for (auto& ws : wheelStrips_[static_cast<size_t>(carIndex)]) {
        ws.active = false;
    }
}

void EffectsSystem::appendSkidQuad(const SkidVertex& v0, const SkidVertex& v1, const SkidVertex& v2, const SkidVertex& v3) {
    size_t base = static_cast<size_t>(skidWriteHead_) * 6;
    skidVerts_[base + 0] = v0;
    skidVerts_[base + 1] = v2;
    skidVerts_[base + 2] = v1;
    skidVerts_[base + 3] = v0;
    skidVerts_[base + 4] = v3;
    skidVerts_[base + 5] = v2;

    skidWriteHead_ = (skidWriteHead_ + 1) % MAX_SKID_QUADS;
    if (activeSkidQuads_ < MAX_SKID_QUADS) {
        ++activeSkidQuads_;
    } else {
        for (uint32_t f = 0; f < 64; ++f) {
            uint32_t qIdx = (skidWriteHead_ + f) % MAX_SKID_QUADS;
            float fade = static_cast<float>(f) / 64.0f;
            size_t qb = static_cast<size_t>(qIdx) * 6;
            for (size_t k = 0; k < 6; ++k) {
                skidVerts_[qb + k].intensity *= fade;
            }
        }
    }
    skidDirty_ = true;
}

void EffectsSystem::spawnParticle(const Particle& p) {
    particles_[particleCursor_] = p;
    particles_[particleCursor_].alive = true;
    particleCursor_ = (particleCursor_ + 1) % MAX_PARTICLES;
}

void EffectsSystem::updateCar(const Track& track, int carIndex, const VehiclePhysics& car, float dt) {
    if (carIndex < 0 || carIndex >= MAX_CARS) return;
    dt = clampf(dt, 0.0005f, 0.05f);

    const size_t cIdx = static_cast<size_t>(carIndex);
    const float halfTireW = car.params().wheelWidth * 0.52f;
    const Vec3 carFwd = car.orientation().forward();
    const Vec3 carRightDriver = car.driverRight();
    const Vec3 carVel = car.linearVelocity();

    // ------------------------------------------------------------------------
    // 1. Per-Wheel Skidmarks, Wet-Exit Tracks, Smoke & 3-Layer Wet Spray
    // ------------------------------------------------------------------------
    for (int i = 0; i < 4; ++i) {
        const WheelState& w = car.wheels()[static_cast<size_t>(i)];
        WheelStripState& ws = wheelStrips_[cIdx][static_cast<size_t>(i)];

        bool inWetContact = w.grounded && (w.waterDepthMm > 0.35f || w.dampMask > 0.45f);
        bool wetExitTrack = w.grounded && !inWetContact &&
                            (w.surface == SurfaceType::DryAsphalt) &&
                            (w.tireWetness > 0.14f) && (w.contactSpeed > 2.0f) && (w.normalLoad > 450.0f);
        bool dryRubberSkid = w.grounded && (w.skidIntensity > 0.08f) && (w.normalLoad > 450.0f) && (w.contactSpeed > 1.8f);

        float desiredKind = 0.0f;
        float desiredInt = 0.0f;
        bool wantsRibbon = false;

        if (dryRubberSkid && !inWetContact) {
            wantsRibbon = true;
            desiredKind = (w.surface == SurfaceType::Gravel || w.surface == SurfaceType::Grass) ? 2.0f : 0.0f;
            desiredInt = clampf(w.skidIntensity * 0.90f, 0.0f, 0.90f);
        } else if (wetExitTrack) {
            // Short fading dark wet tire tracks carried onto dry asphalt after leaving a wet zone!
            wantsRibbon = true;
            desiredKind = 1.0f;
            desiredInt = clampf((w.tireWetness - 0.12f) * 0.62f, 0.0f, 0.50f);
        } else if (inWetContact && w.skidIntensity > 0.25f && w.contactSpeed > 3.0f && w.normalLoad > 450.0f) {
            wantsRibbon = true;
            desiredKind = 1.0f;
            desiredInt = clampf(w.skidIntensity * 0.35f, 0.0f, 0.35f);
        }

        if (!wantsRibbon) {
            if (ws.active && w.grounded) {
                Vec3 move = w.contactPoint - ws.lastPos;
                float segLen = length(move);
                if (segLen > 0.05f && segLen < 2.2f) {
                    Vec3 fwd = move / segLen;
                    Vec3 right = normalizeSafe(cross(w.contactNormal, fwd), {1, 0, 0});
                    Vec3 cPt = w.contactPoint + w.contactNormal * 0.018f;
                    Vec3 curL = cPt - right * halfTireW;
                    Vec3 curR = cPt + right * halfTireW;
                    float nextV = ws.distV + segLen * 0.6f;
                    SkidVertex v0{ws.lastLeft.x,  ws.lastLeft.y,  ws.lastLeft.z,  ws.lastNormal.x, ws.lastNormal.y, ws.lastNormal.z, 0.0f, ws.distV, ws.lastIntensity, ws.lastKind};
                    SkidVertex v1{ws.lastRight.x, ws.lastRight.y, ws.lastRight.z, ws.lastNormal.x, ws.lastNormal.y, ws.lastNormal.z, 1.0f, ws.distV, ws.lastIntensity, ws.lastKind};
                    SkidVertex v2{curR.x,         curR.y,         curR.z,         w.contactNormal.x, w.contactNormal.y, w.contactNormal.z, 1.0f, nextV, 0.0f, ws.lastKind};
                    SkidVertex v3{curL.x,         curL.y,         curL.z,         w.contactNormal.x, w.contactNormal.y, w.contactNormal.z, 0.0f, nextV, 0.0f, ws.lastKind};
                    appendSkidQuad(v0, v1, v2, v3);
                }
            }
            ws.active = false;
        } else {
            if (ws.active && (ws.lastSurface != w.surface || std::fabs(ws.lastKind - desiredKind) > 0.5f ||
                              lengthSq(w.contactPoint - ws.lastPos) > 16.0f)) {
                ws.active = false;
            }

            if (!ws.active) {
                Vec3 dirHint = normalizeSafe(carVel, carFwd);
                Vec3 right = normalizeSafe(cross(w.contactNormal, dirHint), car.orientation().right());
                Vec3 cPt = w.contactPoint + w.contactNormal * 0.018f;
                ws.active = true;
                ws.lastPos = w.contactPoint;
                ws.lastLeft = cPt - right * halfTireW;
                ws.lastRight = cPt + right * halfTireW;
                ws.lastNormal = w.contactNormal;
                ws.lastIntensity = 0.0f;
                ws.distV = 0.0f;
                ws.lastSurface = w.surface;
                ws.lastKind = desiredKind;
            } else {
                Vec3 delta = w.contactPoint - ws.lastPos;
                float totalDist = length(delta);
                if (totalDist >= 0.24f) {
                    int subDivs = std::clamp(static_cast<int>(std::ceil(totalDist / 0.65f)), 1, 5);
                    for (int s = 1; s <= subDivs; ++s) {
                        float frac = static_cast<float>(s) / subDivs;
                        Vec3 samplePos = lerp(ws.lastPos, w.contactPoint, frac);
                        Vec3 sampleNorm = w.contactNormal;
                        if (s < subDivs) {
                            RayHit rh = track.raycastSurface(samplePos + Vec3(0, 0.8f, 0), {0, -1, 0}, 2.0f);
                            if (rh.hit) {
                                samplePos = rh.point;
                                sampleNorm = rh.normal;
                            }
                        }

                        Vec3 segDir = normalizeSafe(samplePos - ws.lastPos, carFwd);
                        Vec3 right = normalizeSafe(cross(sampleNorm, segDir), car.orientation().right());
                        Vec3 cPt = samplePos + sampleNorm * 0.018f;
                        Vec3 curL = cPt - right * halfTireW;
                        Vec3 curR = cPt + right * halfTireW;

                        float subLen = length(samplePos - ws.lastPos);
                        float nextV = ws.distV + subLen * 0.6f;
                        float curInt = lerpf(ws.lastIntensity, desiredInt, frac);

                        SkidVertex v0{ws.lastLeft.x,  ws.lastLeft.y,  ws.lastLeft.z,  ws.lastNormal.x, ws.lastNormal.y, ws.lastNormal.z, 0.0f, ws.distV, ws.lastIntensity, desiredKind};
                        SkidVertex v1{ws.lastRight.x, ws.lastRight.y, ws.lastRight.z, ws.lastNormal.x, ws.lastNormal.y, ws.lastNormal.z, 1.0f, ws.distV, ws.lastIntensity, desiredKind};
                        SkidVertex v2{curR.x,         curR.y,         curR.z,         sampleNorm.x, sampleNorm.y, sampleNorm.z, 1.0f, nextV, curInt, desiredKind};
                        SkidVertex v3{curL.x,         curL.y,         curL.z,         sampleNorm.x, sampleNorm.y, sampleNorm.z, 0.0f, nextV, curInt, desiredKind};
                        appendSkidQuad(v0, v1, v2, v3);

                        ws.lastPos = samplePos;
                        ws.lastLeft = curL;
                        ws.lastRight = curR;
                        ws.lastNormal = sampleNorm;
                        ws.lastIntensity = curInt;
                        ws.distV = nextV;
                    }
                }
            }
        }

        // --------------------------------------------------------------------
        // Particle Emission (strictly grounded & loaded wheels only!)
        // --------------------------------------------------------------------
        if (!w.grounded || w.normalLoad <= 300.0f) continue;

        // Compute true contact-patch travel direction (reverse-aware!)
        Vec3 rContact = w.contactPoint - car.position();
        Vec3 vWheelGround = carVel + cross(car.angularVelocity(), rContact);
        Vec3 vGroundHoriz = vWheelGround - w.contactNormal * dot(vWheelGround, w.contactNormal);
        float groundSpd = length(vGroundHoriz);
        Vec3 travelDir = (groundSpd > 0.35f) ? (vGroundHoriz / groundSpd) : carFwd;
        Vec3 behindDir = -travelDir; // Points backward when driving forward, forward when reversing!
        Vec3 outwardDir = w.isRight ? carRightDriver : -carRightDriver;

        // A) THREE-LAYER WET SPRAY + WATER WAKE RINGS (only when wet AND moving!)
        if (inWetContact && groundSpd > 2.5f) {
            float speedScale = 0.22f + 0.78f * smoothstep(2.5f, 34.0f, groundSpd);
            float depthScale = clampf(smoothstep(0.35f, 8.5f, w.waterDepthMm) * 0.85f + w.dampMask * 0.25f, 0.0f, 1.0f);
            float sprayIntensity = speedScale * depthScale;

            // Layer 1: Low outward droplet fan beside tire contact patch
            float fanRate = sprayIntensity * (22.0f + w.waterDepthMm * 2.2f);
            sprayFanAccum_[cIdx][static_cast<size_t>(i)] += fanRate * dt;
            while (sprayFanAccum_[cIdx][static_cast<size_t>(i)] >= 1.0f) {
                sprayFanAccum_[cIdx][static_cast<size_t>(i)] -= 1.0f;
                Particle p;
                p.kind = ParticleKind::SprayFan;
                p.pos = w.contactPoint + w.contactNormal * 0.08f + outwardDir * (halfTireW * 0.9f)
                      + behindDir * rng_.range(-0.08f, 0.14f);
                p.vel = vGroundHoriz * rng_.range(0.18f, 0.30f)
                      + outwardDir * rng_.range(2.2f, 5.0f) * (0.4f + 0.6f * speedScale)
                      + behindDir * rng_.range(2.6f, 5.6f)
                      + w.contactNormal * rng_.range(0.9f, 2.3f) * (0.45f + 0.55f * speedScale);
                p.color = {0.88f, 0.92f, 0.96f, clampf(0.30f + 0.26f * sprayIntensity, 0.24f, 0.56f)};
                p.size = rng_.range(0.09f, 0.18f);
                p.growRate = rng_.range(0.18f, 0.42f);
                p.maxAge = rng_.range(0.22f, 0.42f);
                p.gravity = 9.4f;
                p.drag = 1.6f;
                p.emissive = 0.22f; // Subtle sunlit droplet glint without blowing out to solid white
                p.spinAngle = rng_.range(0.0f, TWO_PI);
                p.spinVel = rng_.range(-4.0f, 4.0f);
                spawnParticle(p);
                ++telemetry_.totalSprayFanEmitted;
                telemetry_.lastSprayVelocity = p.vel;
            }

            // Layer 2: Rearward breaking water sheet kicked off tire tread
            float sheetRate = sprayIntensity * (26.0f + w.skidIntensity * 14.0f);
            spraySheetAccum_[cIdx][static_cast<size_t>(i)] += sheetRate * dt;
            while (spraySheetAccum_[cIdx][static_cast<size_t>(i)] >= 1.0f) {
                spraySheetAccum_[cIdx][static_cast<size_t>(i)] -= 1.0f;
                Particle p;
                p.kind = ParticleKind::SpraySheet;
                p.pos = w.contactPoint + w.contactNormal * rng_.range(0.14f, 0.34f)
                      + behindDir * rng_.range(0.22f, 0.42f)
                      + outwardDir * rng_.range(-0.08f, 0.16f);
                p.vel = vGroundHoriz * rng_.range(0.22f, 0.36f)
                      + behindDir * rng_.range(4.2f, 8.5f) * (0.45f + 0.55f * speedScale)
                      + outwardDir * rng_.range(0.35f, 1.55f)
                      + w.contactNormal * rng_.range(1.4f, 3.2f) * (0.45f + 0.55f * speedScale);
                p.color = {0.86f, 0.91f, 0.96f, clampf(0.24f + 0.20f * sprayIntensity, 0.20f, 0.44f)};
                p.size = rng_.range(0.30f, 0.52f);
                p.growRate = rng_.range(0.85f, 1.40f);
                p.maxAge = rng_.range(0.34f, 0.64f);
                p.gravity = 5.4f;
                p.drag = 2.4f;
                p.emissive = 0.12f;
                p.spinAngle = rng_.range(0.0f, TWO_PI);
                p.spinVel = rng_.range(-2.5f, 2.5f);
                spawnParticle(p);
                ++telemetry_.totalSpraySheetEmitted;
                telemetry_.lastSprayVelocity = p.vel;
            }

            // Layer 3: Lingering fine translucent wake mist rising behind wheel arches (stronger on rear tires)
            float mistRate = sprayIntensity * (w.isFront ? 9.0f : 16.0f);
            sprayMistAccum_[cIdx][static_cast<size_t>(i)] += mistRate * dt;
            while (sprayMistAccum_[cIdx][static_cast<size_t>(i)] >= 1.0f) {
                sprayMistAccum_[cIdx][static_cast<size_t>(i)] -= 1.0f;
                Particle p;
                p.kind = ParticleKind::SprayMist;
                p.pos = w.contactPoint + w.contactNormal * rng_.range(0.25f, 0.55f)
                      + behindDir * rng_.range(0.45f, 0.90f)
                      + outwardDir * rng_.range(-0.18f, 0.30f);
                p.vel = vGroundHoriz * rng_.range(0.18f, 0.36f)
                      + behindDir * rng_.range(1.0f, 3.0f)
                      + outwardDir * rng_.range(-0.4f, 0.9f)
                      + w.contactNormal * rng_.range(0.65f, 1.55f);
                // Translucent backlit mist — never solid bright white blobs!
                p.color = {0.88f, 0.92f, 0.96f, clampf(0.10f + 0.12f * sprayIntensity, 0.08f, 0.22f)};
                p.size = rng_.range(0.56f, 0.96f);
                p.growRate = rng_.range(1.45f, 2.25f);
                p.maxAge = rng_.range(0.70f, 1.35f);
                p.gravity = 0.35f;
                p.drag = 2.8f;
                p.emissive = 0.06f;
                p.spinAngle = rng_.range(0.0f, TWO_PI);
                p.spinVel = rng_.range(-0.9f, 0.9f);
                spawnParticle(p);
                ++telemetry_.totalSprayMistEmitted;
            }

            // Surface Water Disturbance Wake Rings (on standing pools > 1.0 mm)
            if (w.waterDepthMm > 1.0f) {
                float wakeRate = clampf(6.0f + groundSpd * 0.28f, 6.0f, 14.0f);
                wakeAccum_[cIdx][static_cast<size_t>(i)] += wakeRate * dt;
                while (wakeAccum_[cIdx][static_cast<size_t>(i)] >= 1.0f) {
                    wakeAccum_[cIdx][static_cast<size_t>(i)] -= 1.0f;
                    Particle p;
                    p.kind = ParticleKind::WaterWake;
                    p.flatOnGround = true;
                    p.groundNormal = w.contactNormal;
                    p.pos = w.contactPoint + w.contactNormal * 0.026f + behindDir * 0.18f;
                    p.vel = vGroundHoriz * 0.05f;
                    p.color = {0.80f, 0.88f, 0.94f, clampf(0.08f + 0.09f * saturate(w.waterDepthMm / 10.0f), 0.07f, 0.17f)};
                    p.size = rng_.range(0.32f, 0.46f);
                    p.growRate = rng_.range(1.15f, 1.65f);
                    p.maxAge = rng_.range(0.55f, 0.90f);
                    p.gravity = 0.0f;
                    p.drag = 4.0f;
                    p.spinAngle = rng_.range(0.0f, TWO_PI);
                    spawnParticle(p);
                    ++telemetry_.totalWakeEmitted;
                }
            }
            continue; // Wet contact suppresses conflicting dry rubber smoke!
        }

        // B) DRY SMOKE (wispy continuous plume) OR OFF-ROAD GRAVEL/GRASS DUST
        float rate = 0.0f;
        if (w.surface == SurfaceType::DryAsphalt || w.surface == SurfaceType::Curb) {
            if (w.skidIntensity > 0.22f && w.tireWetness < 0.35f) {
                rate = w.skidIntensity * 52.0f; // Higher count, much lower per-puff alpha -> continuous wispy plume!
            }
        } else if (w.surface == SurfaceType::Gravel || w.surface == SurfaceType::Grass) {
            if (groundSpd > 3.5f) {
                rate = clampf(groundSpd * 1.4f + w.skidIntensity * 24.0f, 0.0f, 38.0f);
            }
        }

        emitAccum_[cIdx][static_cast<size_t>(i)] += rate * dt;
        while (emitAccum_[cIdx][static_cast<size_t>(i)] >= 1.0f) {
            emitAccum_[cIdx][static_cast<size_t>(i)] -= 1.0f;
            Particle p;
            p.pos = w.contactPoint + w.contactNormal * 0.12f
                  + Vec3(rng_.range(-0.10f, 0.10f), 0.0f, rng_.range(-0.10f, 0.10f));
            Vec3 kick = behindDir * rng_.range(0.9f, 2.8f);

            if (w.surface == SurfaceType::DryAsphalt || w.surface == SurfaceType::Curb) {
                // Soft wispy overlapping tire smoke (replaces Round 1 opaque cotton-ball puffs!)
                p.kind = ParticleKind::Smoke;
                p.vel = carVel * 0.26f + kick * 0.32f
                      + Vec3(rng_.range(-0.55f, 0.55f), rng_.range(0.45f, 1.15f), rng_.range(-0.55f, 0.55f));
                p.color = {0.88f, 0.87f, 0.85f, clampf(0.09f + w.skidIntensity * 0.11f, 0.08f, 0.19f)};
                p.size = rng_.range(0.28f, 0.46f);
                p.growRate = rng_.range(1.15f, 1.85f);
                p.maxAge = rng_.range(0.85f, 1.45f);
                p.gravity = -0.28f;
                p.drag = 2.4f;
                p.spinAngle = rng_.range(0.0f, TWO_PI);
                p.spinVel = rng_.range(-1.2f, 1.2f);
                ++telemetry_.totalSmokeEmitted;
            } else {
                bool isPebble = (w.surface == SurfaceType::Gravel && rng_.nextFloat() < 0.25f);
                if (isPebble) {
                    p.kind = ParticleKind::Pebble;
                    p.vel = carVel * 0.20f + kick * 1.3f
                          + Vec3(rng_.range(-1.5f, 1.5f), rng_.range(2.0f, 4.2f), rng_.range(-1.5f, 1.5f));
                    p.color = {0.42f, 0.36f, 0.29f, 0.92f};
                    p.size = rng_.range(0.055f, 0.10f);
                    p.growRate = 0.0f;
                    p.maxAge = rng_.range(0.32f, 0.60f);
                    p.gravity = 9.81f;
                    p.drag = 0.4f;
                } else {
                    p.kind = ParticleKind::Dust;
                    p.vel = carVel * 0.24f + kick * 0.30f
                          + Vec3(rng_.range(-0.75f, 0.75f), rng_.range(0.65f, 1.65f), rng_.range(-0.75f, 0.75f));
                    p.color = (w.surface == SurfaceType::Gravel)
                        ? Vec4(0.68f, 0.60f, 0.48f, 0.24f)
                        : Vec4(0.46f, 0.50f, 0.30f, 0.20f);
                    p.size = rng_.range(0.36f, 0.62f);
                    p.growRate = rng_.range(1.15f, 1.85f);
                    p.maxAge = rng_.range(0.65f, 1.25f);
                    p.gravity = 0.2f;
                    p.drag = 2.1f;
                    p.spinAngle = rng_.range(0.0f, TWO_PI);
                    p.spinVel = rng_.range(-1.0f, 1.0f);
                }
            }
            spawnParticle(p);
        }
    }

    // ------------------------------------------------------------------------
    // 2. Metallic Sparks on Sliding Barrier or Car-to-Car Impact
    // ------------------------------------------------------------------------
    const auto& col = car.lastCollision();
    if (col.occurred && col.metallicBarrier && (col.impactSpeed > 1.3f || length(col.tangentVel) > 6.0f)) {
        int sparkCount = std::clamp(static_cast<int>(5.0f + col.impactSpeed * 2.2f), 5, 22);
        for (int s = 0; s < sparkCount; ++s) {
            Particle p;
            p.kind = ParticleKind::Spark;
            p.pos = col.point + col.normal * 0.08f;
            Vec3 scatter(rng_.range(-2.4f, 2.4f), rng_.range(0.9f, 4.5f), rng_.range(-2.4f, 2.4f));
            p.vel = col.tangentVel * rng_.range(0.45f, 0.90f) + col.normal * rng_.range(1.1f, 4.2f) + scatter;
            p.color = {1.0f, rng_.range(0.62f, 0.90f), rng_.range(0.18f, 0.40f), 1.0f};
            p.size = rng_.range(0.05f, 0.10f);
            p.growRate = -0.06f;
            p.maxAge = rng_.range(0.16f, 0.44f);
            p.gravity = 9.81f;
            p.drag = 0.6f;
            p.emissive = 7.0f;
            spawnParticle(p);
        }
    }
}

void EffectsSystem::simulateParticles(float dt) {
    dt = clampf(dt, 0.0005f, 0.05f);
    const Vec3 windVel(1.8f, 0.12f, -0.65f);

    uint32_t aliveCnt = 0;
    uint32_t sprayCnt = 0;
    uint32_t smokeCnt = 0;
    uint32_t wakeCnt = 0;

    for (auto& p : particles_) {
        if (!p.alive) continue;
        p.age += dt;
        if (p.age >= p.maxAge) {
            p.alive = false;
            continue;
        }
        if (p.flatOnGround) {
            p.vel *= std::exp(-p.drag * dt);
        } else if (p.kind == ParticleKind::Smoke || p.kind == ParticleKind::SprayMist || p.kind == ParticleKind::Dust) {
            p.vel += (windVel - p.vel) * clampf(p.drag * dt, 0.0f, 1.0f);
        } else {
            p.vel *= std::exp(-p.drag * dt);
        }
        p.vel.y -= p.gravity * dt;
        p.pos += p.vel * dt;
        p.size = std::max(0.02f, p.size + p.growRate * dt);
        p.spinAngle += p.spinVel * dt;

        ++aliveCnt;
        if (p.kind == ParticleKind::SprayFan || p.kind == ParticleKind::SpraySheet || p.kind == ParticleKind::SprayMist) {
            ++sprayCnt;
        } else if (p.kind == ParticleKind::Smoke) {
            ++smokeCnt;
        } else if (p.kind == ParticleKind::WaterWake) {
            ++wakeCnt;
        }
    }

    telemetry_.activeParticles = aliveCnt;
    telemetry_.activeSprayParticles = sprayCnt;
    telemetry_.activeSmokeParticles = smokeCnt;
    telemetry_.activeWakeParticles = wakeCnt;
}

void EffectsSystem::buildParticleVertices(const Vec3& camRight, const Vec3& camUp, std::vector<ParticleVertex>& outVerts) const {
    outVerts.clear();
    if (telemetry_.activeParticles == 0) return;
    outVerts.reserve(static_cast<size_t>(telemetry_.activeParticles) * 6);

    for (const auto& p : particles_) {
        if (!p.alive) continue;
        float t = saturate(p.age / p.maxAge);
        float fade = smoothstep(0.0f, 0.14f, t) * (1.0f - smoothstep(0.32f, 1.0f, t));
        float alpha = p.color.w * fade;
        if (alpha < 0.004f) continue;

        // 2x2 Procedural Particle Atlas Sub-Rectangles:
        // (0,0) = Soft wispy fBM smoke/mist, (1,0) = Crisp fine spray droplets,
        // (0,1) = Concentric water wake ripple ring, (1,1) = Bright spark / pebble disc
        float u0 = 0.0f, v0 = 0.0f, u1 = 0.5f, v1 = 0.5f;
        switch (p.kind) {
            case ParticleKind::SprayFan:
            case ParticleKind::SpraySheet:
                u0 = 0.5f; v0 = 0.0f; u1 = 1.0f; v1 = 0.5f;
                break;
            case ParticleKind::WaterWake:
                u0 = 0.0f; v0 = 0.5f; u1 = 0.5f; v1 = 1.0f;
                break;
            case ParticleKind::Spark:
            case ParticleKind::Pebble:
                u0 = 0.5f; v0 = 0.5f; u1 = 1.0f; v1 = 1.0f;
                break;
            default:
                u0 = 0.0f; v0 = 0.0f; u1 = 0.5f; v1 = 0.5f;
                break;
        }

        float hs = p.size * 0.5f;
        Vec3 axR, axU;
        if (p.flatOnGround) {
            Vec3 n = normalizeSafe(p.groundNormal, {0, 1, 0});
            Vec3 ref = (std::fabs(n.z) < 0.9f) ? Vec3(0, 0, 1) : Vec3(1, 0, 0);
            Vec3 t0 = normalize(cross(n, ref));
            Vec3 t1 = cross(n, t0);
            float cs = std::cos(p.spinAngle), sn = std::sin(p.spinAngle);
            axR = (t0 * cs + t1 * sn) * hs;
            axU = (-t0 * sn + t1 * cs) * hs;
        } else {
            float cs = std::cos(p.spinAngle), sn = std::sin(p.spinAngle);
            axR = (camRight * cs + camUp * sn) * hs;
            axU = (-camRight * sn + camUp * cs) * hs;
        }

        Vec3 p0 = p.pos - axR - axU;
        Vec3 p1 = p.pos + axR - axU;
        Vec3 p2 = p.pos + axR + axU;
        Vec3 p3 = p.pos - axR + axU;

        ParticleVertex pv0{p0.x, p0.y, p0.z, u0, v1, p.color.x, p.color.y, p.color.z, alpha, p.emissive};
        ParticleVertex pv1{p1.x, p1.y, p1.z, u1, v1, p.color.x, p.color.y, p.color.z, alpha, p.emissive};
        ParticleVertex pv2{p2.x, p2.y, p2.z, u1, v0, p.color.x, p.color.y, p.color.z, alpha, p.emissive};
        ParticleVertex pv3{p3.x, p3.y, p3.z, u0, v0, p.color.x, p.color.y, p.color.z, alpha, p.emissive};

        outVerts.push_back(pv0); outVerts.push_back(pv1); outVerts.push_back(pv2);
        outVerts.push_back(pv0); outVerts.push_back(pv2); outVerts.push_back(pv3);
    }
}

bool EffectsSystem::hasNaN() const {
    for (const auto& p : particles_) {
        if (p.alive && (!isFiniteV3(p.pos) || !isFiniteV3(p.vel) || !isFiniteF(p.size))) return true;
    }
    return false;
}

} // namespace sc
