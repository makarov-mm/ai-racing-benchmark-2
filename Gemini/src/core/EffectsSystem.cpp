#include "core/EffectsSystem.h"
#include <cmath>
#include <algorithm>

namespace cv {

EffectsSystem::EffectsSystem() {
    decalVerts_.resize(kMaxDecalVerts);
    decalQuadFadeRate_.resize(kMaxDecalQuads, 0.0f);
    particles_.resize(kMaxParticles);
    gpuParticles_.reserve(kMaxParticles);
    clear();
}

void EffectsSystem::clear() {
    writeQuadHead_  = 0;
    usedDecalQuads_ = 0;
    for (auto& v : decalVerts_) v = SkidDecalVertex{};
    std::fill(decalQuadFadeRate_.begin(), decalQuadFadeRate_.end(), 0.0f);
    breakAllRibbons();

    particleWriteHead_ = 0;
    for (auto& p : particles_) p.alive = false;
    gpuParticles_.clear();

    for (int c = 0; c < kMaxEffectCars; ++c) {
        for (int w = 0; w < 4; ++w) {
            sprayAccum_[c][w]    = 0.0f;
            wakeRingAccum_[c][w] = 0.0f;
            dryEmitAccum_[c][w]  = 0.0f;
        }
    }
}

void EffectsSystem::breakCarRibbons(int carIndex) {
    if (carIndex < 0 || carIndex >= kMaxEffectCars) return;
    for (int w = 0; w < 4; ++w) {
        skidRibbons_[carIndex][w].active        = false;
        skidRibbons_[carIndex][w].lastAlpha     = 0.0f;
        wetTrailRibbons_[carIndex][w].active    = false;
        wetTrailRibbons_[carIndex][w].lastAlpha = 0.0f;
    }
}

void EffectsSystem::breakAllRibbons() {
    for (int c = 0; c < kMaxEffectCars; ++c) {
        breakCarRibbons(c);
    }
}

uint32_t EffectsSystem::countActiveParticlesOfKind(ParticleKind kind) const {
    uint32_t cnt = 0;
    uint32_t target = static_cast<uint32_t>(kind);
    for (const auto& gp : gpuParticles_) {
        if (gp.kind == target) ++cnt;
    }
    return cnt;
}

void EffectsSystem::emitParticle(const CpuParticle& p) {
    particles_[particleWriteHead_] = p;
    particles_[particleWriteHead_].alive = true;
    particleWriteHead_ = (particleWriteHead_ + 1) % kMaxParticles;
}

void EffectsSystem::appendRibbonSegment(
    WheelRibbonTracker& rb, const Vec3& contactPt, const Vec3& normal,
    SurfaceType surf, float intensity, float tireWidthM,
    float shadeValue, float fadeRatePerSec, const Track* track)
{
    auto projectEdgeToPavedRoad = [&](const Vec3& candidate, Vec3& outPt, Vec3& outNrm) -> bool {
        if (!track) {
            outPt  = candidate + normal * 0.004f;
            outNrm = normal;
            return true;
        }
        SurfaceHit sh{};
        if (track->raycastSurface(candidate + normal * 0.35f, -normal, 0.80f, sh)) {
            if (sh.surface == SurfaceType::DryAsphalt ||
                sh.surface == SurfaceType::WetAsphalt ||
                sh.surface == SurfaceType::Curb)
            {
                outPt  = sh.point + sh.normal * 0.004f;
                outNrm = sh.normal;
                return true;
            }
        }
        return false;
    };

    if (!rb.active || rb.lastSurface != surf) {
        rb.active        = true;
        rb.lastSurface   = surf;
        rb.lastCenter    = contactPt;
        rb.lastNormal    = normal;
        rb.lastAlpha     = 0.0f;
        rb.distanceAlong = 0.0f;
        Vec3 initSide = cross(Vec3(0.0f, 0.0f, -1.0f), normal).normalized(Vec3(1.0f, 0.0f, 0.0f));
        rb.lastLeft  = contactPt - initSide * (tireWidthM * 0.5f) + normal * 0.004f;
        rb.lastRight = contactPt + initSide * (tireWidthM * 0.5f) + normal * 0.004f;
        return;
    }

    Vec3 move = contactPt - rb.lastCenter;
    float segLen = move.length();
    if (segLen < 0.16f) return;
    if (segLen > 3.2f) {
        rb.active = false;
        return;
    }

    int numSub = std::clamp(static_cast<int>(std::ceil(segLen / 0.55f)), 1, 5);
    Vec3 prevCtr = rb.lastCenter;

    for (int s = 1; s <= numSub; ++s) {
        float frac = static_cast<float>(s) / static_cast<float>(numSub);
        Vec3 curCtr = lerp(prevCtr, contactPt, frac);
        Vec3 stepVec = curCtr - rb.lastCenter;
        float stepDist = stepVec.length();
        if (stepDist < 0.05f) continue;

        Vec3 tangent = (stepVec - normal * dot(stepVec, normal)).normalized();
        if (tangent.lengthSq() < 0.1f) continue;
        Vec3 side = cross(tangent, normal).normalized();

        float halfW = tireWidthM * 0.52f;
        Vec3 candL = curCtr - side * halfW;
        Vec3 candR = curCtr + side * halfW;
        Vec3 projL, projR, nrmL = normal, nrmR = normal;
        bool okL = projectEdgeToPavedRoad(candL, projL, nrmL);
        bool okR = projectEdgeToPavedRoad(candR, projR, nrmR);

        if (!okL && !okR) {
            rb.active = false;
            return;
        }
        if (!okL) projL = curCtr + nrmR * 0.004f;
        if (!okR) projR = curCtr + nrmL * 0.004f;

        if (rb.distanceAlong < 1e-4f) {
            Vec3 startL = rb.lastCenter - side * halfW;
            Vec3 startR = rb.lastCenter + side * halfW;
            Vec3 pSL = rb.lastLeft, pSR = rb.lastRight, nTmp;
            if (projectEdgeToPavedRoad(startL, pSL, nTmp)) rb.lastLeft  = pSL;
            if (projectEdgeToPavedRoad(startR, pSR, nTmp)) rb.lastRight = pSR;
        }

        float newDist = rb.distanceAlong + stepDist;
        float targetAlpha = clampf(intensity, 0.0f, 0.88f);

        uint32_t qIdx = writeQuadHead_;
        uint32_t vBase = qIdx * 4;
        decalVerts_[vBase + 0] = {rb.lastLeft,  rb.lastNormal, {0.0f, rb.distanceAlong * 1.4f}, rb.lastAlpha, shadeValue};
        decalVerts_[vBase + 1] = {rb.lastRight, rb.lastNormal, {1.0f, rb.distanceAlong * 1.4f}, rb.lastAlpha, shadeValue};
        decalVerts_[vBase + 2] = {projR,        nrmR,          {1.0f, newDist * 1.4f},          targetAlpha,  shadeValue};
        decalVerts_[vBase + 3] = {projL,        nrmL,          {0.0f, newDist * 1.4f},          targetAlpha,  shadeValue};
        decalQuadFadeRate_[qIdx] = fadeRatePerSec;

        writeQuadHead_ = (writeQuadHead_ + 1) % kMaxDecalQuads;
        if (usedDecalQuads_ < kMaxDecalQuads) {
            ++usedDecalQuads_;
        } else {
            for (uint32_t f = 0; f < 48; ++f) {
                uint32_t oldQ = (writeQuadHead_ + f) % kMaxDecalQuads;
                float fadeFactor = static_cast<float>(f) / 48.0f;
                for (uint32_t c = 0; c < 4; ++c) {
                    decalVerts_[oldQ * 4 + c].alpha = std::min(decalVerts_[oldQ * 4 + c].alpha, fadeFactor * 0.65f);
                }
            }
        }

        rb.lastCenter    = curCtr;
        rb.lastLeft      = projL;
        rb.lastRight     = projR;
        rb.lastNormal    = (nrmL + nrmR).normalized(normal);
        rb.lastAlpha     = targetAlpha;
        rb.distanceAlong = newDist;
    }
}

void EffectsSystem::processSingleCar(int carIdx, float dt, const VehicleState& car, const Track* track) {
    const Vec3 carFwd   = car.forwardDir();
    const Vec3 carRight = car.rightDir();
    const float tireWidthM = 0.265f;

    for (int i = 0; i < 4; ++i) {
        const WheelState& w = car.wheels[i];
        WheelRibbonTracker& skidRb = skidRibbons_[carIdx][i];
        WheelRibbonTracker& wetRb  = wetTrailRibbons_[carIdx][i];

        if (!w.inContact || w.normalLoadN < 120.0f) {
            skidRb.active = false;
            wetRb.active  = false;
            continue;
        }

        const Vec3 rContact = w.contactPoint - car.position;
        const Vec3 vContact = car.linearVel + cross(car.angularVel, rContact);
        const Vec3 vTangent = vContact - w.contactNormal * dot(vContact, w.contactNormal);
        const float wheelTravelSpd = vTangent.length();
        const float wheelRimSpd    = std::fabs(w.angularVelRadS) * 0.335f;
        const float motionSpd      = std::max(wheelTravelSpd, wheelRimSpd * 0.6f);

        // Support both forward and reverse travel directions naturally!
        const Vec3 travelDir = (wheelTravelSpd > 0.35f)
            ? (vTangent * (1.0f / wheelTravelSpd))
            : ((w.angularVelRadS < -0.5f) ? -carFwd : carFwd);
        const Vec3 wakeBackDir = -travelDir;
        const Vec3 outwardDir  = ((i % 2) == 0) ? -carRight : carRight;

        const float loadNorm = clampf(w.normalLoadN / 3600.0f, 0.22f, 1.45f);
        const float slipIntensity = smoothstepf(0.14f, 0.95f, w.combinedSlip) * loadNorm;
        const bool  isPaved = (w.surface == SurfaceType::DryAsphalt ||
                               w.surface == SurfaceType::WetAsphalt ||
                               w.surface == SurfaceType::Curb);
        const bool  isWetContact = (w.waterDepthMm > 0.20f || w.wetness > 0.38f || w.surface == SurfaceType::WetAsphalt);

        // 1A. Persistent Rubber Skid Marks on High Slip
        if (isPaved && slipIntensity > 0.04f) {
            float wetAtten = isWetContact ? 0.45f : 1.0f;
            appendRibbonSegment(skidRb, w.contactPoint, w.contactNormal, w.surface,
                                slipIntensity * 0.85f * wetAtten, tireWidthM,
                                isWetContact ? 0.05f : 0.09f, 0.0f, track);
        } else if (skidRb.active) {
            if (isPaved && (w.contactPoint - skidRb.lastCenter).length() > 0.16f && skidRb.lastAlpha > 0.06f) {
                appendRibbonSegment(skidRb, w.contactPoint, w.contactNormal, w.surface, 0.0f, tireWidthM, 0.09f, 0.0f, track);
            }
            skidRb.active = false;
        }

        // 1B. Temporary Fading Dark Wet-Tire Tracks on Dry Asphalt after exiting standing water!
        const bool onDryPavementWithWetTire = (w.surface == SurfaceType::DryAsphalt &&
                                               w.waterDepthMm < 0.12f &&
                                               w.wetness < 0.18f &&
                                               w.tireWetness > 0.10f &&
                                               wheelTravelSpd > 1.0f);
        if (onDryPavementWithWetTire) {
            float trailOpacity = smoothstepf(0.10f, 0.85f, w.tireWetness) * 0.36f;
            appendRibbonSegment(wetRb, w.contactPoint, w.contactNormal, w.surface,
                                trailOpacity, tireWidthM * 0.94f,
                                0.04f, 0.032f, track); // Fades away over ~11s as moisture evaporates!
        } else if (wetRb.active) {
            wetRb.active = false;
        }

        // 2. Standing-Water 3-Layer Wheel Spray & Disturbance Wake Rings
        //    Strictly requires loaded grounded wheel, actual standing water depth, and non-stationary speed!
        if (w.waterDepthMm > 0.22f && motionSpd > 1.35f) {
            float depthScale = smoothstepf(0.22f, 8.5f, w.waterDepthMm);
            float widthScale = tireWidthM / 0.265f;
            float speedTerm  = smoothstepf(1.35f, 34.0f, wheelTravelSpd) * 62.0f;
            float slipTerm   = clampf(w.combinedSlip, 0.0f, 1.8f) * 24.0f;
            float sprayRate  = depthScale * widthScale * loadNorm * (speedTerm + slipTerm);
            sprayRate = clampf(sprayRate, 0.0f, 92.0f);

            sprayAccum_[carIdx][i] += sprayRate * dt;
            int numDrops = std::min(6, static_cast<int>(sprayAccum_[carIdx][i]));
            sprayAccum_[carIdx][i] -= static_cast<float>(numDrops);

            for (int s = 0; s < numDrops; ++s) {
                float uLayer = rng_.nextFloat01();
                CpuParticle p{};
                p.kind    = ParticleKind::WaterSpray;
                p.groundY = w.contactPoint.y;
                p.pos     = w.contactPoint + w.contactNormal * 0.07f + wakeBackDir * 0.16f
                          + carRight * rng_.range(-0.09f, 0.09f);
                p.rotation = rng_.range(0.0f, kTwoPi);
                p.rotSpeed = rng_.range(-2.4f, 2.4f);

                if (uLayer < 0.42f) {
                    // Layer 1: Low outward lateral fan of larger fast droplets (hits pavement!)
                    float latSpeed = (1.2f + 0.11f * wheelTravelSpd) * rng_.range(0.75f, 1.35f) * (0.5f + 0.5f * depthScale);
                    float upSpeed  = (0.75f + 0.055f * wheelTravelSpd) * rng_.range(0.65f, 1.25f);
                    p.vel       = vContact * 0.56f
                                + wakeBackDir * rng_.range(1.2f, 3.6f)
                                + outwardDir * latSpeed
                                + w.contactNormal * upSpeed;
                    p.gravity   = 11.2f;
                    p.drag      = 1.45f;
                    p.startSize = rng_.range(0.042f, 0.078f);
                    p.endSize   = rng_.range(0.11f,  0.19f);
                    p.maxLife   = rng_.range(0.28f,  0.52f);
                    p.color     = Vec4(0.84f, 0.90f, 0.96f, clampf(0.26f + 0.16f * depthScale, 0.20f, 0.42f));
                } else if (uLayer < 0.80f) {
                    // Layer 2: Rearward sheet breaking into medium drops behind wheel arch
                    float upSpeed = (1.05f + 0.075f * wheelTravelSpd) * rng_.range(0.70f, 1.30f);
                    p.vel       = vContact * 0.45f
                                + wakeBackDir * (1.8f + 0.14f * wheelTravelSpd) * rng_.range(0.75f, 1.25f)
                                + outwardDir * rng_.range(-0.35f, 0.95f)
                                + w.contactNormal * upSpeed;
                    p.gravity   = 8.4f;
                    p.drag      = 1.95f;
                    p.startSize = rng_.range(0.075f, 0.135f);
                    p.endSize   = rng_.range(0.24f,  0.42f);
                    p.maxLife   = rng_.range(0.36f,  0.66f);
                    p.color     = Vec4(0.86f, 0.91f, 0.97f, clampf(0.20f + 0.14f * depthScale, 0.16f, 0.34f));
                } else {
                    // Layer 3: Fine wake mist hanging briefly in aerodynamic slipstream (low opacity, never blinds!)
                    p.pos      += w.contactNormal * 0.14f + wakeBackDir * 0.28f;
                    p.vel       = vContact * 0.34f
                                + wakeBackDir * rng_.range(1.2f, 3.2f)
                                + w.contactNormal * rng_.range(0.45f, 1.35f)
                                + carRight * rng_.range(-0.75f, 0.75f);
                    p.gravity   = 2.2f;
                    p.drag      = 2.8f;
                    p.startSize = rng_.range(0.15f, 0.24f);
                    p.endSize   = rng_.range(0.46f, 0.76f);
                    p.maxLife   = rng_.range(0.50f, 0.92f);
                    p.color     = Vec4(0.88f, 0.92f, 0.97f, clampf(0.10f + 0.08f * depthScale, 0.09f, 0.19f));
                }
                emitParticle(p);
            }

            // Disturbance Wake Rings in standing pools (>= 1.0 mm water depth)
            if (w.waterDepthMm >= 1.0f) {
                float ringRate = clampf(wheelTravelSpd * 1.15f * depthScale, 2.0f, 22.0f);
                wakeRingAccum_[carIdx][i] += ringRate * dt;
                int numRings = std::min(2, static_cast<int>(wakeRingAccum_[carIdx][i]));
                wakeRingAccum_[carIdx][i] -= static_cast<float>(numRings);
                for (int r = 0; r < numRings; ++r) {
                    CpuParticle rp{};
                    rp.kind        = ParticleKind::WaterWakeRing;
                    rp.pos         = w.contactPoint + w.contactNormal * 0.016f;
                    rp.vel         = Vec3(0.0f, 0.0f, 0.0f);
                    rp.planeNormal = w.contactNormal;
                    rp.groundY     = w.contactPoint.y;
                    rp.gravity     = 0.0f;
                    rp.drag        = 0.0f;
                    rp.startSize   = 0.15f;
                    rp.endSize     = rng_.range(0.52f, 0.84f);
                    rp.maxLife     = rng_.range(0.42f, 0.74f);
                    rp.rotation    = rng_.range(0.0f, kTwoPi);
                    rp.color       = Vec4(0.85f, 0.92f, 0.98f, clampf(0.24f + 0.18f * depthScale, 0.20f, 0.44f));
                    emitParticle(rp);
                }
            }

            // Suppress conflicting dry tire smoke completely on wet contacts!
            dryEmitAccum_[carIdx][i] = 0.0f;
            continue;
        }

        // 3. Dry Surface Particle Emission (Refined Translucent Tire Smoke, Gravel & Grass Dust)
        float dryRate = 0.0f;
        if ((w.surface == SurfaceType::DryAsphalt || w.surface == SurfaceType::Curb) &&
            !isWetContact && w.tireWetness < 0.40f)
        {
            if (w.combinedSlip > 0.28f) {
                dryRate = clampf((w.combinedSlip - 0.28f) * 42.0f, 0.0f, 48.0f);
            }
        } else if (w.surface == SurfaceType::Gravel || w.surface == SurfaceType::Grass) {
            if (wheelTravelSpd > 4.0f || w.combinedSlip > 0.16f) {
                dryRate = clampf(wheelTravelSpd * 1.4f + w.combinedSlip * 36.0f, 0.0f, 64.0f);
            }
        }

        dryEmitAccum_[carIdx][i] += dryRate * dt;
        int toSpawn = std::min(4, static_cast<int>(dryEmitAccum_[carIdx][i]));
        dryEmitAccum_[carIdx][i] -= static_cast<float>(toSpawn);

        for (int s = 0; s < toSpawn; ++s) {
            CpuParticle p{};
            p.pos = w.contactPoint + w.contactNormal * 0.07f
                  + Vec3(rng_.range(-0.08f, 0.08f), rng_.range(0.0f, 0.06f), rng_.range(-0.08f, 0.08f));
            p.groundY  = w.contactPoint.y;
            p.rotation = rng_.range(0.0f, kTwoPi);
            p.rotSpeed = rng_.range(-1.8f, 1.8f);

            if (w.surface == SurfaceType::Gravel || w.surface == SurfaceType::Grass) {
                if (rng_.nextFloat01() < 0.30f) {
                    p.kind      = ParticleKind::GravelChip;
                    p.vel       = vContact * 0.25f + wakeBackDir * rng_.range(2.8f, 6.8f)
                                + w.contactNormal * rng_.range(2.0f, 4.2f)
                                + Vec3(rng_.range(-1.5f, 1.5f), 0.0f, rng_.range(-1.5f, 1.5f));
                    p.color     = (w.surface == SurfaceType::Gravel)
                                ? Vec4(0.58f, 0.53f, 0.44f, 0.92f)
                                : Vec4(0.36f, 0.30f, 0.20f, 0.92f);
                    p.gravity   = 9.81f;
                    p.drag      = 1.3f;
                    p.maxLife   = rng_.range(0.42f, 0.78f);
                    p.startSize = rng_.range(0.028f, 0.052f);
                    p.endSize   = p.startSize;
                } else {
                    p.kind      = ParticleKind::DirtDust;
                    p.vel       = vContact * 0.30f + wakeBackDir * rng_.range(0.9f, 2.6f)
                                + w.contactNormal * rng_.range(0.5f, 1.4f)
                                + Vec3(rng_.range(-0.7f, 0.7f), 0.0f, rng_.range(-0.7f, 0.7f));
                    p.color     = (w.surface == SurfaceType::Gravel)
                                ? Vec4(0.70f, 0.63f, 0.52f, 0.28f)
                                : Vec4(0.52f, 0.46f, 0.35f, 0.24f);
                    p.gravity   = -0.45f;
                    p.drag      = 2.1f;
                    p.maxLife   = rng_.range(0.70f, 1.25f);
                    p.startSize = rng_.range(0.16f, 0.26f);
                    p.endSize   = rng_.range(0.68f, 1.12f);
                }
            } else {
                // Refined compact translucent tire smoke (eliminates oversized white smoke blobs!)
                p.kind      = ParticleKind::TireSmoke;
                p.vel       = vContact * 0.28f + wakeBackDir * rng_.range(0.8f, 2.4f)
                            + w.contactNormal * rng_.range(0.40f, 1.05f)
                            + Vec3(rng_.range(-0.60f, 0.60f), 0.0f, rng_.range(-0.60f, 0.60f));
                float op    = clampf(0.11f + slipIntensity * 0.16f, 0.10f, 0.26f);
                p.color     = Vec4(0.84f, 0.85f, 0.87f, op);
                p.gravity   = -0.55f;
                p.drag      = 2.2f;
                p.maxLife   = rng_.range(0.65f, 1.20f);
                p.startSize = rng_.range(0.14f, 0.24f);
                p.endSize   = rng_.range(0.62f, 0.98f);
            }
            emitParticle(p);
        }
    }

    // 4. Metallic Guardrail & Car-to-Car Scrape / Impact Sparks
    if (car.lastCollision.occurred && car.lastCollision.isMetal &&
        (car.lastCollision.scrapeIntensity > 2.2f || car.lastCollision.normalImpactMps > 3.5f))
    {
        int numSparks = std::clamp(static_cast<int>(car.lastCollision.scrapeIntensity * 1.2f + car.lastCollision.normalImpactMps * 1.8f), 3, 18);
        Vec3 tangDir = car.lastCollision.scrapeVelocity.normalized(-carFwd);
        for (int s = 0; s < numSparks; ++s) {
            CpuParticle sp{};
            sp.kind      = ParticleKind::MetalSpark;
            sp.pos       = car.lastCollision.contactPoint + car.lastCollision.normal * 0.06f
                         + Vec3(rng_.range(-0.08f, 0.08f), rng_.range(-0.06f, 0.10f), rng_.range(-0.08f, 0.08f));
            sp.groundY   = car.lastCollision.contactPoint.y - 0.35f;
            sp.vel       = car.lastCollision.scrapeVelocity * rng_.range(0.35f, 0.80f)
                         - tangDir * rng_.range(2.0f, 7.8f)
                         + car.lastCollision.normal * rng_.range(1.4f, 5.5f)
                         + Vec3(0.0f, rng_.range(1.0f, 4.8f), 0.0f);
            sp.color     = Vec4(1.0f, rng_.range(0.58f, 0.85f), rng_.range(0.18f, 0.38f), 1.0f);
            sp.gravity   = 9.81f;
            sp.drag      = 1.4f;
            sp.maxLife   = rng_.range(0.16f, 0.42f);
            sp.startSize = rng_.range(0.022f, 0.040f);
            sp.endSize   = 0.010f;
            emitParticle(sp);
        }
    }
}

void EffectsSystem::update(float dt, const VehicleState& car, const Track* track) {
    updateMultiCar(dt, &car, 1, track);
}

void EffectsSystem::updateMultiCar(float dt, const VehicleState* cars, int carCount, const Track* track) {
    if (dt <= 0.0f || !cars || carCount <= 0) return;

    const int nCars = std::min(carCount, kMaxEffectCars);
    for (int c = 0; c < nCars; ++c) {
        processSingleCar(c, dt, cars[c], track);
    }

    // Fade temporary wet-tire drying tracks smoothly over time
    if (usedDecalQuads_ > 0) {
        for (uint32_t q = 0; q < usedDecalQuads_; ++q) {
            float rate = decalQuadFadeRate_[q];
            if (rate > 0.0f) {
                float drop = rate * dt;
                uint32_t vb = q * 4;
                for (uint32_t k = 0; k < 4; ++k) {
                    decalVerts_[vb + k].alpha = std::max(0.0f, decalVerts_[vb + k].alpha - drop);
                }
            }
        }
    }

    // Simulate active particles (gravity, sea breeze, drag, ground impact & soft fade)
    const Vec3 coastalWind(1.25f, 0.12f, -0.78f);
    gpuParticles_.clear();

    for (auto& p : particles_) {
        if (!p.alive) continue;
        p.age += dt;
        if (p.age >= p.maxLife) {
            p.alive = false;
            continue;
        }

        float lifeT = p.age / p.maxLife;

        if (p.kind != ParticleKind::WaterWakeRing) {
            p.vel.y -= p.gravity * dt;
            if (p.kind == ParticleKind::GravelChip || p.kind == ParticleKind::MetalSpark) {
                p.vel *= std::exp(-p.drag * dt);
            } else {
                p.vel = lerp(p.vel, coastalWind, 1.0f - std::exp(-p.drag * dt));
            }
            p.pos += p.vel * dt;
            p.rotation += p.rotSpeed * dt;

            // Ground impact for water spray droplets, pebbles & sparks!
            if (p.pos.y <= p.groundY + 0.025f && p.vel.y < 0.0f) {
                p.pos.y = p.groundY + 0.025f;
                if (p.kind == ParticleKind::WaterSpray) {
                    // Droplet splashes & spreads horizontally on road impact
                    p.vel.y = -p.vel.y * 0.12f;
                    p.vel.x *= 0.45f;
                    p.vel.z *= 0.45f;
                    p.age   = std::max(p.age, p.maxLife * 0.72f);
                } else if (p.kind == ParticleKind::GravelChip || p.kind == ParticleKind::MetalSpark) {
                    p.vel.y = -p.vel.y * 0.32f;
                    p.vel.x *= 0.65f;
                    p.vel.z *= 0.65f;
                }
            }
        }

        float fadeIn  = smoothstepf(0.0f, 0.10f, lifeT);
        float fadeOut = 1.0f - smoothstepf(0.24f, 1.0f, lifeT);
        if (p.kind == ParticleKind::MetalSpark || p.kind == ParticleKind::GravelChip) {
            fadeIn  = 1.0f;
            fadeOut = 1.0f - lifeT * lifeT;
        } else if (p.kind == ParticleKind::WaterWakeRing) {
            fadeIn  = smoothstepf(0.0f, 0.08f, lifeT);
            fadeOut = (1.0f - lifeT) * (1.0f - lifeT);
        }

        ParticleInstanceGPU gp{};
        gp.pos      = p.pos;
        gp.size     = lerpf(p.startSize, p.endSize, lifeT);
        // For WaterWakeRing (kind == 5), pass surface normal in gp.vel so vertex shader aligns quad with water plane!
        gp.vel      = (p.kind == ParticleKind::WaterWakeRing) ? p.planeNormal : p.vel;
        gp.alpha    = p.color.w * fadeIn * fadeOut;
        gp.color    = p.color;
        gp.kind     = static_cast<uint32_t>(p.kind);
        gp.rotation = p.rotation;
        gp.stretch  = (p.kind == ParticleKind::MetalSpark)
                    ? clampf(1.5f + p.vel.length() * 0.26f, 1.5f, 6.2f)
                    : ((p.kind == ParticleKind::WaterSpray && p.startSize < 0.10f)
                       ? clampf(1.0f + p.vel.length() * 0.045f, 1.0f, 2.1f)
                       : 1.0f);
        if (gp.alpha > 0.003f) {
            gpuParticles_.push_back(gp);
        }
    }
}

} // namespace cv
