#include "physics/VehiclePhysics.h"
#include <cmath>
#include <algorithm>

namespace sc {

void VehiclePhysics::init(const VehicleParams& params) {
    params_ = params;
    setupWheels();
}

void VehiclePhysics::setupWheels() {
    float halfWB = params_.wheelbase * 0.5f;
    float halfTF = params_.trackFront * 0.5f;
    float halfTR = params_.trackRear * 0.5f;
    float yM = params_.suspMountY;

    // 0: FL, 1: FR, 2: RL, 3: RR
    // In RH chassis frame (+Z forward, +Y up), +X is Driver Left and -X is Driver Right.
    wheels_[0].localMount = { halfTF, yM,  halfWB - params_.cogLongitudinalBias};
    wheels_[0].isFront = true;  wheels_[0].isRight = false; wheels_[0].isDriven = false;

    wheels_[1].localMount = {-halfTF, yM,  halfWB - params_.cogLongitudinalBias};
    wheels_[1].isFront = true;  wheels_[1].isRight = true;  wheels_[1].isDriven = false;

    wheels_[2].localMount = { halfTR, yM, -halfWB - params_.cogLongitudinalBias};
    wheels_[2].isFront = false; wheels_[2].isRight = false; wheels_[2].isDriven = true;

    wheels_[3].localMount = {-halfTR, yM, -halfWB - params_.cogLongitudinalBias};
    wheels_[3].isFront = false; wheels_[3].isRight = true;  wheels_[3].isDriven = true;
}

void VehiclePhysics::reset(const Vec3& roadPos, const Vec3& forward, const Vec3& up) {
    Vec3 f = normalize(forward);
    Vec3 u = normalize(up);
    Vec3 r = normalize(cross(u, f));
    u = normalize(cross(f, r));

    // Place CoG at exact static equilibrium height above road surface
    float staticComp = (params_.mass * 9.81f * 0.25f) / (0.5f * (params_.suspSpringFront + params_.suspSpringRear));
    float staticLen = clampf(params_.suspRestLength - staticComp, params_.suspMinLength, params_.suspRestLength);
    float staticCogH = params_.wheelRadius + staticLen - params_.suspMountY;

    pos_ = roadPos + u * staticCogH;
    orient_ = Quat::fromBasis(r, u, f);
    linVel_ = Vec3(0.0f);
    angVel_ = Vec3(0.0f);

    prevPos_ = pos_;
    prevOrient_ = orient_;

    gear_ = 1;
    engineRpm_ = params_.idleRpm;
    shiftTimer_ = 0.0f;
    shiftCooldown_ = 0.0f;
    reverseHoldTimer_ = 0.0f;
    steerNormalized_ = 0.0f;
    throttleActual_ = 0.0f;
    brakeActual_ = 0.0f;
    handbrakeActive_ = false;
    brakeLightsOn_ = false;
    curbImpact_ = 0.0f;
    lastCollision_ = {};

    for (int i = 0; i < 4; ++i) {
        auto& w = wheels_[static_cast<size_t>(i)];
        w.grounded = true;
        w.suspLength = staticLen;
        w.prevSuspLength = staticLen;
        w.compression = params_.suspRestLength - staticLen;
        w.suspVel = 0.0f;
        w.normalLoad = params_.mass * 9.81f * 0.25f;
        w.waterDepthMm = 0.0f;
        w.dampMask = 0.0f;
        w.tireWetness = 0.0f;
        w.hydroplaneFactor = 0.0f;
        w.waterDragForce = 0.0f;
        w.steerAngle = 0.0f;
        w.angularVel = 0.0f;
        w.slipRatio = 0.0f;
        w.slipAngle = 0.0f;
        w.combinedSlip = 0.0f;
        w.skidIntensity = 0.0f;
        w.contactSpeed = 0.0f;
        w.contactNormal = u;
        w.surface = SurfaceType::DryAsphalt;
        Vec3 mountW = pos_ + orient_.rotate(w.localMount);
        w.hubWorldPos = mountW - u * staticLen;
        w.contactPoint = w.hubWorldPos - u * params_.wheelRadius;

        prevWheelWorldPos_[static_cast<size_t>(i)] = w.hubWorldPos;
        prevWheelSteer_[static_cast<size_t>(i)] = 0.0f;
        prevWheelSpin_[static_cast<size_t>(i)] = w.spinAngle;
        prevWheelComp_[static_cast<size_t>(i)] = w.compression;
    }
}

void VehiclePhysics::setBenchmarkPose(const Vec3& roadPos, const Vec3& forward, const Vec3& up, float speedMps, float steerAngle) {
    prevPos_ = pos_;
    prevOrient_ = orient_;
    for (int i = 0; i < 4; ++i) {
        prevWheelWorldPos_[static_cast<size_t>(i)] = wheels_[static_cast<size_t>(i)].hubWorldPos;
        prevWheelSteer_[static_cast<size_t>(i)] = wheels_[static_cast<size_t>(i)].steerAngle;
        prevWheelSpin_[static_cast<size_t>(i)] = wheels_[static_cast<size_t>(i)].spinAngle;
        prevWheelComp_[static_cast<size_t>(i)] = wheels_[static_cast<size_t>(i)].compression;
    }

    Vec3 f = normalize(forward);
    Vec3 u = normalize(up);
    Vec3 r = normalize(cross(u, f));
    u = normalize(cross(f, r));

    float staticLen = 0.265f;
    float cogH = params_.wheelRadius + staticLen - params_.suspMountY;
    pos_ = roadPos + u * cogH;
    orient_ = Quat::fromBasis(r, u, f);
    linVel_ = f * speedMps;
    angVel_ = Vec3(0.0f);
    gear_ = clampf(speedMps / 12.0f, 1.0f, 5.0f) >= 1.0f ? static_cast<int>(clampf(1.0f + speedMps / 13.5f, 1.0f, 6.0f)) : 1;
    engineRpm_ = clampf(2400.0f + speedMps * 85.0f, params_.idleRpm, params_.redlineRpm);
    steerNormalized_ = clampf(steerAngle / params_.maxSteerLowSpeedRad, -1.0f, 1.0f);
    brakeLightsOn_ = false;
    handbrakeActive_ = false;

    for (int i = 0; i < 4; ++i) {
        auto& w = wheels_[static_cast<size_t>(i)];
        w.grounded = true;
        w.suspLength = staticLen;
        w.compression = params_.suspRestLength - staticLen;
        w.normalLoad = params_.mass * 9.81f * 0.25f;
        w.steerAngle = w.isFront ? steerAngle : 0.0f;
        w.angularVel = speedMps / params_.wheelRadius;
        w.spinAngle = std::fmod(w.spinAngle + w.angularVel * FIXED_DT, TWO_PI);
        w.hubWorldPos = pos_ + orient_.rotate(w.localMount) - u * staticLen;
        w.contactPoint = w.hubWorldPos - u * params_.wheelRadius;
        w.contactNormal = u;
        w.skidIntensity = 0.0f;
    }
}

void VehiclePhysics::updateDriverControls(const ControlInput& input, bool holdAtStart, float dt) {
    // 1. Steering smoothing (independent of FPS via fixed dt)
    float targetSteer = 0.0f;
    if (input.useAnalog) {
        targetSteer = clampf(input.steerAxis, -1.0f, 1.0f);
    } else {
        if (input.steerLeft)  targetSteer -= 1.0f;
        if (input.steerRight) targetSteer += 1.0f;
    }

    if (std::fabs(targetSteer) > 0.005f) {
        float rate = (targetSteer * steerNormalized_ < 0.0f)
            ? params_.steerReturnRateRadPerSec * 1.15f
            : params_.steerRateRadPerSec;
        float diff = targetSteer - steerNormalized_;
        float stepMax = rate * dt;
        steerNormalized_ += clampf(diff, -stepMax, stepMax);
    } else {
        float stepMax = params_.steerReturnRateRadPerSec * dt;
        if (std::fabs(steerNormalized_) <= stepMax) steerNormalized_ = 0.0f;
        else steerNormalized_ -= signf(steerNormalized_) * stepMax;
    }
    steerNormalized_ = clampf(steerNormalized_, -1.0f, 1.0f);

    // 2. Speed-sensitive max steering angle + subtle physical countersteer self-alignment
    float spd = speedMps();
    float fwdSpd = forwardSpeedMps();
    float latSpd = lateralSpeedMps();
    float speedFactor = saturate((spd - 8.0f) / 58.0f);
    float maxSteer = lerpf(params_.maxSteerLowSpeedRad, params_.maxSteerHighSpeedRad,
                           std::pow(speedFactor, 0.72f));

    float alignAngle = 0.0f;
    if (fwdSpd > 6.0f && std::fabs(latSpd) > 1.2f) {
        float driftAngle = std::atan2(latSpd, fwdSpd);
        alignAngle = clampf(driftAngle * params_.counterSteerAssist, -14.0f * DEG2RAD, 14.0f * DEG2RAD);
    }

    float baseSteerAngle = clampf(steerNormalized_ * maxSteer + alignAngle,
                                  -params_.maxSteerLowSpeedRad, params_.maxSteerLowSpeedRad);

    // Subtle Ackermann steering geometry
    for (int i = 0; i < 2; ++i) {
        float a = baseSteerAngle;
        if ((i == 0 && a < 0.0f) || (i == 1 && a > 0.0f)) {
            a *= 1.06f;
        }
        wheels_[static_cast<size_t>(i)].steerAngle = a;
    }
    wheels_[2].steerAngle = 0.0f;
    wheels_[3].steerAngle = 0.0f;

    // 3. Throttle / Brake / Reverse state machine
    handbrakeActive_ = input.handbrake;

    float reqThrottle = input.useAnalog ? saturate(input.throttleAxis) : (input.throttle ? 1.0f : 0.0f);
    float reqBrake    = input.useAnalog ? saturate(input.brakeAxis)    : (input.brake ? 1.0f : 0.0f);
    bool throttlePressed = reqThrottle > 0.02f;
    bool brakePressed    = reqBrake > 0.02f;

    if (holdAtStart) {
        throttleActual_ = reqThrottle * 0.85f;
        brakeActual_ = 1.0f;
        brakeLightsOn_ = false;
        gear_ = 1;
        reverseHoldTimer_ = 0.0f;
        return;
    }

    float rawThrottle = 0.0f;
    float rawBrake = 0.0f;

    if (gear_ == 0) {
        // Reverse gear
        if (throttlePressed) {
            if (fwdSpd < -0.35f) {
                rawBrake = reqThrottle;
                rawThrottle = 0.0f;
            } else {
                gear_ = 1;
                reverseHoldTimer_ = 0.0f;
                rawThrottle = reqThrottle;
            }
        } else if (brakePressed) {
            rawThrottle = reqBrake;
        } else {
            if (std::fabs(fwdSpd) < 0.25f) {
                reverseHoldTimer_ = std::max(0.0f, reverseHoldTimer_ - dt);
                if (reverseHoldTimer_ <= 0.0f) gear_ = 1;
            }
        }
        brakeLightsOn_ = (rawBrake > 0.1f);
    } else {
        // Forward gears 1..6
        if (brakePressed) {
            if (fwdSpd > 0.45f) {
                rawBrake = reqBrake;
                reverseHoldTimer_ = 0.0f;
            } else {
                rawBrake = reqBrake;
                if (!throttlePressed) {
                    reverseHoldTimer_ += dt;
                    if (reverseHoldTimer_ >= 0.28f) {
                        gear_ = 0;
                        rawBrake = 0.0f;
                        rawThrottle = reqBrake;
                    }
                } else {
                    reverseHoldTimer_ = 0.0f;
                }
            }
        } else {
            reverseHoldTimer_ = 0.0f;
        }

        if (throttlePressed && gear_ != 0) {
            rawThrottle = reqThrottle;
        }
        brakeLightsOn_ = (rawBrake > 0.1f);
    }

    float pedalRate = 18.0f * dt;
    throttleActual_ += clampf(rawThrottle - throttleActual_, -pedalRate, pedalRate);
    brakeActual_    += clampf(rawBrake - brakeActual_, -pedalRate, pedalRate);
}

void VehiclePhysics::updateGearboxAndEngine(float dt) {
    if (shiftTimer_ > 0.0f) shiftTimer_ = std::max(0.0f, shiftTimer_ - dt);
    if (shiftCooldown_ > 0.0f) shiftCooldown_ = std::max(0.0f, shiftCooldown_ - dt);

    float avgRearOmega = 0.5f * (wheels_[2].angularVel + wheels_[3].angularVel);
    float gearRatio = params_.gearRatios[static_cast<size_t>(gear_)];
    float wheelRpm = (avgRearOmega * gearRatio * params_.finalDrive) * (60.0f / TWO_PI);

    float clutchMinRpm = params_.idleRpm + throttleActual_ * 2600.0f;
    float targetRpm = std::max(params_.idleRpm, std::fabs(wheelRpm));
    if (std::fabs(forwardSpeedMps()) < 7.0f || handbrakeActive_) {
        targetRpm = std::max(targetRpm, clutchMinRpm);
    }

    float rpmBlend = 1.0f - std::exp(-18.0f * dt);
    engineRpm_ = lerpf(engineRpm_, targetRpm, rpmBlend);
    engineRpm_ = clampf(engineRpm_, params_.idleRpm, params_.redlineRpm + 180.0f);

    if (gear_ >= 1 && shiftCooldown_ <= 0.0f) {
        float chassisOmega = std::max(0.0f, forwardSpeedMps()) / params_.wheelRadius;
        float groundRpm = (chassisOmega * gearRatio * params_.finalDrive) * (60.0f / TWO_PI);
        float shiftCheckRpm = std::min(engineRpm_, groundRpm * 1.12f + 300.0f);

        if (gear_ < 6 && shiftCheckRpm >= params_.shiftUpRpm && throttleActual_ > 0.1f) {
            ++gear_;
            shiftTimer_ = params_.shiftDuration;
            shiftCooldown_ = 0.35f;
        } else if (gear_ > 1) {
            float lowerRatio = params_.gearRatios[static_cast<size_t>(gear_ - 1)];
            float rpmInLower = (chassisOmega * lowerRatio * params_.finalDrive) * (60.0f / TWO_PI);
            if (groundRpm < params_.shiftDownRpm && rpmInLower < params_.shiftUpRpm * 0.88f) {
                --gear_;
                shiftTimer_ = params_.shiftDuration * 0.7f;
                shiftCooldown_ = 0.30f;
            }
        }
    }
}

void VehiclePhysics::step(const Track& track, const ControlInput& input, bool holdAtStart, float dt) {
    elapsedSimTime_ += dt;

    prevPos_ = pos_;
    prevOrient_ = orient_;
    for (int i = 0; i < 4; ++i) {
        prevWheelWorldPos_[static_cast<size_t>(i)] = wheels_[static_cast<size_t>(i)].hubWorldPos;
        prevWheelSteer_[static_cast<size_t>(i)] = wheels_[static_cast<size_t>(i)].steerAngle;
        prevWheelSpin_[static_cast<size_t>(i)] = wheels_[static_cast<size_t>(i)].spinAngle;
        prevWheelComp_[static_cast<size_t>(i)] = wheels_[static_cast<size_t>(i)].compression;
    }

    lastCollision_ = {};
    curbImpact_ = std::max(0.0f, curbImpact_ - dt * 4.5f);

    updateDriverControls(input, holdAtStart, dt);

    if (holdAtStart) {
        float targetRev = params_.idleRpm + throttleActual_ * 5400.0f;
        engineRpm_ = lerpf(engineRpm_, targetRev, 1.0f - std::exp(-10.0f * dt));
        linVel_ = Vec3(0.0f);
        angVel_ = Vec3(0.0f);
        for (auto& w : wheels_) {
            w.angularVel = 0.0f;
            w.skidIntensity = 0.0f;
            w.slipRatio = 0.0f;
            w.slipAngle = 0.0f;
            w.combinedSlip = 0.0f;
            w.hydroplaneFactor = 0.0f;
            w.waterDragForce = 0.0f;
        }
        return;
    }

    updateGearboxAndEngine(dt);

    Vec3 chassisRight = orient_.right();
    Vec3 chassisUp = orient_.up();
    Vec3 chassisFwd = orient_.forward();
    Vec3 rayDir = -chassisUp;

    Vec3 totalForce(0.0f, -params_.mass * 9.81f, 0.0f);
    Vec3 totalTorque(0.0f);

    // ------------------------------------------------------------------------
    // 1. Suspension Raycasts, Shared Water Depth & Normal Loads
    // ------------------------------------------------------------------------
    float maxRayDist = params_.suspRestLength + params_.wheelRadius + 0.02f;
    std::array<float, 4> springForces{};

    for (int i = 0; i < 4; ++i) {
        auto& w = wheels_[static_cast<size_t>(i)];
        w.prevSuspLength = w.suspLength;

        Vec3 mountWorld = pos_ + orient_.rotate(w.localMount);
        float topPad = 0.25f;
        Vec3 rayOrig = mountWorld + chassisUp * topPad;
        RayHit hit = track.raycastSurface(rayOrig, rayDir, maxRayDist + topPad);

        if (hit.hit) {
            float distFromMount = hit.distance - topPad;
            float targetSuspLen = distFromMount - params_.wheelRadius;

            if (targetSuspLen <= params_.suspRestLength) {
                w.grounded = true;
                w.contactPoint = hit.point;
                w.contactNormal = hit.normal;
                w.surface = hit.surface;
                w.waterDepthMm = hit.waterDepthMm;
                w.dampMask = hit.dampMask;

                const auto& sp = params_.surface(w.surface);
                float rumbleOffset = 0.0f;
                if (sp.bumpiness > 0.0f && speedMps() > 2.0f) {
                    float phase = (w.surface == SurfaceType::Curb)
                        ? (hit.point.x + hit.point.z) * 4.5f
                        : (hit.point.z * 3.2f);
                    rumbleOffset = std::sin(phase) * sp.bumpiness;
                    if (w.surface == SurfaceType::Curb) {
                        curbImpact_ = std::max(curbImpact_, saturate(speedMps() / 35.0f) * 0.7f);
                    }
                }

                float clampedLen = std::max(params_.suspMinLength * 0.65f, targetSuspLen);
                w.suspLength = clampf(clampedLen, params_.suspMinLength, params_.suspRestLength);
                w.compression = params_.suspRestLength - clampedLen;
                w.suspVel = (w.prevSuspLength - w.suspLength) / dt;

                float kSpring = w.isFront ? params_.suspSpringFront : params_.suspSpringRear;
                float fSpring = kSpring * std::max(0.0f, w.compression + rumbleOffset);

                float overBump = (params_.suspRestLength - params_.suspMinLength) < w.compression
                    ? (w.compression - (params_.suspRestLength - params_.suspMinLength)) : 0.0f;
                if (overBump > 0.0f) {
                    fSpring += params_.suspBumpStopK * overBump;
                }

                float cDamp = (w.suspVel >= 0.0f) ? params_.suspDamperBump : params_.suspDamperRebound;
                float fDamp = cDamp * w.suspVel;

                float cosAlign = std::max(0.25f, dot(chassisUp, hit.normal));
                springForces[static_cast<size_t>(i)] = std::max(0.0f, (fSpring + fDamp) * cosAlign);
                w.hubWorldPos = mountWorld - chassisUp * w.suspLength;
            } else {
                w.grounded = false;
            }
        } else {
            w.grounded = false;
        }

        if (!w.grounded) {
            w.suspLength = std::min(params_.suspRestLength, w.suspLength + 1.8f * dt);
            w.compression = 0.0f;
            w.suspVel = 0.0f;
            w.normalLoad = 0.0f;
            w.waterDepthMm = 0.0f;
            w.dampMask = 0.0f;
            w.hydroplaneFactor = 0.0f;
            w.waterDragForce = 0.0f;
            w.slipRatio = 0.0f;
            w.slipAngle = 0.0f;
            w.combinedSlip = 0.0f;
            w.skidIntensity = 0.0f;
            w.hubWorldPos = mountWorld - chassisUp * w.suspLength;
            w.contactPoint = w.hubWorldPos - chassisUp * params_.wheelRadius;
            springForces[static_cast<size_t>(i)] = 0.0f;
        }
    }

    // Anti-roll bars
    auto applyArb = [&](int idxL, int idxR, float kArb) {
        auto& wl = wheels_[static_cast<size_t>(idxL)];
        auto& wr = wheels_[static_cast<size_t>(idxR)];
        if (wl.grounded && wr.grounded) {
            float diff = wl.compression - wr.compression;
            float fArb = diff * kArb;
            springForces[static_cast<size_t>(idxL)] = std::max(0.0f, springForces[static_cast<size_t>(idxL)] + fArb);
            springForces[static_cast<size_t>(idxR)] = std::max(0.0f, springForces[static_cast<size_t>(idxR)] - fArb);
        }
    };
    applyArb(0, 1, params_.arbFront);
    applyArb(2, 3, params_.arbRear);

    for (int i = 0; i < 4; ++i) {
        auto& w = wheels_[static_cast<size_t>(i)];
        w.normalLoad = springForces[static_cast<size_t>(i)];
        if (w.grounded && w.normalLoad > 0.0f) {
            Vec3 suspDir = normalize(lerp(chassisUp, w.contactNormal, 0.5f));
            Vec3 fNormal = suspDir * w.normalLoad;
            Vec3 rArm = w.hubWorldPos - pos_;
            totalForce += fNormal;
            totalTorque += cross(rArm, fNormal);
        }
    }

    // ------------------------------------------------------------------------
    // 2. Drive Torque Distribution (RWD with Limited-Slip Differential)
    // ------------------------------------------------------------------------
    float gearRatio = params_.gearRatios[static_cast<size_t>(gear_)];
    float engineTorque = 0.0f;
    if (shiftTimer_ <= 0.0f) {
        float revCut = 1.0f - smoothstep(params_.redlineRpm - 120.0f, params_.redlineRpm + 140.0f, engineRpm_);
        float peakT = params_.sampleEngineTorque(engineRpm_);
        if (throttleActual_ > 0.01f) {
            engineTorque = peakT * throttleActual_ * revCut;
        } else {
            float rpmFrac = saturate((engineRpm_ - params_.idleRpm) / (params_.redlineRpm - params_.idleRpm));
            engineTorque = -params_.engineBrakingTorque * rpmFrac;
        }
    }
    float totalDriveTorque = engineTorque * gearRatio * params_.finalDrive * params_.drivetrainEfficiency;
    if (handbrakeActive_) totalDriveTorque *= 0.15f;

    // Gentle sport-mode traction modulation (same for player and AI, off when handbraking)
    if (!handbrakeActive_ && throttleActual_ > 0.1f && gear_ >= 1) {
        float avgRearSlip = 0.5f * (wheels_[2].slipRatio + wheels_[3].slipRatio);
        if (avgRearSlip > 0.45f) {
            float tcScale = lerpf(1.0f, 0.35f, smoothstep(0.45f, 1.05f, avgRearSlip));
            totalDriveTorque *= tcScale;
        }
    }

    float omegaDiff = wheels_[2].angularVel - wheels_[3].angularVel;
    float lsdTransfer = clampf(omegaDiff * 25.0f, -1.0f, 1.0f) * params_.lsdLockFactor * 0.5f;
    float rearDriveShareL = 0.5f - lsdTransfer;
    float rearDriveShareR = 0.5f + lsdTransfer;

    // ------------------------------------------------------------------------
    // 3. Per-Wheel Tire Forces, Standing-Water Hydroplaning & Displacement Drag
    // ------------------------------------------------------------------------
    for (int i = 0; i < 4; ++i) {
        auto& w = wheels_[static_cast<size_t>(i)];

        float driveT = 0.0f;
        if (w.isDriven) {
            driveT = totalDriveTorque * (w.isRight ? rearDriveShareR : rearDriveShareL);
        }

        Quat steerQ = Quat::fromAxisAngle(chassisUp, -w.steerAngle);
        Vec3 wheelFwd = steerQ.rotate(chassisFwd);
        Vec3 wheelRight = steerQ.rotate(-chassisRight);

        if (w.grounded && w.normalLoad > 1.0f) {
            wheelFwd = normalizeSafe(wheelFwd - w.contactNormal * dot(wheelFwd, w.contactNormal), chassisFwd);
            wheelRight = normalizeSafe(cross(wheelFwd, w.contactNormal), -chassisRight);

            Vec3 rContact = w.contactPoint - pos_;
            Vec3 vContact = linVel_ + cross(angVel_, rContact);
            float vx = dot(vContact, wheelFwd);
            float vy = dot(vContact, wheelRight);
            w.contactSpeed = std::sqrt(vx * vx + vy * vy);

            const auto& surf = params_.surface(w.surface);

            // Update tire tread wetness (picks up water in damp/pooled zones, gradually dries on dry asphalt)
            float surfaceWetTarget = saturate(w.dampMask * 0.65f + (w.waterDepthMm / 4.0f));
            if (surfaceWetTarget > w.tireWetness) {
                float pickRate = params_.tireWetPickRate * (0.25f + w.contactSpeed * 0.18f);
                w.tireWetness = std::min(1.0f, w.tireWetness + (surfaceWetTarget - w.tireWetness) * (1.0f - std::exp(-pickRate * dt)));
            } else {
                float rolledDist = w.contactSpeed * dt;
                float dryDrop = (rolledDist / std::max(params_.tireDryDistanceM, 5.0f)) + 0.015f * dt;
                w.tireWetness = std::max(0.0f, w.tireWetness - dryDrop);
            }

            // Compute continuous surface friction multiplier + partial hydroplaning + water displacement drag
            float effFrictionMult = surf.frictionMult;
            float effSlipFalloff = surf.slipFalloff;
            w.hydroplaneFactor = 0.0f;
            w.waterDragForce = 0.0f;

            if (w.surface == SurfaceType::DryAsphalt || w.surface == SurfaceType::WetAsphalt) {
                float depthNorm = saturate(w.waterDepthMm / 12.0f);
                float speedHydro = smoothstep(params_.hydroplaneStartSpeedMps, params_.hydroplaneFullSpeedMps, w.contactSpeed);
                float depthHydro = smoothstep(1.2f, params_.hydroplaneRefDepthMm, w.waterDepthMm);
                w.hydroplaneFactor = speedHydro * depthHydro;

                float wetDrop = params_.waterDampGripLoss * w.dampMask
                              + params_.waterPoolGripLoss * depthNorm
                              + params_.hydroplaneMaxGripLoss * w.hydroplaneFactor;
                float residualDryDrop = (1.0f - w.dampMask) * (params_.tireResidualWetGripLoss * w.tireWetness);

                effFrictionMult = clampf(1.0f - wetDrop - residualDryDrop, params_.waterMinAsphaltFriction, 1.0f);
                effSlipFalloff = lerpf(0.78f, 0.64f, saturate(w.dampMask * 0.5f + depthNorm * 0.7f));

                // Hydrodynamic water displacement drag: F = Cd * 0.5 * rho * (depth_m * width) * v^2
                // Opposes exact contact velocity (works cleanly in forward, reverse, and sideways slides!)
                if (w.waterDepthMm > 0.15f && w.contactSpeed > 0.4f) {
                    float depthMeters = w.waterDepthMm * 0.001f;
                    float area = depthMeters * params_.wheelWidth;
                    w.waterDragForce = params_.waterDisplacementDragCd * 0.5f * params_.waterDensityKgM3
                                     * area * w.contactSpeed * w.contactSpeed;
                    // Clamp peak splash impulse to stay numerically rock-solid at extreme speeds
                    w.waterDragForce = std::min(w.waterDragForce, 2600.0f);
                }
            }

            float Fz = w.normalLoad;
            float loadNorm = Fz / 3600.0f;
            float mu = params_.tirePeakMuDry * effFrictionMult * (1.0f - params_.loadSensitivity * (loadNorm - 1.0f));
            mu = clampf(mu, 0.28f, 1.35f);
            float maxForce = Fz * mu;

            float wheelBrakeMax = params_.maxBrakeTorqueTotal * (w.isFront ? params_.brakeFrontBias : (1.0f - params_.brakeFrontBias)) * 0.5f;
            float brakeT = wheelBrakeMax * brakeActual_;
            if (brakeActual_ > 0.1f && std::fabs(vx) > 2.5f && w.slipRatio < -params_.absSlipThreshold) {
                brakeT *= 0.45f;
            }
            float hbT = (!w.isFront && handbrakeActive_) ? params_.handbrakeRearTorque : 0.0f;

            float vWheel = w.angularVel * params_.wheelRadius;
            float vDenom = std::max(std::fabs(vx), 1.8f);
            float kappa = clampf((vWheel - vx) / vDenom, -1.6f, 1.6f);

            float alpha = -std::atan2(vy, std::max(std::fabs(vx), 1.8f));
            float lowSpeedFade = smoothstep(0.05f, 1.4f, w.contactSpeed);

            w.slipRatio = kappa;
            w.slipAngle = alpha;

            float sxRaw = kappa / params_.tireLongPeakSlip;
            float syRaw = (alpha / params_.tireLatPeakAngle) * (w.isFront ? 1.0f : params_.rearLatGripMult);
            float sx = clampf(sxRaw, -2.4f, 2.4f);
            float sy = clampf(syRaw, -3.2f, 3.2f);
            float sMag = std::sqrt(sx * sx + sy * sy);
            w.combinedSlip = std::sqrt(sxRaw * sxRaw + syRaw * syRaw);

            float muNorm = 0.0f;
            if (sMag > 1e-5f) {
                float B = params_.pacejkaB;
                float C = params_.pacejkaC;
                float E = params_.pacejkaE;
                float bx = B * sMag;
                float raw = std::sin(C * std::atan(bx - E * (bx - std::atan(bx))));
                float highSlipBlend = smoothstep(1.1f, 3.2f, sMag);
                muNorm = lerpf(raw, effSlipFalloff, highSlipBlend);
            }

            float Fx = 0.0f;
            float Fy = 0.0f;
            if (sMag > 1e-5f) {
                float Ftotal = maxForce * muNorm;
                Fx = Ftotal * (sx / sMag);
                Fy = Ftotal * (sy / sMag) * lowSpeedFade;
            }

            if (w.contactSpeed < 1.6f) {
                float stopDamp = (1.0f - lowSpeedFade);
                Fy += clampf(-vy * Fz * 0.45f * stopDamp, -maxForce * 0.6f, maxForce * 0.6f);
                if (brakeActual_ > 0.2f || handbrakeActive_ || (throttleActual_ < 0.05f && std::fabs(vx) < 0.25f)) {
                    Fx += clampf(-vx * Fz * 0.55f * stopDamp, -maxForce * 0.7f, maxForce * 0.7f);
                }
            }

            float fMag = std::sqrt(Fx * Fx + Fy * Fy);
            if (fMag > maxForce) {
                float sc = maxForce / fMag;
                Fx *= sc;
                Fy *= sc;
            }

            float fRoll = -signf(vx) * Fz * surf.rollingResistance * smoothstep(0.02f, 0.35f, std::fabs(vx));
            float fOffroad = -vx * surf.linearDrag;

            Vec3 tireForce = wheelFwd * (Fx + fRoll + fOffroad) + wheelRight * Fy;

            // Add hydrodynamic water-displacement drag along opposing surface-tangent velocity
            if (w.waterDragForce > 0.01f && w.contactSpeed > 0.4f) {
                Vec3 vPlane = wheelFwd * vx + wheelRight * vy;
                Vec3 dragDir = -vPlane / std::max(w.contactSpeed, 0.4f);
                tireForce += dragDir * w.waterDragForce;
            }

            Vec3 forcePoint = w.contactPoint + w.contactNormal * 0.06f;
            Vec3 rForce = forcePoint - pos_;
            totalForce += tireForce;
            totalTorque += cross(rForce, tireForce);

            float netWheelT = driveT - Fx * params_.wheelRadius;
            float omega = w.angularVel + (netWheelT / params_.wheelInertia) * dt;

            float totalBrakeT = brakeT + hbT;
            if (totalBrakeT > 0.0f) {
                float maxDeltaOmega = (totalBrakeT / params_.wheelInertia) * dt;
                if (std::fabs(omega) <= maxDeltaOmega) {
                    omega = 0.0f;
                } else {
                    omega -= signf(omega) * maxDeltaOmega;
                }
            }

            if (hbT > 100.0f) {
                omega *= std::exp(-35.0f * dt);
            }
            w.angularVel = clampf(omega, -120.0f, 260.0f);
            w.spinAngle = std::fmod(w.spinAngle + w.angularVel * dt, TWO_PI);

            float slipOver = std::max(0.0f, sMag - 0.82f);
            float speedMask = smoothstep(1.8f, 5.5f, std::max(w.contactSpeed, std::fabs(vWheel)));
            float loadMask = smoothstep(500.0f, 2200.0f, Fz);
            float rawSkid = saturate(slipOver * 0.65f) * speedMask * loadMask;
            if (!w.isFront && handbrakeActive_ && w.contactSpeed > 3.0f) {
                rawSkid = std::max(rawSkid, saturate(w.contactSpeed / 14.0f) * loadMask);
            }
            w.skidIntensity = lerpf(w.skidIntensity, rawSkid, 1.0f - std::exp(-20.0f * dt));
        } else {
            float wheelBrakeMax = params_.maxBrakeTorqueTotal * (w.isFront ? params_.brakeFrontBias : (1.0f - params_.brakeFrontBias)) * 0.5f;
            float totalBrakeT = wheelBrakeMax * brakeActual_ + ((!w.isFront && handbrakeActive_) ? params_.handbrakeRearTorque : 0.0f);
            float omega = w.angularVel + (driveT / params_.wheelInertia) * dt;
            float maxDelta = (totalBrakeT / params_.wheelInertia) * dt;
            if (std::fabs(omega) <= maxDelta) omega = 0.0f;
            else omega -= signf(omega) * maxDelta;
            omega *= std::exp(-1.5f * dt);
            w.angularVel = clampf(omega, -120.0f, 260.0f);
            w.spinAngle = std::fmod(w.spinAngle + w.angularVel * dt, TWO_PI);
            w.skidIntensity = 0.0f;
            w.hydroplaneFactor = 0.0f;
            w.waterDragForce = 0.0f;
        }
    }

    // ------------------------------------------------------------------------
    // 4. Aerodynamic Drag, Downforce & Viscous Drivetrain Resistance
    // ------------------------------------------------------------------------
    float spd = length(linVel_);
    if (spd > 0.05f) {
        float qDyn = 0.5f * params_.airDensity * spd * spd;
        Vec3 dragDir = -linVel_ / spd;
        float fAero = qDyn * params_.dragAreaCdA;
        float fVisc = spd * params_.drivetrainViscousDrag;
        totalForce += dragDir * (fAero + fVisc);

        float fDown = qDyn * params_.downforceClA;
        totalForce += (-chassisUp) * fDown;
    }

    // ------------------------------------------------------------------------
    // 5. Symplectic Euler Rigid Body Integration
    // ------------------------------------------------------------------------
    linVel_ += (totalForce / params_.mass) * dt;

    Vec3 localTorque = orient_.invRotate(totalTorque);
    Vec3 localAngVel = orient_.invRotate(angVel_);

    Vec3 Iw = {params_.inertia.x * localAngVel.x, params_.inertia.y * localAngVel.y, params_.inertia.z * localAngVel.z};
    Vec3 gyro = cross(localAngVel, Iw);
    Vec3 localAngAccel = {
        (localTorque.x - gyro.x) / params_.inertia.x,
        (localTorque.y - gyro.y) / params_.inertia.y,
        (localTorque.z - gyro.z) / params_.inertia.z
    };
    localAngVel += localAngAccel * dt;

    localAngVel.x *= std::exp(-0.55f * dt);
    localAngVel.y *= std::exp(-0.35f * dt);
    localAngVel.z *= std::exp(-0.65f * dt);
    angVel_ = orient_.rotate(localAngVel);

    if (throttleActual_ < 0.02f && speedMps() < 0.08f && length(angVel_) < 0.04f) {
        int groundedCount = 0;
        for (const auto& w : wheels_) if (w.grounded) ++groundedCount;
        if (groundedCount >= 3 && (brakeActual_ > 0.1f || handbrakeActive_ || std::fabs(chassisFwd.y) < 0.12f)) {
            linVel_ *= std::exp(-22.0f * dt);
            angVel_ *= std::exp(-22.0f * dt);
        }
    }

    pos_ += linVel_ * dt;
    Quat dq(angVel_.x * 0.5f * dt, angVel_.y * 0.5f * dt, angVel_.z * 0.5f * dt, 0.0f);
    Quat qDelta = dq * orient_;
    orient_ = Quat::normalize({
        orient_.x + qDelta.x, orient_.y + qDelta.y,
        orient_.z + qDelta.z, orient_.w + qDelta.w
    });

    // ------------------------------------------------------------------------
    // 6. Oriented Chassis vs Track Barriers / Guardrails / Walls Collision
    // ------------------------------------------------------------------------
    solveBarrierCollisions(track, dt);
    updateFinalWheelHubs();
}

void VehiclePhysics::enforceBarriers(const Track& track, float dt) {
    solveBarrierCollisions(track, dt);
    updateFinalWheelHubs();
}

void VehiclePhysics::updateFinalWheelHubs() {
    Vec3 finalUp = orient_.up();
    for (auto& w : wheels_) {
        w.hubWorldPos = pos_ + orient_.rotate(w.localMount) - finalUp * w.suspLength;
    }
}

Vec3 VehiclePhysics::invInertiaWorld(const Vec3& vWorld) const {
    Vec3 vl = orient_.invRotate(vWorld);
    vl.x /= params_.inertia.x;
    vl.y /= params_.inertia.y;
    vl.z /= params_.inertia.z;
    return orient_.rotate(vl);
}

void VehiclePhysics::solveBarrierCollisions(const Track& track, float /*dt*/) {
    const float hx = params_.width * 0.49f;
    const float hz = params_.length * 0.48f;
    const float hy = 0.12f;

    const Vec3 localHull[8] = {
        {-hx, hy,  hz}, { hx, hy,  hz},
        {-hx, hy, -hz}, { hx, hy, -hz},
        {-hx, hy,  0.0f}, { hx, hy,  0.0f},
        {0.0f, hy,  hz}, {0.0f, hy, -hz}
    };

    AABB queryBox;
    Vec3 pad(params_.length * 0.65f, 1.5f, params_.length * 0.65f);
    queryBox.expand(prevPos_ - pad);
    queryBox.expand(prevPos_ + pad);
    queryBox.expand(pos_ - pad);
    queryBox.expand(pos_ + pad);

    track.queryBarriers(queryBox, barrierScratch_);
    if (barrierScratch_.empty()) return;

    const auto& barriers = track.barriers();
    Vec3 bestNormal(0.0f);
    Vec3 bestContactPoint(0.0f);
    float maxPenetration = 0.0f;
    bool hitWall = false;

    for (int bIdx : barrierScratch_) {
        const BarrierSegment& seg = barriers[static_cast<size_t>(bIdx)];
        if (pos_.y < seg.a.y - 1.5f || pos_.y > std::max(seg.a.y, seg.b.y) + seg.height + 0.8f) continue;

        Vec3 segDir = seg.b - seg.a;
        float segLenSq = segDir.x * segDir.x + segDir.z * segDir.z;
        if (segLenSq < 1e-4f) continue;

        auto evalPoint = [&](const Vec3& p, const Vec3& prevP) {
            float tProj = ((p.x - seg.a.x) * segDir.x + (p.z - seg.a.z) * segDir.z) / segLenSq;
            if (tProj < -0.15f || tProj > 1.15f) return;
            float tClamped = clampf(tProj, 0.0f, 1.0f);
            Vec3 closest = lerp(seg.a, seg.b, tClamped);

            float signedDist = (p.x - closest.x) * seg.normal.x + (p.z - closest.z) * seg.normal.z;
            float prevSigned = (prevP.x - closest.x) * seg.normal.x + (prevP.z - closest.z) * seg.normal.z;

            if (signedDist < 0.0f && (prevSigned >= -0.8f || signedDist > -2.5f)) {
                float pen = -signedDist;
                if (pen > maxPenetration) {
                    maxPenetration = pen;
                    bestNormal = seg.normal;
                    bestContactPoint = {closest.x, p.y, closest.z};
                    hitWall = seg.isWall;
                }
            }
        };

        for (int k = 0; k < 8; ++k) {
            Vec3 wp = pos_ + orient_.rotate(localHull[k]);
            Vec3 pwp = prevPos_ + prevOrient_.rotate(localHull[k]);
            evalPoint(wp, pwp);
        }
    }

    if (maxPenetration > 1e-4f) {
        Vec3 n = normalize(Vec3(bestNormal.x, 0.0f, bestNormal.z));
        Vec3 r = bestContactPoint - pos_;
        r.y *= 0.25f;

        Vec3 vRel = linVel_ + cross(angVel_, r);
        float vn = dot(vRel, n);

        if (vn < 0.0f) {
            Vec3 rCrossN = cross(r, n);
            float angTerm = dot(cross(invInertiaWorld(rCrossN), r), n);
            float invMassEff = (1.0f / params_.mass) + angTerm;

            float e = params_.collisionRestitution;
            float jn = -(1.0f + e) * vn / std::max(invMassEff, 1e-6f);
            jn = std::max(0.0f, jn);

            Vec3 impulseN = n * jn;
            linVel_ += impulseN / params_.mass;
            angVel_ += invInertiaWorld(cross(r, impulseN));

            Vec3 vAfter = linVel_ + cross(angVel_, r);
            Vec3 vTang = vAfter - n * dot(vAfter, n);
            float vtLen = length(vTang);
            if (vtLen > 0.05f) {
                Vec3 tDir = vTang / vtLen;
                Vec3 rCrossT = cross(r, tDir);
                float angTermT = dot(cross(invInertiaWorld(rCrossT), r), tDir);
                float invMassT = (1.0f / params_.mass) + angTermT;
                float jt = -vtLen / std::max(invMassT, 1e-6f);
                float maxFriction = params_.collisionFriction * jn;
                jt = clampf(jt, -maxFriction, maxFriction);

                Vec3 impulseT = tDir * jt;
                linVel_ += impulseT / params_.mass;
                angVel_ += invInertiaWorld(cross(r, impulseT));
            }

            if (!lastCollision_.occurred || -vn > lastCollision_.impactSpeed) {
                lastCollision_.occurred = true;
                lastCollision_.carToCar = false;
                lastCollision_.otherCarIndex = -1;
                lastCollision_.point = bestContactPoint;
                lastCollision_.normal = n;
                lastCollision_.tangentVel = vTang;
                lastCollision_.impactSpeed = -vn;
                lastCollision_.metallicBarrier = !hitWall;
            }
        }

        const float slop = 0.005f;
        float pushOut = std::max(0.0f, maxPenetration - slop);
        pos_ += n * pushOut;
    }
}

// ============================================================================
// Oriented 2D/3D Rigid-Body Car-to-Car Contact Solver (OBB SAT + Impulse)
// Handles glancing side touches, rear-end braking hits, barrier pinches, and
// 4-car pileups with full yaw torque, friction, low restitution, and zero NaN.
// ============================================================================
namespace {

struct Obb2D {
    Vec2 c;
    Vec2 ax[2]; // unit right, unit fwd in XZ
    float he[2];
};

Obb2D makeCarObb2D(const VehiclePhysics& car, const Vec3& posOverride, const Quat& rotOverride) {
    Obb2D b;
    b.c = {posOverride.x, posOverride.z};
    Vec3 fwd3 = rotOverride.forward();
    Vec2 fwd = normalize(Vec2(fwd3.x, fwd3.z));
    if (lengthSq(fwd) < 1e-4f) fwd = {0.0f, 1.0f};
    Vec2 right = {-fwd.y, fwd.x};
    b.ax[0] = right;
    b.ax[1] = fwd;
    b.he[0] = car.params().width * 0.485f;
    b.he[1] = car.params().length * 0.485f;
    return b;
}

bool testObbSat2D(const Obb2D& a, const Obb2D& b, Vec2& outNormalBtoA, float& outPen, Vec2& outContactXZ) {
    Vec2 d = a.c - b.c;
    float minPen = 1e9f;
    Vec2 bestAxis{1.0f, 0.0f};
    int bestOwner = 0; // 0 = axis from A, 1 = axis from B

    const Vec2 axes[4] = {a.ax[0], a.ax[1], b.ax[0], b.ax[1]};
    for (int k = 0; k < 4; ++k) {
        Vec2 axis = axes[k];
        float projA = a.he[0] * std::fabs(dot(a.ax[0], axis)) + a.he[1] * std::fabs(dot(a.ax[1], axis));
        float projB = b.he[0] * std::fabs(dot(b.ax[0], axis)) + b.he[1] * std::fabs(dot(b.ax[1], axis));
        float dist = dot(d, axis);
        float pen = (projA + projB) - std::fabs(dist);
        if (pen <= 0.0f) return false;
        if (pen < minPen) {
            minPen = pen;
            bestAxis = (dist >= 0.0f) ? axis : -axis; // points from B toward A
            bestOwner = (k < 2) ? 0 : 1;
        }
    }

    outNormalBtoA = bestAxis;
    outPen = minPen;

    // Compute exact face-to-face overlap midpoint via 1D segment clipping against reference face.
    // This ensures straight rear-end hits transfer clean longitudinal momentum without spurious
    // corner-spin torque, while true off-center impacts still generate realistic yaw impulse.
    auto clipFaceMidpoint = [](const Obb2D& refBox, int refAxisIdx, float refSign, const Obb2D& incBox) -> Vec2 {
        int tanIdx = 1 - refAxisIdx;
        Vec2 refN = refBox.ax[refAxisIdx] * refSign;
        Vec2 refT = refBox.ax[tanIdx];
        float refHalfN = refBox.he[refAxisIdx];
        float refHalfT = refBox.he[tanIdx];
        Vec2 faceCenter = refBox.c + refN * refHalfN;

        // Choose incident box face most anti-parallel to refN
        float d0 = dot(incBox.ax[0], refN);
        float d1 = dot(incBox.ax[1], refN);
        int incAxisIdx = (std::fabs(d0) > std::fabs(d1)) ? 0 : 1;
        float incSign = (dot(incBox.ax[incAxisIdx], refN) > 0.0f) ? -1.0f : 1.0f;
        int incTanIdx = 1 - incAxisIdx;

        Vec2 incCenter = incBox.c + incBox.ax[incAxisIdx] * (incSign * incBox.he[incAxisIdx]);
        Vec2 incEdge = incBox.ax[incTanIdx] * incBox.he[incTanIdx];
        Vec2 p0 = incCenter - incEdge;
        Vec2 p1 = incCenter + incEdge;

        // Clip segment [p0, p1] against reference face tangent slab [-refHalfT, +refHalfT]
        auto clipPlane = [&](Vec2& a, Vec2& b, const Vec2& nPlane, float maxProj) -> bool {
            float da = dot(a - faceCenter, nPlane) - maxProj;
            float db = dot(b - faceCenter, nPlane) - maxProj;
            if (da > 0.0f && db > 0.0f) return false;
            if (da > 0.0f) {
                float t = da / std::max(da - db, 1e-6f);
                a = lerp(a, b, t);
            } else if (db > 0.0f) {
                float t = da / std::max(da - db, 1e-6f);
                b = lerp(a, b, t);
            }
            return true;
        };

        if (!clipPlane(p0, p1,  refT, refHalfT) || !clipPlane(p0, p1, -refT, refHalfT)) {
            return (p0 + p1) * 0.5f;
        }
        // Keep points that actually penetrate behind or near the reference face
        float n0 = dot(p0 - faceCenter, refN);
        float n1 = dot(p1 - faceCenter, refN);
        if (n0 <= 0.05f && n1 <= 0.05f) return (p0 + p1) * 0.5f;
        return (n0 < n1) ? p0 : p1;
    };

    if (bestOwner == 0) {
        int refAxisIdx = (std::fabs(dot(a.ax[0], bestAxis)) > std::fabs(dot(a.ax[1], bestAxis))) ? 0 : 1;
        float refSign = (dot(a.ax[refAxisIdx], bestAxis) >= 0.0f) ? -1.0f : 1.0f;
        outContactXZ = clipFaceMidpoint(a, refAxisIdx, refSign, b);
    } else {
        int refAxisIdx = (std::fabs(dot(b.ax[0], bestAxis)) > std::fabs(dot(b.ax[1], bestAxis))) ? 0 : 1;
        float refSign = (dot(b.ax[refAxisIdx], bestAxis) >= 0.0f) ? 1.0f : -1.0f;
        outContactXZ = clipFaceMidpoint(b, refAxisIdx, refSign, a);
    }
    return true;
}

} // namespace

int VehiclePhysics::solveVehicleCollisions(std::vector<VehiclePhysics*>& cars,
                                           const Track& track,
                                           float dt,
                                           std::vector<CarContactRecord>* outContacts)
{
    const int nCars = static_cast<int>(cars.size());
    if (nCars < 2) return 0;

    std::vector<bool> touched(static_cast<size_t>(nCars), false);
    int contactPairs = 0;

    // 2 solver passes stabilize 3- and 4-car pileups cleanly
    for (int iter = 0; iter < 2; ++iter) {
        for (int i = 0; i < nCars; ++i) {
            VehiclePhysics* carA = cars[static_cast<size_t>(i)];
            if (!carA) continue;
            for (int j = i + 1; j < nCars; ++j) {
                VehiclePhysics* carB = cars[static_cast<size_t>(j)];
                if (!carB) continue;

                // Broadphase sphere + height check
                float maxRad = 0.55f * (carA->params_.length + carB->params_.length) + 0.8f;
                Vec3 diff = carA->pos_ - carB->pos_;
                if (diff.x * diff.x + diff.z * diff.z > maxRad * maxRad) continue;
                if (std::fabs(diff.y) > 1.45f) continue;

                Vec2 n2D{0.0f, 0.0f};
                float pen = 0.0f;
                Vec2 contactXZ{0.0f, 0.0f};

                // Test current pose; if high relative closing speed, also check mid-step pose against tunneling
                Obb2D obbA = makeCarObb2D(*carA, carA->pos_, carA->orient_);
                Obb2D obbB = makeCarObb2D(*carB, carB->pos_, carB->orient_);
                bool hit = testObbSat2D(obbA, obbB, n2D, pen, contactXZ);
                if (!hit && iter == 0) {
                    Vec3 relV = carA->linVel_ - carB->linVel_;
                    if (lengthSq(relV) > 400.0f) { // > 20 m/s closing speed
                        Obb2D midA = makeCarObb2D(*carA, (carA->prevPos_ + carA->pos_) * 0.5f,
                                                  slerp(carA->prevOrient_, carA->orient_, 0.5f));
                        Obb2D midB = makeCarObb2D(*carB, (carB->prevPos_ + carB->pos_) * 0.5f,
                                                  slerp(carB->prevOrient_, carB->orient_, 0.5f));
                        hit = testObbSat2D(midA, midB, n2D, pen, contactXZ);
                    }
                }
                if (!hit) continue;

                Vec3 n(n2D.x, 0.0f, n2D.y);
                float contactY = 0.5f * (carA->pos_.y + carB->pos_.y) + 0.08f;
                Vec3 cp(contactXZ.x, contactY, contactXZ.y);

                Vec3 rA = cp - carA->pos_;
                Vec3 rB = cp - carB->pos_;
                rA.y *= 0.20f;
                rB.y *= 0.20f;

                Vec3 vA = carA->linVel_ + cross(carA->angVel_, rA);
                Vec3 vB = carB->linVel_ + cross(carB->angVel_, rB);
                Vec3 vRel = vA - vB;
                float vn = dot(vRel, n);

                float invMA = 1.0f / carA->params_.mass;
                float invMB = 1.0f / carB->params_.mass;

                if (vn < 0.0f) {
                    Vec3 rAxN = cross(rA, n);
                    Vec3 rBxN = cross(rB, n);
                    float angA = dot(cross(carA->invInertiaWorld(rAxN), rA), n);
                    float angB = dot(cross(carB->invInertiaWorld(rBxN), rB), n);
                    float invMassEff = invMA + invMB + angA + angB;

                    float e = (vn < -1.2f)
                        ? 0.5f * (carA->params_.carCollisionRestitution + carB->params_.carCollisionRestitution)
                        : 0.0f;
                    float jn = -(1.0f + e) * vn / std::max(invMassEff, 1e-6f);
                    jn = std::max(0.0f, jn);

                    Vec3 impN = n * jn;
                    carA->linVel_ += impN * invMA;
                    carA->angVel_ += carA->invInertiaWorld(cross(rA, impN));
                    carB->linVel_ -= impN * invMB;
                    carB->angVel_ -= carB->invInertiaWorld(cross(rB, impN));

                    // Tangential paint-rub Coulomb friction
                    Vec3 vRelAfter = (carA->linVel_ + cross(carA->angVel_, rA))
                                   - (carB->linVel_ + cross(carB->angVel_, rB));
                    Vec3 vTang = vRelAfter - n * dot(vRelAfter, n);
                    float vtLen = length(vTang);
                    if (vtLen > 0.05f) {
                        Vec3 tDir = vTang / vtLen;
                        Vec3 rAxT = cross(rA, tDir);
                        Vec3 rBxT = cross(rB, tDir);
                        float angAT = dot(cross(carA->invInertiaWorld(rAxT), rA), tDir);
                        float angBT = dot(cross(carB->invInertiaWorld(rBxT), rB), tDir);
                        float invMassT = invMA + invMB + angAT + angBT;
                        float jt = -vtLen / std::max(invMassT, 1e-6f);
                        float muC = 0.5f * (carA->params_.carCollisionFriction + carB->params_.carCollisionFriction);
                        jt = clampf(jt, -muC * jn, muC * jn);

                        Vec3 impT = tDir * jt;
                        carA->linVel_ += impT * invMA;
                        carA->angVel_ += carA->invInertiaWorld(cross(rA, impT));
                        carB->linVel_ -= impT * invMB;
                        carB->angVel_ -= carB->invInertiaWorld(cross(rB, impT));
                    }

                    if (iter == 0) {
                        float impactSpd = -vn;
                        if (!carA->lastCollision_.occurred || impactSpd > carA->lastCollision_.impactSpeed) {
                            carA->lastCollision_ = {true, true, j, cp, n, vTang, impactSpd, true};
                        }
                        if (!carB->lastCollision_.occurred || impactSpd > carB->lastCollision_.impactSpeed) {
                            carB->lastCollision_ = {true, true, i, cp, -n, -vTang, impactSpd, true};
                        }
                        if (outContacts) {
                            outContacts->push_back({i, j, cp, n, impactSpd, pen});
                        }
                    }
                }

                // Pure positional separation (slop + damped factor so overlapping cars separate cleanly without bounce)
                const float slop = 0.008f;
                const float percent = 0.78f;
                float corrMag = std::max(0.0f, pen - slop) * percent / (invMA + invMB);
                Vec3 corr = n * corrMag;
                carA->pos_ += corr * invMA;
                carB->pos_ -= corr * invMB;

                // Keep angular velocities physically bounded under extreme multi-car pileups
                auto clampAng = [](Vec3& w) {
                    w.x = clampf(w.x, -4.0f, 4.0f);
                    w.y = clampf(w.y, -6.5f, 6.5f);
                    w.z = clampf(w.z, -4.0f, 4.0f);
                };
                clampAng(carA->angVel_);
                clampAng(carB->angVel_);

                touched[static_cast<size_t>(i)] = true;
                touched[static_cast<size_t>(j)] = true;
                if (iter == 0) ++contactPairs;
            }
        }
    }

    // Re-enforce track barriers on any car pushed by car-to-car separation
    for (int i = 0; i < nCars; ++i) {
        if (touched[static_cast<size_t>(i)] && cars[static_cast<size_t>(i)]) {
            cars[static_cast<size_t>(i)]->enforceBarriers(track, dt);
        }
    }

    return contactPairs;
}

float VehiclePhysics::maxWheelWaterDepthMm() const {
    float m = 0.0f;
    for (const auto& w : wheels_) m = std::max(m, w.waterDepthMm);
    return m;
}

VehicleRenderPose VehiclePhysics::interpolatedPose(float alpha) const {
    float t = saturate(alpha);
    VehicleRenderPose out;
    out.position = lerp(prevPos_, pos_, t);
    out.orientation = slerp(prevOrient_, orient_, t);
    for (int i = 0; i < 4; ++i) {
        out.wheelWorldPos[static_cast<size_t>(i)] = lerp(prevWheelWorldPos_[static_cast<size_t>(i)], wheels_[static_cast<size_t>(i)].hubWorldPos, t);
        out.wheelSteerAngle[static_cast<size_t>(i)] = lerpf(prevWheelSteer_[static_cast<size_t>(i)], wheels_[static_cast<size_t>(i)].steerAngle, t);
        float dSpin = wheels_[static_cast<size_t>(i)].spinAngle - prevWheelSpin_[static_cast<size_t>(i)];
        if (dSpin > PI) dSpin -= TWO_PI;
        if (dSpin < -PI) dSpin += TWO_PI;
        out.wheelSpinAngle[static_cast<size_t>(i)] = prevWheelSpin_[static_cast<size_t>(i)] + dSpin * t;
        out.wheelCompression[static_cast<size_t>(i)] = lerpf(prevWheelComp_[static_cast<size_t>(i)], wheels_[static_cast<size_t>(i)].compression, t);
    }
    out.steeringWheelAngle = -steerNormalized_ * 2.1f;
    out.brakeLightsOn = brakeLightsOn_;
    out.reverseLightsOn = (gear_ == 0);
    return out;
}

bool VehiclePhysics::hasNaN() const {
    if (!isFiniteV3(pos_) || !isFiniteQ(orient_) || !isFiniteV3(linVel_) || !isFiniteV3(angVel_)) return true;
    if (!isFiniteF(engineRpm_)) return true;
    for (const auto& w : wheels_) {
        if (!isFiniteF(w.suspLength) || !isFiniteF(w.normalLoad) || !isFiniteF(w.angularVel) ||
            !isFiniteF(w.waterDepthMm) || !isFiniteF(w.tireWetness)) return true;
    }
    return false;
}

} // namespace sc
