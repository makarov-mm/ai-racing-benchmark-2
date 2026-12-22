#include "core/VehiclePhysics.h"
#include <cmath>
#include <algorithm>
#include <vector>

namespace cv {

VehiclePhysics::VehiclePhysics(const VehicleConfig& cfg)
    : cfg_(cfg)
{
    reset(Vec3(0.0f, 0.56f, 0.0f), Quat::identity());
}

void VehiclePhysics::reset(const Vec3& worldPos, const Quat& worldRot) {
    curr_ = VehicleState{};
    curr_.position  = worldPos;
    curr_.rotation  = worldRot.normalized();
    curr_.engineRpm = cfg_.idleRpm;
    curr_.gear      = 2; // 1st gear ready

    const float wx[4] = {-cfg_.frontTrackM * 0.5f, cfg_.frontTrackM * 0.5f,
                         -cfg_.rearTrackM  * 0.5f, cfg_.rearTrackM  * 0.5f};
    const float wz[4] = { cfg_.frontAxleZ, cfg_.frontAxleZ,
                          cfg_.rearAxleZ,  cfg_.rearAxleZ };
    for (int i = 0; i < 4; ++i) {
        curr_.wheels[i].compressionM     = 0.085f;
        curr_.wheels[i].prevCompressionM = 0.085f;
        curr_.wheels[i].tireWetness      = 0.0f;
        curr_.wheels[i].waterDepthMm     = 0.0f;
        curr_.wheels[i].worldWheelCenter = worldPos + curr_.rotation.rotate(Vec3(wx[i], -0.145f, wz[i]));
    }
    prev_ = curr_;
}

void VehiclePhysics::settleOnTrack(const Track* track, int steps) {
    if (!track) return;
    const Vec3 anchorPos = curr_.position;
    const Vec3 anchorFwd = curr_.forwardDir();
    const Vec3 anchorUp  = curr_.upDir();
    VehicleControls holdInput{};
    holdInput.keyS = true;

    for (int s = 0; s < steps; ++s) {
        step(VehicleConfig::kFixedDt, holdInput, track, false, nullptr);
        // Constrain horizontal drift while allowing vertical heave, pitch, and roll to settle naturally
        Vec3 delta = curr_.position - anchorPos;
        Vec3 vertOnly = anchorUp * dot(delta, anchorUp);
        curr_.position = anchorPos + vertOnly;
        curr_.linearVel = anchorUp * dot(curr_.linearVel, anchorUp) * 0.85f;
        // Preserve grid heading yaw
        Vec3 curFwd = curr_.forwardDir();
        Vec3 curUp  = curr_.upDir();
        Vec3 lockedFwd = (anchorFwd - curUp * dot(anchorFwd, curUp)).normalized(curFwd);
        Vec3 lockedRgt = cross(lockedFwd, curUp).normalized(curr_.rightDir());
        curr_.rotation = Quat::fromBasis(lockedRgt, curUp, -lockedFwd).normalized();
        curr_.angularVel *= 0.80f;
    }

    curr_.linearVel         = Vec3(0.0f, 0.0f, 0.0f);
    curr_.angularVel        = Vec3(0.0f, 0.0f, 0.0f);
    curr_.gear              = 2;
    curr_.reverseHoldTimerS = 0.0f;
    curr_.reverseLightsOn   = false;
    curr_.throttleAmount    = 0.0f;
    curr_.brakeAmount       = 1.0f;
    curr_.engineRpm         = cfg_.idleRpm;
    for (int i = 0; i < 4; ++i) {
        curr_.wheels[i].angularVelRadS   = 0.0f;
        curr_.wheels[i].spinAngleRad     = 0.0f;
        curr_.wheels[i].slipRatio        = 0.0f;
        curr_.wheels[i].slipAngleRad     = 0.0f;
        curr_.wheels[i].combinedSlip     = 0.0f;
        curr_.wheels[i].prevCompressionM = curr_.wheels[i].compressionM;
    }
    syncVisualWheelCenters();
    prev_ = curr_;
}

void VehiclePhysics::syncVisualWheelCenters() {
    const float mountX[4] = {-cfg_.frontTrackM * 0.5f, cfg_.frontTrackM * 0.5f,
                             -cfg_.rearTrackM  * 0.5f, cfg_.rearTrackM  * 0.5f};
    const float mountZ[4] = { cfg_.frontAxleZ, cfg_.frontAxleZ,
                              cfg_.rearAxleZ,  cfg_.rearAxleZ };
    const Vec3 finalUp = curr_.upDir();
    for (int i = 0; i < 4; ++i) {
        Vec3 mnt = curr_.position + curr_.rotation.rotate(Vec3(mountX[i], cfg_.strutMountY, mountZ[i]));
        float len = curr_.wheels[i].inContact
            ? clampf(cfg_.suspRestLengthM - curr_.wheels[i].compressionM,
                     cfg_.suspRestLengthM - cfg_.suspMaxCompM,
                     cfg_.suspRestLengthM + cfg_.suspMaxDroopM)
            : (cfg_.suspRestLengthM + cfg_.suspMaxDroopM);
        curr_.wheels[i].worldWheelCenter = mnt - finalUp * len;
    }
}

float VehiclePhysics::magicFormula(float slip, float B, float C, float E) {
    float bx = B * slip;
    return std::sin(C * std::atan(bx - E * (bx - std::atan(bx))));
}

void VehiclePhysics::resolveControlsAndGearbox(float dt, const VehicleControls& input) {
    const float fwdSpeed = curr_.forwardSpeedMps();

    // 1. Steering with progressive build-up, speed-sensitive peak-grip curve, and caster self-alignment
    float rawSteerTarget = input.analogMode
        ? clampf(input.steerInput, -1.0f, 1.0f)
        : ((input.keyD ? 1.0f : 0.0f) - (input.keyA ? 1.0f : 0.0f));
    float spdRatio = std::fabs(fwdSpeed) / cfg_.steerSpeedRefMps;
    float maxSteer = cfg_.maxSteerHighSpeedRad
                   + (cfg_.maxSteerLowSpeedRad - cfg_.maxSteerHighSpeedRad) / (1.0f + std::pow(spdRatio, 1.45f));
    float desiredSteer = rawSteerTarget * maxSteer;

    // Mechanical caster alignment toward horizontal velocity vector during forward drift
    float casterAngle = 0.0f;
    bool  inDrift = false;
    Vec3 hVel(curr_.linearVel.x, 0.0f, curr_.linearVel.z);
    float hSpd = hVel.length();
    if (hSpd > 3.5f) {
        Vec3 vDir = hVel * (1.0f / hSpd);
        Vec3 cFwd = curr_.forwardDir();
        Vec3 cRight = curr_.rightDir();
        float fwdCos = dot(vDir, cFwd);
        if (fwdCos > -0.10f) {
            float driftSlipAngle = std::atan2(dot(vDir, cRight), std::max(0.05f, fwdCos));
            float leadSlip = driftSlipAngle + curr_.angularVel.y * 0.18f;
            inDrift = (std::fabs(driftSlipAngle) > 0.07f || std::fabs(leadSlip) > 0.09f);
            casterAngle = clampf(leadSlip * cfg_.casterSelfAlignGain,
                                 -cfg_.maxSteerLowSpeedRad * 0.96f,
                                  cfg_.maxSteerLowSpeedRad * 0.96f);
            if (!input.analogMode && std::fabs(rawSteerTarget) < 0.05f) {
                desiredSteer = casterAngle;
            } else if (signf(rawSteerTarget) == signf(driftSlipAngle) && std::fabs(rawSteerTarget) > 0.05f) {
                float catchLimit = std::max(maxSteer, std::min(cfg_.maxSteerLowSpeedRad, std::fabs(driftSlipAngle) * 1.25f));
                desiredSteer = clampf(rawSteerTarget * catchLimit, -catchLimit, catchLimit);
            }
        }
    }

    float deltaSteer = desiredSteer - curr_.steerAngleRad;
    bool movingTowardCaster = inDrift && (std::fabs(desiredSteer - casterAngle) < std::fabs(curr_.steerAngleRad - casterAngle) + 0.05f);
    float maxRate = movingTowardCaster
                  ? cfg_.steerCounterRadPerSec
                  : ((std::fabs(rawSteerTarget) > 0.01f && (signf(desiredSteer) == signf(curr_.steerAngleRad) || std::fabs(curr_.steerAngleRad) < 0.02f))
                     ? cfg_.steerRateRadPerSec
                     : cfg_.steerReturnRadPerSec);
    curr_.steerAngleRad += clampf(deltaSteer, -maxRate * dt, maxRate * dt);
    curr_.steerAngleRad = clampf(curr_.steerAngleRad, -cfg_.maxSteerLowSpeedRad, cfg_.maxSteerLowSpeedRad);

    curr_.wheels[0].steerAngleRad = curr_.steerAngleRad;
    curr_.wheels[1].steerAngleRad = curr_.steerAngleRad;
    curr_.wheels[2].steerAngleRad = 0.0f;
    curr_.wheels[3].steerAngleRad = 0.0f;

    // 2. Throttle, Brake & Reverse State Machine
    float throttle = 0.0f;
    float brake    = 0.0f;

    if (input.analogMode) {
        float reqT = saturate(input.throttleInput);
        float reqB = saturate(input.brakeInput);
        if (input.wantReverse) {
            if (fwdSpeed > 0.40f) {
                brake = 1.0f;
                curr_.reverseHoldTimerS = 0.0f;
            } else {
                curr_.reverseHoldTimerS += dt;
                if (curr_.gear == 0 || curr_.reverseHoldTimerS >= 0.28f) {
                    curr_.gear = 0;
                    throttle   = std::max(reqT, 0.55f);
                    brake      = 0.0f;
                } else {
                    brake = 1.0f;
                }
            }
        } else {
            curr_.reverseHoldTimerS = 0.0f;
            if (curr_.gear == 0) {
                if (fwdSpeed < -0.35f) {
                    brake = 1.0f;
                } else {
                    curr_.gear = 2;
                    throttle   = reqT;
                    brake      = reqB;
                }
            } else {
                if (fwdSpeed < -0.45f && reqT > 0.05f) {
                    brake = std::max(reqB, reqT);
                } else {
                    if (curr_.gear < 2) curr_.gear = 2;
                    throttle = reqT;
                    brake    = reqB;
                }
            }
        }
    } else if (curr_.gear == 0) {
        if (input.keyW) {
            if (fwdSpeed < -0.35f) {
                brake = 1.0f;
            } else {
                curr_.gear = 2;
                curr_.reverseHoldTimerS = 0.0f;
                throttle = 1.0f;
            }
        } else if (input.keyS) {
            throttle = 1.0f;
        }
    } else {
        if (input.keyW && !input.keyS) {
            curr_.reverseHoldTimerS = 0.0f;
            if (fwdSpeed < -0.45f) {
                brake = 1.0f;
            } else {
                if (curr_.gear < 2) curr_.gear = 2;
                throttle = 1.0f;
            }
        } else if (input.keyS) {
            if (fwdSpeed > 0.40f) {
                brake = 1.0f;
                curr_.reverseHoldTimerS = 0.0f;
            } else {
                brake = 1.0f;
                curr_.reverseHoldTimerS += dt;
                if (curr_.reverseHoldTimerS >= 0.28f) {
                    curr_.gear = 0;
                    brake = 0.0f;
                    throttle = 1.0f;
                }
            }
        } else {
            curr_.reverseHoldTimerS = 0.0f;
        }
    }

    curr_.throttleAmount  = throttle;
    curr_.brakeAmount     = brake;
    curr_.handbrakeAmount = input.keyHandbrake ? 1.0f : 0.0f;
    curr_.reverseLightsOn = (curr_.gear == 0);

    // 3. Automatic 6-Speed Transmission Shift Logic
    if (curr_.shiftTimerS > 0.0f) {
        curr_.shiftTimerS = std::max(0.0f, curr_.shiftTimerS - dt);
    }
    if (curr_.shiftCooldownS > 0.0f) {
        curr_.shiftCooldownS = std::max(0.0f, curr_.shiftCooldownS - dt);
    }

    if (curr_.gear >= 2 && curr_.shiftCooldownS <= 0.0f) {
        float ratio = cfg_.gearRatios[curr_.gear] * cfg_.finalDriveRatio;
        float roadWheelOmega = std::max(0.0f, fwdSpeed) / cfg_.wheelRadiusM;
        float roadRefRpm = (roadWheelOmega * ratio * 60.0f) / kTwoPi;

        bool rearGrounded = curr_.wheels[2].inContact && curr_.wheels[3].inContact;
        float avgRearSlip = 0.5f * (std::fabs(curr_.wheels[2].slipRatio) + std::fabs(curr_.wheels[3].slipRatio));

        if (curr_.gear < 7 && roadRefRpm > cfg_.upshiftRpm && rearGrounded && avgRearSlip < 0.26f && throttle > 0.3f) {
            curr_.gear += 1;
            curr_.shiftTimerS    = cfg_.shiftCutDurationS;
            curr_.shiftCooldownS = 0.30f;
        } else if (curr_.gear > 2 && roadRefRpm < cfg_.downshiftRpm) {
            float lowerRatio = cfg_.gearRatios[curr_.gear - 1] * cfg_.finalDriveRatio;
            float lowerRpm = (roadWheelOmega * lowerRatio * 60.0f) / kTwoPi;
            if (lowerRpm < cfg_.redlineRpm * 0.93f) {
                curr_.gear -= 1;
                curr_.shiftCooldownS = 0.24f;
            }
        }
    }
}

void VehiclePhysics::step(
    float dt, const VehicleControls& input, const Track* track,
    bool lockedBeforeGo, const CustomSurfaceFn* customSurface)
{
    prev_ = curr_;
    curr_.lastCollision = WallCollisionEvent{};

    if (dt <= 0.0f) return;

    // During 3-2-1 countdown, hold every car strictly stationary on the starting grid
    if (lockedBeforeGo) {
        curr_.linearVel  = Vec3(0.0f, 0.0f, 0.0f);
        curr_.angularVel = Vec3(0.0f, 0.0f, 0.0f);
        float rawSteer = input.analogMode
            ? clampf(input.steerInput, -1.0f, 1.0f)
            : ((input.keyD ? 1.0f : 0.0f) - (input.keyA ? 1.0f : 0.0f));
        float steerTarget = rawSteer * cfg_.maxSteerLowSpeedRad;
        curr_.steerAngleRad = lerpf(curr_.steerAngleRad, steerTarget, saturate(dt * 8.0f));
        curr_.wheels[0].steerAngleRad = curr_.steerAngleRad;
        curr_.wheels[1].steerAngleRad = curr_.steerAngleRad;
        bool revving = input.analogMode ? (input.throttleInput > 0.2f) : input.keyW;
        float revTarget = revving ? 3400.0f : cfg_.idleRpm;
        curr_.engineRpm = lerpf(curr_.engineRpm, revTarget, saturate(dt * 9.0f));
        curr_.brakeAmount = 1.0f;
        curr_.throttleAmount = 0.0f;
        for (int i = 0; i < 4; ++i) {
            curr_.wheels[i].angularVelRadS = 0.0f;
            curr_.wheels[i].slipRatio      = 0.0f;
            curr_.wheels[i].slipAngleRad   = 0.0f;
            curr_.wheels[i].combinedSlip   = 0.0f;
        }
        syncVisualWheelCenters();
        return;
    }

    resolveControlsAndGearbox(dt, input);

    const Vec3 bodyRight = curr_.rightDir();
    const Vec3 bodyUp    = curr_.upDir();
    const Vec3 bodyFwd   = curr_.forwardDir();
    const Mat3 rotMat    = curr_.rotation.toMat3();

    const Mat3 invInertiaBody = Mat3::diagonal(
        1.0f / cfg_.inertiaPitchXX,
        1.0f / cfg_.inertiaYawYY,
        1.0f / cfg_.inertiaRollZZ
    );
    const Mat3 invInertiaWorld = rotMat * invInertiaBody * rotMat.transposed();

    constexpr float kGravity = 9.81f;
    constexpr float kAirRho  = 1.225f;
    Vec3 totalForce(0.0f, -cfg_.massKg * kGravity, 0.0f);
    Vec3 totalTorque(0.0f, 0.0f, 0.0f);

    float speed = curr_.linearVel.length();
    if (speed > 0.01f) {
        Vec3 dragForce = -curr_.linearVel * (0.5f * kAirRho * cfg_.aeroDragCdA * speed);
        totalForce += dragForce;

        float fwdSpd = std::max(0.0f, dot(curr_.linearVel, bodyFwd));
        Vec3 downforce = -bodyUp * (0.5f * kAirRho * cfg_.aeroDownforceClA * fwdSpd * fwdSpd);
        totalForce += downforce;
    }

    // ------------------------------------------------------------------------
    // 1. Suspension Raycast, Shared Water-Depth Sampling & Normal Load
    // ------------------------------------------------------------------------
    const float mountX[4] = {-cfg_.frontTrackM * 0.5f, cfg_.frontTrackM * 0.5f,
                             -cfg_.rearTrackM  * 0.5f, cfg_.rearTrackM  * 0.5f};
    const float mountZ[4] = { cfg_.frontAxleZ, cfg_.frontAxleZ,
                              cfg_.rearAxleZ,  cfg_.rearAxleZ };
    Vec3 mountWorld[4];
    float rawSuspForce[4] = {0.0f, 0.0f, 0.0f, 0.0f};

    const float kRayBackoff = 0.30f;
    const float maxCastDist = kRayBackoff + cfg_.suspRestLengthM + cfg_.suspMaxDroopM + cfg_.wheelRadiusM;

    for (int i = 0; i < 4; ++i) {
        WheelState& w = curr_.wheels[i];
        w.prevCompressionM = w.compressionM;
        mountWorld[i] = curr_.position + curr_.rotation.rotate(Vec3(mountX[i], cfg_.strutMountY, mountZ[i]));

        Vec3 rayOrig = mountWorld[i] + bodyUp * kRayBackoff;
        Vec3 rayDir  = -bodyUp;

        SurfaceHit hit{};
        bool found = false;
        if (customSurface && (*customSurface)) {
            found = (*customSurface)(rayOrig, rayDir, maxCastDist, hit);
        } else if (track) {
            found = track->raycastSurface(rayOrig, rayDir, maxCastDist, hit);
        }

        if (found) {
            SurfaceProperties sp = getSurfaceProperties(hit.surface);
            float microBump = (sp.bumpAmplitudeM > 0.0f)
                ? (sp.bumpAmplitudeM * std::sin(hit.trackS * sp.bumpSpatialFreq + static_cast<float>(i) * 1.3f))
                : 0.0f;

            float distFromMount = (hit.distance - kRayBackoff) - microBump;
            float curSuspLen = distFromMount - cfg_.wheelRadiusM;

            if (curSuspLen < cfg_.suspRestLengthM) {
                w.inContact     = true;
                w.surface       = hit.surface;
                w.wetness       = hit.wetness;
                w.waterDepthMm  = std::max(0.0f, hit.waterDepthMm);
                w.contactPoint  = hit.point;
                w.contactNormal = hit.normal;
                w.compressionM  = clampf(cfg_.suspRestLengthM - curSuspLen, 0.0f, cfg_.suspMaxCompM + 0.06f);

                // Persistent tire tread wetness: saturates rapidly in standing water or damp patches,
                // dries gradually with distance and time when returning to dry pavement!
                float targetMoisture = std::max(saturate(w.waterDepthMm / 1.8f), w.wetness * 0.80f);
                if (targetMoisture > w.tireWetness) {
                    w.tireWetness = std::min(1.0f, w.tireWetness + cfg_.tireWetRatePerSec * dt * (0.4f + targetMoisture));
                } else {
                    float wheelRollSpd = std::fabs(w.angularVelRadS) * cfg_.wheelRadiusM;
                    float dryRate = cfg_.tireDryBasePerSec + cfg_.tireDryPerMeter * wheelRollSpd;
                    w.tireWetness = std::max(targetMoisture, w.tireWetness - dryRate * dt);
                }

                float kSpring = (i < 2) ? cfg_.springFrontNPerM : cfg_.springRearNPerM;
                float fSpring = kSpring * w.compressionM;
                if (w.compressionM > cfg_.suspMaxCompM) {
                    fSpring += kSpring * 3.5f * (w.compressionM - cfg_.suspMaxCompM);
                }

                Vec3 rMount = mountWorld[i] - curr_.position;
                Vec3 vMount = curr_.linearVel + cross(curr_.angularVel, rMount);
                float compSpeed = -dot(vMount, hit.normal);
                float cDamp = (compSpeed >= 0.0f) ? cfg_.damperBumpNsPerM : cfg_.damperReboundNsPerM;
                float fDamp = cDamp * compSpeed;

                rawSuspForce[i] = fSpring + fDamp;
                float visLen = clampf(curSuspLen, cfg_.suspRestLengthM - cfg_.suspMaxCompM, cfg_.suspRestLengthM + cfg_.suspMaxDroopM);
                w.worldWheelCenter = mountWorld[i] - bodyUp * visLen;
            } else {
                w.inContact        = false;
                w.surface          = SurfaceType::Airborne;
                w.wetness          = 0.0f;
                w.waterDepthMm     = 0.0f;
                w.tireWetness      = std::max(0.0f, w.tireWetness - 0.10f * dt);
                w.compressionM     = 0.0f;
                w.normalLoadN      = 0.0f;
                w.worldWheelCenter = mountWorld[i] - bodyUp * (cfg_.suspRestLengthM + cfg_.suspMaxDroopM);
            }
        } else {
            w.inContact        = false;
            w.surface          = SurfaceType::Airborne;
            w.wetness          = 0.0f;
            w.waterDepthMm     = 0.0f;
            w.tireWetness      = std::max(0.0f, w.tireWetness - 0.10f * dt);
            w.compressionM     = 0.0f;
            w.normalLoadN      = 0.0f;
            w.worldWheelCenter = mountWorld[i] - bodyUp * (cfg_.suspRestLengthM + cfg_.suspMaxDroopM);
        }
    }

    float arbF = cfg_.antiRollFrontNPerM * (curr_.wheels[0].compressionM - curr_.wheels[1].compressionM);
    float arbR = cfg_.antiRollRearNPerM  * (curr_.wheels[2].compressionM - curr_.wheels[3].compressionM);
    if (curr_.wheels[0].inContact && curr_.wheels[1].inContact) {
        rawSuspForce[0] += arbF;
        rawSuspForce[1] -= arbF;
    }
    if (curr_.wheels[2].inContact && curr_.wheels[3].inContact) {
        rawSuspForce[2] += arbR;
        rawSuspForce[3] -= arbR;
    }

    for (int i = 0; i < 4; ++i) {
        WheelState& w = curr_.wheels[i];
        if (!w.inContact) {
            w.normalLoadN = 0.0f;
            continue;
        }
        float cosTilt = std::max(0.25f, dot(w.contactNormal, bodyUp));
        w.normalLoadN = std::max(0.0f, rawSuspForce[i] * cosTilt);

        Vec3 fSusp = w.contactNormal * w.normalLoadN;
        Vec3 rSusp = mountWorld[i] - curr_.position;
        totalForce  += fSusp;
        totalTorque += cross(rSusp, fSusp);
    }

    // ------------------------------------------------------------------------
    // 2. Sub-Stepped Drivetrain, Wheel Rotation, Water Drag & Pacejka Tires
    // ------------------------------------------------------------------------
    constexpr int kWheelSubsteps = 4;
    const float subDt = dt / static_cast<float>(kWheelSubsteps);

    float accumWheelFx[4] = {0, 0, 0, 0};
    float accumWheelFy[4] = {0, 0, 0, 0};
    Vec3  wheelLongDir[4];
    Vec3  wheelLatDir[4];

    for (int i = 0; i < 4; ++i) {
        Quat qSteer = Quat::fromAxisAngle(bodyUp, -curr_.wheels[i].steerAngleRad);
        Vec3 rawFwd   = qSteer.rotate(bodyFwd);
        Vec3 rawRight = qSteer.rotate(bodyRight);
        if (curr_.wheels[i].inContact) {
            const Vec3& nrm = curr_.wheels[i].contactNormal;
            wheelLongDir[i] = (rawFwd - nrm * dot(rawFwd, nrm)).normalized(rawFwd);
            wheelLatDir[i]  = cross(wheelLongDir[i], nrm).normalized(rawRight);
        } else {
            wheelLongDir[i] = rawFwd;
            wheelLatDir[i]  = rawRight;
        }
    }

    float gearRatio = cfg_.gearRatios[curr_.gear] * cfg_.finalDriveRatio;
    float shiftScale = (curr_.shiftTimerS > 0.0f) ? 0.15f : 1.0f;

    for (int sub = 0; sub < kWheelSubsteps; ++sub) {
        float avgRearOmega = 0.5f * (curr_.wheels[2].angularVelRadS + curr_.wheels[3].angularVelRadS);
        float wheelDrivenRpm = std::fabs(avgRearOmega * gearRatio) * (60.0f / kTwoPi);

        float launchFreeRpm = cfg_.idleRpm + curr_.throttleAmount * (cfg_.clutchFullEngageRpm + 1350.0f - cfg_.idleRpm);
        float targetRpm = std::max(cfg_.idleRpm, std::max(wheelDrivenRpm, launchFreeRpm));
        if (curr_.handbrakeAmount > 0.5f && curr_.throttleAmount > 0.2f) {
            targetRpm = std::max(targetRpm, 4200.0f);
        }
        targetRpm = std::min(targetRpm, cfg_.limiterRpm + 80.0f);
        curr_.engineRpm = lerpf(curr_.engineRpm, targetRpm, saturate(subDt * 26.0f));

        float maxEngTorque = cfg_.evaluateEngineTorqueNm(curr_.engineRpm);
        float netEngTorque = curr_.throttleAmount * maxEngTorque * shiftScale
                           - (1.0f - curr_.throttleAmount) * cfg_.engineBrakingNm * saturate((curr_.engineRpm - cfg_.idleRpm) / 2500.0f);

        float totalAxleDriveTorque = 0.0f;
        if (std::fabs(gearRatio) > 0.01f && curr_.handbrakeAmount < 0.5f) {
            float rearSlipMag = 0.5f * (std::fabs(curr_.wheels[2].slipAngleRad) + std::fabs(curr_.wheels[3].slipAngleRad));
            float driftTorqueTrim = 1.0f - 0.58f * smoothstepf(0.22f, 0.52f, rearSlipMag);
            totalAxleDriveTorque = netEngTorque * gearRatio * cfg_.drivelineEfficiency * driftTorqueTrim;
        }

        float lsdDiff = clampf((curr_.wheels[2].angularVelRadS - curr_.wheels[3].angularVelRadS) * cfg_.lsdLockingGain, -700.0f, 700.0f);
        float driveTorque[4] = {
            0.0f,
            0.0f,
            0.5f * totalAxleDriveTorque - lsdDiff,
            0.5f * totalAxleDriveTorque + lsdDiff
        };

        for (int i = 0; i < 4; ++i) {
            WheelState& w = curr_.wheels[i];

            float wheelDriveT = driveTorque[i];
            if (i >= 2 && curr_.handbrakeAmount < 0.1f &&
                (std::fabs(curr_.steerAngleRad) > 0.035f || std::fabs(w.slipAngleRad) > 0.055f))
            {
                if (w.slipRatio > 0.09f) {
                    float tcScale = clampf(1.0f - (w.slipRatio - 0.09f) * 6.5f, 0.05f, 1.0f);
                    wheelDriveT *= tcScale;
                }
            }

            float serviceMax = (i < 2) ? cfg_.maxBrakeTorqueFrontNm : cfg_.maxBrakeTorqueRearNm;
            float absScale = 1.0f;
            if (w.inContact && curr_.brakeAmount > 0.1f && w.slipRatio < -0.16f && speed > 2.0f) {
                absScale = clampf(1.0f - (-w.slipRatio - 0.16f) * 2.8f, 0.25f, 1.0f);
            }
            float brakeTorqueMag = curr_.brakeAmount * serviceMax * absScale;
            if (i >= 2 && curr_.handbrakeAmount > 0.01f) {
                brakeTorqueMag = std::max(brakeTorqueMag, curr_.handbrakeAmount * cfg_.handbrakeTorqueRearNm);
            }
            float planarSpd = std::hypot(curr_.linearVel.x, curr_.linearVel.z);
            if (curr_.throttleAmount < 0.01f && planarSpd < 0.45f) {
                brakeTorqueMag = std::max(brakeTorqueMag, 900.0f);
            }

            if (!w.inContact || w.normalLoadN <= 1.0f) {
                w.angularVelRadS += (wheelDriveT / cfg_.wheelInertiaKgM2) * subDt;
                float maxBrakeDelta = (brakeTorqueMag / cfg_.wheelInertiaKgM2) * subDt;
                if (std::fabs(w.angularVelRadS) <= maxBrakeDelta) w.angularVelRadS = 0.0f;
                else w.angularVelRadS -= signf(w.angularVelRadS) * maxBrakeDelta;
                w.angularVelRadS = clampf(w.angularVelRadS, -320.0f, 320.0f);

                w.slipRatio       = 0.0f;
                w.slipAngleRad    = 0.0f;
                w.combinedSlip    = 0.0f;
                w.effectiveGripMu = 0.0f;
                continue;
            }

            // Contact patch velocity in wheel tangent frame
            Vec3 rContact = w.contactPoint - curr_.position;
            Vec3 vContact = curr_.linearVel + cross(curr_.angularVel, rContact);
            float vLong = dot(vContact, wheelLongDir[i]);
            float vLat  = dot(vContact, wheelLatDir[i]);
            float contactSpd = std::hypot(vLong, vLat);

            SurfaceProperties sp = getSurfaceProperties(w.surface);
            float mu = sp.frictionMu;
            float hydroStiffScale = 1.0f;

            // Continuous wet-asphalt, residual wet-tire & speed-dependent partial hydroplaning law:
            // (On pure dry asphalt with tireWetness == 0 and waterDepthMm == 0, mu == 1.05f bit-exactly!)
            if (w.surface == SurfaceType::DryAsphalt || w.surface == SurfaceType::WetAsphalt || w.surface == SurfaceType::Curb) {
                const float dryMu = sp.frictionMu;
                const float dampMu = (w.surface == SurfaceType::Curb) ? (cfg_.dampFilmGripMu * 0.92f) : cfg_.dampFilmGripMu;
                float filmFactor = saturate(std::max(w.wetness, w.tireWetness * 0.72f));
                mu = lerpf(dryMu, dampMu, filmFactor);

                if (w.waterDepthMm > 0.05f) {
                    // Standing water depth reduces base grip smoothly (0..12 mm -> 0.84..0.58)
                    float depthNorm = saturate(w.waterDepthMm / 10.0f);
                    float muStandingBase = lerpf(dampMu, 0.58f, depthNorm);
                    mu = std::min(mu, muStandingBase);

                    // Progressive partial hydroplaning wedge as speed and water depth both rise
                    float hydroSpeed = smoothstepf(cfg_.hydroplaneOnsetMps, cfg_.hydroplaneFullMps, contactSpd);
                    float hydroDepth = smoothstepf(1.0f, 9.0f, w.waterDepthMm);
                    float hydroFrac  = hydroSpeed * hydroDepth;
                    mu = lerpf(mu, cfg_.deepPoolMinGripMu, hydroFrac);
                    hydroStiffScale = 1.0f - 0.26f * hydroFrac;
                }
            }
            w.effectiveGripMu = mu;

            float loadFactor = std::max(0.76f, 1.0f - cfg_.tireLoadSensitivity * std::max(0.0f, w.normalLoadN - 3500.0f));
            float peakForceMax = mu * loadFactor * w.normalLoadN;

            float vDenomLong = std::max(std::fabs(vLong), 1.6f);
            float vDenomLat  = std::max(std::fabs(vLong), 1.5f);

            float wheelRimSpeed = w.angularVelRadS * cfg_.wheelRadiusM;
            float kappa = clampf((wheelRimSpeed - vLong) / vDenomLong, -2.5f, 2.5f);
            float alpha = std::atan2(-vLat, vDenomLat) * saturate(contactSpd / 0.55f);

            float latB = ((i < 2) ? cfg_.tireLatBFront : cfg_.tireLatBRear) * sp.lateralStiffScale * hydroStiffScale;

            float kappaPeak = 0.115f;
            float alphaPeak = 0.150f;
            float sx = kappa / kappaPeak;
            float sy = alpha / alphaPeak;
            float sComb = std::hypot(sx, sy);

            float fx = 0.0f;
            float fy = 0.0f;
            if (sComb > 1e-4f) {
                float eqKappa = sComb * kappaPeak;
                float eqAlpha = sComb * alphaPeak;
                float fxEnv = std::fabs(magicFormula(eqKappa, cfg_.tireLongB, cfg_.tireLongC, cfg_.tireLongE));
                float fyEnv = std::fabs(magicFormula(eqAlpha, latB,           cfg_.tireLatC,  cfg_.tireLatE));
                float rearLatBias = (i >= 2) ? cfg_.rearLateralGripBias : 1.0f;
                fx = (sx / sComb) * fxEnv * peakForceMax;
                fy = (sy / sComb) * fyEnv * peakForceMax * rearLatBias;
            }

            // Rolling resistance + standing-water displacement hydrodynamic drag
            float fRoll = -sp.rollingResistance * w.normalLoadN * clampf(vLong / 0.6f, -1.0f, 1.0f);
            float fWaterDragLong = 0.0f;
            float fWaterDragLat  = 0.0f;
            if (w.waterDepthMm > 0.05f) {
                float depthMeters = w.waterDepthMm * 0.001f;
                float dragCoeff   = cfg_.waterDisplacementDrag * depthMeters;
                fWaterDragLong = -dragCoeff * vLong * (2.6f + std::fabs(vLong));
                fWaterDragLat  = -dragCoeff * vLat  * (2.0f + std::fabs(vLat)) * 0.65f;
            }

            float totalFx = fx + fRoll + fWaterDragLong;
            float totalFy = fy + fWaterDragLat;

            float roadReactionTorque = -fx * cfg_.wheelRadiusM;
            w.angularVelRadS += ((wheelDriveT + roadReactionTorque) / cfg_.wheelInertiaKgM2) * subDt;

            float maxBrakeDelta = (brakeTorqueMag / cfg_.wheelInertiaKgM2) * subDt;
            if (std::fabs(w.angularVelRadS) <= maxBrakeDelta) {
                w.angularVelRadS = 0.0f;
            } else {
                w.angularVelRadS -= signf(w.angularVelRadS) * maxBrakeDelta;
            }
            w.angularVelRadS = clampf(w.angularVelRadS, -300.0f, 300.0f);

            w.slipRatio    = kappa;
            w.slipAngleRad = alpha;
            float speedGate = smoothstepf(1.2f, 4.5f, std::max(contactSpd, std::fabs(wheelRimSpeed)));
            w.combinedSlip = speedGate * std::hypot(std::max(0.0f, std::fabs(kappa) - 0.10f) * 2.2f,
                                                    std::max(0.0f, std::fabs(alpha) - 0.09f) * 3.4f);

            accumWheelFx[i] += totalFx * (1.0f / static_cast<float>(kWheelSubsteps));
            accumWheelFy[i] += totalFy * (1.0f / static_cast<float>(kWheelSubsteps));
        }
    }

    int groundedCount = 0;
    for (int i = 0; i < 4; ++i) {
        WheelState& w = curr_.wheels[i];
        w.spinAngleRad = wrapPeriodic(w.spinAngleRad + w.angularVelRadS * dt, kTwoPi);
        w.longForceN   = accumWheelFx[i];
        w.latForceN    = accumWheelFy[i];
        if (!w.inContact) continue;
        ++groundedCount;

        Vec3 fTire = wheelLongDir[i] * w.longForceN + wheelLatDir[i] * w.latForceN;
        Vec3 appPt = w.contactPoint + w.contactNormal * cfg_.forceAppHeightOffset;
        Vec3 rTire = appPt - curr_.position;
        totalForce  += fTire;
        totalTorque += cross(rTire, fTire);
    }

    // Static resting friction hold on slopes when parked
    Vec3 avgGroundNormal(0.0f, 0.0f, 0.0f);
    float sumNormalLoad = 0.0f;
    for (int i = 0; i < 4; ++i) {
        if (curr_.wheels[i].inContact) {
            avgGroundNormal += curr_.wheels[i].contactNormal;
            sumNormalLoad   += curr_.wheels[i].normalLoadN;
        }
    }
    avgGroundNormal = avgGroundNormal.normalized(Vec3(0.0f, 1.0f, 0.0f));
    Vec3 vTangentialCheck = curr_.linearVel - avgGroundNormal * dot(curr_.linearVel, avgGroundNormal);

    if (groundedCount >= 3 && curr_.throttleAmount < 0.01f && vTangentialCheck.length() < 0.55f) {
        Vec3 fTangential = totalForce - avgGroundNormal * dot(totalForce, avgGroundNormal);
        Vec3 neededHoldForce = -fTangential - vTangentialCheck * (cfg_.massKg / dt) * 0.75f;
        float maxStaticHold = 0.78f * sumNormalLoad;
        if (neededHoldForce.length() <= maxStaticHold) {
            totalForce += neededHoldForce;
            totalTorque -= curr_.angularVel * 2200.0f;
        }
    }

    totalTorque -= curr_.angularVel * 85.0f;

    // ------------------------------------------------------------------------
    // 3. Symplectic Rigid-Body Integration
    // ------------------------------------------------------------------------
    Vec3 prevPos = curr_.position;
    Vec3 linearAcc = totalForce * (1.0f / cfg_.massKg);
    curr_.linearVel += linearAcc * dt;
    curr_.position  += curr_.linearVel * dt;

    Vec3 angularAcc = invInertiaWorld * totalTorque;
    curr_.angularVel += angularAcc * dt;
    float angSpd = curr_.angularVel.length();
    if (angSpd > 14.0f) {
        curr_.angularVel *= (14.0f / angSpd);
    }

    Quat omegaQ(curr_.angularVel.x, curr_.angularVel.y, curr_.angularVel.z, 0.0f);
    Quat dq = omegaQ * curr_.rotation;
    curr_.rotation.x += 0.5f * dq.x * dt;
    curr_.rotation.y += 0.5f * dq.y * dt;
    curr_.rotation.z += 0.5f * dq.z * dt;
    curr_.rotation.w += 0.5f * dq.w * dt;
    curr_.rotation = curr_.rotation.normalized();

    // ------------------------------------------------------------------------
    // 4. Swept OBB Barrier Collision Resolution
    // ------------------------------------------------------------------------
    if (track) {
        resolveBarrierCollisions(prevPos, track, false);
    }

    syncVisualWheelCenters();
}

void VehiclePhysics::resolveBarrierCollisions(const Vec3& prevPos, const Track* track, bool positionOnly) {
    const Vec3 cRight = curr_.rightDir();
    const Vec3 cUp    = curr_.upDir();
    const Vec3 cBack  = -curr_.forwardDir();
    const Vec3 prevHullCtr = prevPos        + curr_.rotation.rotate(Vec3(0.0f, cfg_.hullCenterY, 0.0f));
    Vec3       hullCtr     = curr_.position + curr_.rotation.rotate(Vec3(0.0f, cfg_.hullCenterY, 0.0f));

    AABB queryBox;
    queryBox.expand(prevHullCtr - Vec3(3.0f, 2.0f, 3.0f));
    queryBox.expand(prevHullCtr + Vec3(3.0f, 2.0f, 3.0f));
    queryBox.expand(hullCtr     - Vec3(3.0f, 2.0f, 3.0f));
    queryBox.expand(hullCtr     + Vec3(3.0f, 2.0f, 3.0f));

    std::vector<const CollisionWall*> nearbyWalls;
    track->queryNearbyWalls(queryBox, nearbyWalls);
    if (nearbyWalls.empty()) return;

    const Mat3 rotMat = curr_.rotation.toMat3();
    const Mat3 invInertiaBody = Mat3::diagonal(
        1.0f / cfg_.inertiaPitchXX,
        1.0f / cfg_.inertiaYawYY,
        1.0f / cfg_.inertiaRollZZ
    );
    const Mat3 invInertiaWorld = rotMat * invInertiaBody * rotMat.transposed();

    for (const CollisionWall* wPtr : nearbyWalls) {
        const CollisionWall& wall = *wPtr;
        if (hullCtr.y + cfg_.hullHalfHeight < wall.bottomY ||
            hullCtr.y - cfg_.hullHalfHeight > wall.topY) {
            continue;
        }

        const Vec3& n = wall.normal;
        float rProj = cfg_.hullHalfWidth  * std::fabs(dot(cRight, n))
                    + cfg_.hullHalfHeight * std::fabs(dot(cUp,    n))
                    + cfg_.hullHalfLength * std::fabs(dot(cBack,  n));

        bool sweptCrossed = false;
        float ta = 0.0f, tb = 0.0f;
        if (intersectSegments2D(Vec2(prevHullCtr.x, prevHullCtr.z), Vec2(hullCtr.x, hullCtr.z),
                                Vec2(wall.p0.x, wall.p0.z), Vec2(wall.p1.x, wall.p1.z), ta, tb))
        {
            if (dot(hullCtr - prevHullCtr, n) < 0.0f) {
                sweptCrossed = true;
            }
        }

        float tClosest = 0.0f;
        Vec3 closestOnSeg = closestPointOnSegment(wall.p0, wall.p1, hullCtr, &tClosest);
        Vec3 rel = hullCtr - closestOnSeg;
        Vec3 relHoriz(rel.x, 0.0f, rel.z);
        float signedDist = dot(relHoriz, n);

        Vec3 segDir = (wall.p1 - wall.p0);
        float segLen = std::hypot(segDir.x, segDir.z);
        Vec3 segTan = segLen > 1e-5f ? Vec3(segDir.x / segLen, 0.0f, segDir.z / segLen) : Vec3(0, 0, 1);
        float alongDist = dot(hullCtr - wall.p0, segTan);
        if (!sweptCrossed && (alongDist < -rProj * 0.6f || alongDist > segLen + rProj * 0.6f)) {
            continue;
        }
        if (!sweptCrossed && signedDist < -rProj * 1.4f) {
            continue;
        }

        float penetration = 0.0f;
        if (sweptCrossed) {
            penetration = rProj - signedDist + 0.01f;
        } else if (signedDist < rProj) {
            penetration = rProj - signedDist;
        }

        if (penetration <= 0.0f) continue;

        curr_.position += n * penetration;
        hullCtr        += n * penetration;

        if (positionOnly) {
            float vnOnly = dot(curr_.linearVel, n);
            if (vnOnly < 0.0f) {
                curr_.linearVel -= n * vnOnly;
            }
            continue;
        }

        Vec3 supportOffset =
              cRight * (dot(cRight, -n) >= 0.0f ? cfg_.hullHalfWidth  : -cfg_.hullHalfWidth)
            + cBack  * (dot(cBack,  -n) >= 0.0f ? cfg_.hullHalfLength : -cfg_.hullHalfLength);
        Vec3 contactPt = hullCtr + supportOffset;
        contactPt.y = clampf(hullCtr.y, wall.bottomY + 0.1f, wall.topY - 0.1f);

        Vec3 rArm = contactPt - curr_.position;
        Vec3 vPt  = curr_.linearVel + cross(curr_.angularVel, rArm);
        float vn  = dot(vPt, n);

        if (vn < 0.0f) {
            float restitution = (vn < -1.8f) ? cfg_.wallRestitution : 0.0f;

            Vec3 rnCross = cross(rArm, n);
            float denomN = (1.0f / cfg_.massKg) + dot(n, cross(invInertiaWorld * rnCross, rArm));
            float jn = -(1.0f + restitution) * vn / std::max(denomN, 1e-6f);

            Vec3 vt = vPt - n * vn;
            float vtLen = vt.length();
            Vec3 impulse = n * jn;

            if (vtLen > 1e-3f) {
                Vec3 tDir = vt * (1.0f / vtLen);
                Vec3 rtCross = cross(rArm, tDir);
                float denomT = (1.0f / cfg_.massKg) + dot(tDir, cross(invInertiaWorld * rtCross, rArm));
                float jt = -vtLen / std::max(denomT, 1e-6f);
                float maxFrictionJ = cfg_.wallFrictionMu * jn;
                jt = clampf(jt, -maxFrictionJ, 0.0f);
                impulse += tDir * jt;
            }

            curr_.linearVel  += impulse * (1.0f / cfg_.massKg);
            curr_.angularVel += invInertiaWorld * cross(rArm, impulse);

            float scrape = vtLen * saturate((-vn * 0.25f) + penetration * 3.5f);
            if (!curr_.lastCollision.occurred || (-vn + scrape) > (curr_.lastCollision.normalImpactMps + curr_.lastCollision.scrapeIntensity)) {
                curr_.lastCollision.occurred        = true;
                curr_.lastCollision.isMetal         = wall.isMetal;
                curr_.lastCollision.isCarToCar      = false;
                curr_.lastCollision.otherCarIndex   = -1;
                curr_.lastCollision.contactPoint    = closestPointOnSegment(wall.p0, wall.p1, contactPt);
                curr_.lastCollision.contactPoint.y  = contactPt.y;
                curr_.lastCollision.normal          = n;
                curr_.lastCollision.scrapeVelocity  = vt;
                curr_.lastCollision.normalImpactMps = -vn;
                curr_.lastCollision.scrapeIntensity = scrape;
            }
        }
    }
}

namespace {

struct CarOBB {
    Vec3 center;
    Vec3 axes[3]; // 0=right, 1=up, 2=back
    Vec3 halfExt;
};

CarOBB buildCarOBB(const VehicleConfig& cfg, const Vec3& pos, const Quat& rot) {
    CarOBB b;
    b.center     = pos + rot.rotate(Vec3(0.0f, cfg.hullCenterY, 0.0f));
    b.axes[0]    = rot.rotate(Vec3(1.0f, 0.0f, 0.0f));
    b.axes[1]    = rot.rotate(Vec3(0.0f, 1.0f, 0.0f));
    b.axes[2]    = rot.rotate(Vec3(0.0f, 0.0f, 1.0f));
    b.halfExt    = Vec3(cfg.hullHalfWidth, cfg.hullHalfHeight, cfg.hullHalfLength);
    return b;
}

float projectOBB(const CarOBB& b, const Vec3& axis) {
    return b.halfExt.x * std::fabs(dot(b.axes[0], axis))
         + b.halfExt.y * std::fabs(dot(b.axes[1], axis))
         + b.halfExt.z * std::fabs(dot(b.axes[2], axis));
}

Vec3 closestPointInOBB(const CarOBB& b, const Vec3& worldPt) {
    Vec3 d = worldPt - b.center;
    float lx = clampf(dot(d, b.axes[0]), -b.halfExt.x, b.halfExt.x);
    float ly = clampf(dot(d, b.axes[1]), -b.halfExt.y, b.halfExt.y);
    float lz = clampf(dot(d, b.axes[2]), -b.halfExt.z, b.halfExt.z);
    return b.center + b.axes[0] * lx + b.axes[1] * ly + b.axes[2] * lz;
}

bool testOBBOverlapSAT(const CarOBB& a, const CarOBB& b, Vec3& outNormalFromBToA, float& outPenetration) {
    const Vec3 delta = a.center - b.center;
    if (delta.lengthSq() > 36.0f) return false; // Broadphase > 6 m

    // Test all 15 Separating Axis Theorem axes for exact separation
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            Vec3 cr = cross(a.axes[i], b.axes[j]);
            float crLenSq = cr.lengthSq();
            if (crLenSq < 1e-5f) continue;
            Vec3 ax = cr * (1.0f / std::sqrt(crLenSq));
            float dist = std::fabs(dot(delta, ax));
            if (dist > projectOBB(a, ax) + projectOBB(b, ax)) {
                return false;
            }
        }
    }

    // Choose minimum-penetration resolution axis among the 6 face normals (biasing against vertical
    // roof climbing so bumper/door contacts resolve cleanly in the road plane)
    float bestScore = 1e9f;
    float bestPen   = 0.0f;
    Vec3  bestAxis(1.0f, 0.0f, 0.0f);

    const Vec3 faceAxes[6] = {
        a.axes[0], a.axes[1], a.axes[2],
        b.axes[0], b.axes[1], b.axes[2]
    };

    for (int k = 0; k < 6; ++k) {
        Vec3 ax = faceAxes[k];
        float dist = std::fabs(dot(delta, ax));
        float overlap = projectOBB(a, ax) + projectOBB(b, ax) - dist;
        if (overlap <= 0.0f) {
            return false; // Separated!
        }
        bool isUpFace = (k == 1 || k == 4);
        float score = isUpFace ? (overlap + 0.45f) : overlap;
        if (score < bestScore) {
            bestScore = score;
            bestPen   = overlap;
            bestAxis  = (dot(delta, ax) >= 0.0f) ? ax : -ax;
        }
    }

    outNormalFromBToA = bestAxis.normalized(Vec3(1.0f, 0.0f, 0.0f));
    outPenetration    = bestPen;
    return true;
}

} // namespace

int VehiclePhysics::resolveCarToCarCollisions(VehiclePhysics* cars, int count, const Track* track) {
    if (!cars || count < 2) return 0;

    int totalContacts = 0;
    bool touched[8] = {false, false, false, false, false, false, false, false};

    // 1. Swept mid-step anti-tunneling check for high-closing-speed collisions
    for (int i = 0; i < count; ++i) {
        for (int j = i + 1; j < count; ++j) {
            VehicleState& si = cars[i].mutableState();
            VehicleState& sj = cars[j].mutableState();
            const VehicleState& pi = cars[i].prevState();
            const VehicleState& pj = cars[j].prevState();

            Vec3 relDisp = (si.position - pi.position) - (sj.position - pj.position);
            if (relDisp.lengthSq() > 0.16f) { // > 0.40 m relative displacement in 1/120 s (> 48 m/s closing)
                CarOBB endA = buildCarOBB(cars[i].config(), si.position, si.rotation);
                CarOBB endB = buildCarOBB(cars[j].config(), sj.position, sj.rotation);
                Vec3 dummyN;
                float dummyPen = 0.0f;
                if (!testOBBOverlapSAT(endA, endB, dummyN, dummyPen)) {
                    for (float tSweep : {0.25f, 0.50f, 0.75f}) {
                        Vec3 posA = lerp(pi.position, si.position, tSweep);
                        Vec3 posB = lerp(pj.position, sj.position, tSweep);
                        CarOBB swA = buildCarOBB(cars[i].config(), posA, si.rotation);
                        CarOBB swB = buildCarOBB(cars[j].config(), posB, sj.rotation);
                        if (testOBBOverlapSAT(swA, swB, dummyN, dummyPen)) {
                            si.position = posA;
                            sj.position = posB;
                            break;
                        }
                    }
                }
            }
        }
    }

    // 2. Two-pass Gauss-Seidel rigid-body impulse & penetration resolution
    for (int iter = 0; iter < 2; ++iter) {
        for (int i = 0; i < count; ++i) {
            for (int j = i + 1; j < count; ++j) {
                VehicleState& si = cars[i].mutableState();
                VehicleState& sj = cars[j].mutableState();
                const VehicleConfig& ci = cars[i].config();
                const VehicleConfig& cj = cars[j].config();

                CarOBB obbA = buildCarOBB(ci, si.position, si.rotation);
                CarOBB obbB = buildCarOBB(cj, sj.position, sj.rotation);

                Vec3 n; // Unit normal pointing from B (car j) toward A (car i)
                float pen = 0.0f;
                if (!testOBBOverlapSAT(obbA, obbB, n, pen)) {
                    continue;
                }

                if (iter == 0) ++totalContacts;
                if (i < 8) touched[i] = true;
                if (j < 8) touched[j] = true;

                const float invMassA = 1.0f / ci.massKg;
                const float invMassB = 1.0f / cj.massKg;
                const float invSum   = invMassA + invMassB;

                // Split positional depenetration (with tiny slop to avoid contact jitter)
                float corr = std::max(0.0f, pen - 0.004f) * 0.88f;
                if (corr > 0.0f) {
                    si.position += n * (corr * (invMassA / invSum));
                    sj.position -= n * (corr * (invMassB / invSum));
                    obbA.center += n * (corr * (invMassA / invSum));
                    obbB.center -= n * (corr * (invMassB / invSum));
                }

                // Estimate true 3D contact manifold point on the touching bumper/door faces
                Vec3 ptOnA = closestPointInOBB(obbA, obbB.center);
                Vec3 ptOnB = closestPointInOBB(obbB, ptOnA);
                ptOnA      = closestPointInOBB(obbA, ptOnB);
                Vec3 contactPt = (ptOnA + ptOnB) * 0.5f;

                Mat3 rotA = si.rotation.toMat3();
                Mat3 rotB = sj.rotation.toMat3();
                Mat3 invIA = rotA * Mat3::diagonal(1.0f / ci.inertiaPitchXX, 1.0f / ci.inertiaYawYY, 1.0f / ci.inertiaRollZZ) * rotA.transposed();
                Mat3 invIB = rotB * Mat3::diagonal(1.0f / cj.inertiaPitchXX, 1.0f / cj.inertiaYawYY, 1.0f / cj.inertiaRollZZ) * rotB.transposed();

                Vec3 rA = contactPt - si.position;
                Vec3 rB = contactPt - sj.position;
                // Dampen excessive vertical pitch/roll lever arm so bumper contacts create clean yaw + weight transfer
                rA.y *= 0.35f;
                rB.y *= 0.35f;

                Vec3 vA = si.linearVel + cross(si.angularVel, rA);
                Vec3 vB = sj.linearVel + cross(sj.angularVel, rB);
                Vec3 vRel = vA - vB;
                float vn = dot(vRel, n);

                if (vn < 0.0f) {
                    float rest = (vn < -1.5f) ? 0.5f * (ci.carRestitution + cj.carRestitution) : 0.0f;
                    Vec3 rAxN = cross(rA, n);
                    Vec3 rBxN = cross(rB, n);
                    float denomN = invSum + dot(n, cross(invIA * rAxN, rA) + cross(invIB * rBxN, rB));
                    float jn = -(1.0f + rest) * vn / std::max(denomN, 1e-6f);

                    Vec3 impulse = n * jn;

                    // Tangential Coulomb friction between car bodies
                    Vec3 vt = vRel - n * vn;
                    float vtLen = vt.length();
                    if (vtLen > 1e-3f) {
                        Vec3 tDir = vt * (1.0f / vtLen);
                        Vec3 rAxT = cross(rA, tDir);
                        Vec3 rBxT = cross(rB, tDir);
                        float denomT = invSum + dot(tDir, cross(invIA * rAxT, rA) + cross(invIB * rBxT, rB));
                        float jt = -vtLen / std::max(denomT, 1e-6f);
                        float muCar = 0.5f * (ci.carFrictionMu + cj.carFrictionMu);
                        jt = clampf(jt, -muCar * jn, 0.0f);
                        impulse += tDir * jt;
                    }

                    // Equal and opposite linear + angular impulses!
                    si.linearVel  += impulse * invMassA;
                    si.angularVel += invIA * cross(rA, impulse);
                    sj.linearVel  -= impulse * invMassB;
                    sj.angularVel -= invIB * cross(rB, impulse);

                    // Clamp extreme angular spikes
                    if (si.angularVel.length() > 10.0f) si.angularVel = si.angularVel.normalized() * 10.0f;
                    if (sj.angularVel.length() > 10.0f) sj.angularVel = sj.angularVel.normalized() * 10.0f;

                    float scrape = vtLen * saturate((-vn * 0.25f) + pen * 3.0f);
                    if (!si.lastCollision.occurred || (-vn + scrape) > (si.lastCollision.normalImpactMps + si.lastCollision.scrapeIntensity)) {
                        si.lastCollision = {true, true, true, j, contactPt, n, vt, -vn, scrape};
                    }
                    if (!sj.lastCollision.occurred || (-vn + scrape) > (sj.lastCollision.normalImpactMps + sj.lastCollision.scrapeIntensity)) {
                        sj.lastCollision = {true, true, true, i, contactPt, -n, -vt, -vn, scrape};
                    }
                }
            }
        }

        // Wall-pinch guard: ensure car-to-car depenetration never pushes a pinched car outside track barriers!
        if (track) {
            for (int k = 0; k < count && k < 8; ++k) {
                if (touched[k]) {
                    cars[k].resolveBarrierCollisions(cars[k].state().position, track, iter == 1);
                }
            }
        }
    }

    for (int k = 0; k < count && k < 8; ++k) {
        if (touched[k]) {
            cars[k].syncVisualWheelCenters();
        }
    }

    return totalContacts;
}

VehicleState VehiclePhysics::interpolatedState(float alpha) const {
    float t = saturate(alpha);
    VehicleState s = curr_;
    s.position      = lerp(prev_.position, curr_.position, t);
    s.rotation      = slerp(prev_.rotation, curr_.rotation, t);
    s.linearVel     = lerp(prev_.linearVel, curr_.linearVel, t);
    s.angularVel    = lerp(prev_.angularVel, curr_.angularVel, t);
    s.steerAngleRad = lerpf(prev_.steerAngleRad, curr_.steerAngleRad, t);
    s.engineRpm     = lerpf(prev_.engineRpm, curr_.engineRpm, t);
    s.throttleAmount= lerpf(prev_.throttleAmount, curr_.throttleAmount, t);
    s.brakeAmount   = lerpf(prev_.brakeAmount, curr_.brakeAmount, t);

    const float mountX[4] = {-cfg_.frontTrackM * 0.5f, cfg_.frontTrackM * 0.5f,
                             -cfg_.rearTrackM  * 0.5f, cfg_.rearTrackM  * 0.5f};
    const float mountZ[4] = { cfg_.frontAxleZ, cfg_.frontAxleZ,
                              cfg_.rearAxleZ,  cfg_.rearAxleZ };
    Vec3 up = s.upDir();

    for (int i = 0; i < 4; ++i) {
        s.wheels[i].compressionM  = lerpf(prev_.wheels[i].compressionM, curr_.wheels[i].compressionM, t);
        s.wheels[i].steerAngleRad = lerpf(prev_.wheels[i].steerAngleRad, curr_.wheels[i].steerAngleRad, t);

        float dAng = curr_.wheels[i].spinAngleRad - prev_.wheels[i].spinAngleRad;
        if (dAng >  kPi) dAng -= kTwoPi;
        if (dAng < -kPi) dAng += kTwoPi;
        s.wheels[i].spinAngleRad = wrapPeriodic(prev_.wheels[i].spinAngleRad + dAng * t, kTwoPi);

        Vec3 mnt = s.position + s.rotation.rotate(Vec3(mountX[i], cfg_.strutMountY, mountZ[i]));
        float len = s.wheels[i].inContact
            ? clampf(cfg_.suspRestLengthM - s.wheels[i].compressionM,
                     cfg_.suspRestLengthM - cfg_.suspMaxCompM,
                     cfg_.suspRestLengthM + cfg_.suspMaxDroopM)
            : (cfg_.suspRestLengthM + cfg_.suspMaxDroopM);
        s.wheels[i].worldWheelCenter = mnt - up * len;
    }
    return s;
}

} // namespace cv
