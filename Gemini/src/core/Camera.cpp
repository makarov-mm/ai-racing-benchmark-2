#include "core/Camera.h"
#include <cmath>
#include <algorithm>

namespace cv {

float Camera::checkRivalOcclusionFraction(
    const Vec3& pivot, const Vec3& desiredPos,
    const VehicleState* allCars, int carCount, int focusCarIndex) const
{
    if (!allCars || carCount <= 1) return 1.0f;
    Vec3 seg = desiredPos - pivot;
    float segLen = seg.length();
    if (segLen < 0.1f) return 1.0f;
    Vec3 dir = seg * (1.0f / segLen);

    float minFrac = 1.0f;
    for (int i = 0; i < carCount; ++i) {
        if (i == focusCarIndex) continue;
        const VehicleState& rv = allCars[i];
        // Transform segment into rival's local OBB space with anti-clipping safety padding
        Vec3 rvCenter = rv.position + rv.rotation.rotate(Vec3(0.0f, 0.22f, 0.0f));
        Vec3 diff = rvCenter - pivot;
        if (diff.lengthSq() > (segLen + 3.5f) * (segLen + 3.5f)) continue;

        Vec3 axR = rv.rightDir();
        Vec3 axU = rv.upDir();
        Vec3 axB = -rv.forwardDir();
        const float ext[3] = {1.22f, 0.86f, 2.52f};
        const Vec3  axes[3] = {axR, axU, axB};

        Vec3 relOrig = pivot - rvCenter;
        float tMin = 0.0f;
        float tMax = segLen;
        bool hitBox = true;

        for (int a = 0; a < 3; ++a) {
            float o = dot(relOrig, axes[a]);
            float d = dot(dir,     axes[a]);
            if (std::fabs(d) < 1e-5f) {
                if (std::fabs(o) > ext[a]) { hitBox = false; break; }
            } else {
                float t1 = (-ext[a] - o) / d;
                float t2 = ( ext[a] - o) / d;
                if (t1 > t2) std::swap(t1, t2);
                tMin = std::max(tMin, t1);
                tMax = std::min(tMax, t2);
                if (tMin > tMax) { hitBox = false; break; }
            }
        }

        if (hitBox && tMin < segLen && tMax > 0.4f) {
            float frac = clampf((tMin - 0.25f) / segLen, 0.34f, 1.0f);
            minFrac = std::min(minFrac, frac);
        }
    }
    return minFrac;
}

void Camera::setMode(CameraMode mode, const VehicleState& car, const Track* track) {
    mode_ = mode;
    snapToVehicle(car, track);
}

void Camera::toggleMode(const VehicleState& car, const Track* track) {
    mode_ = (mode_ == CameraMode::Chase) ? CameraMode::Hood : CameraMode::Chase;
    snapToVehicle(car, track);
}

void Camera::snapToVehicle(
    const VehicleState& car, const Track* track,
    const VehicleState* allCars, int carCount, int focusCarIndex)
{
    Vec3 cFwd = car.forwardDir();
    Vec3 cUp  = car.upDir();

    smoothedDir_ = Vec3(cFwd.x, 0.0f, cFwd.z).normalized(cFwd);
    vel_         = Vec3(0.0f, 0.0f, 0.0f);
    shakeAmp_    = 0.0f;
    rollAngleRad_= 0.0f;
    currentDistM_= 5.95f;
    fovYRad_     = 56.0f * kDeg2Rad;

    if (mode_ == CameraMode::Hood) {
        pos_        = car.position + car.rotation.rotate(Vec3(0.0f, 0.68f, -0.34f));
        lookTarget_ = pos_ + cFwd * 24.0f - cUp * 0.45f;
        upVec_      = lerp(Vec3(0.0f, 1.0f, 0.0f), cUp, 0.25f).normalized();
    } else {
        Vec3 pivot = car.position + Vec3(0.0f, 0.92f, 0.0f);
        Vec3 desiredPos = car.position - smoothedDir_ * currentDistM_ + Vec3(0.0f, 1.48f, 0.0f);
        float minFrac = checkRivalOcclusionFraction(pivot, desiredPos, allCars, carCount, focusCarIndex);
        if (track) {
            SurfaceHit groundHit{};
            if (track->raycastSurface(desiredPos + Vec3(0.0f, 4.0f, 0.0f), Vec3(0.0f, -1.0f, 0.0f), 9.0f, groundHit)) {
                desiredPos.y = std::max(desiredPos.y, groundHit.point.y + 1.72f);
            }
            float hitFrac = 1.0f;
            if (track->raycastObstacle(pivot, desiredPos, hitFrac) && hitFrac < 0.98f) {
                minFrac = std::min(minFrac, hitFrac * 0.90f);
            }
        }
        if (minFrac < 0.98f) {
            currentDistM_ = std::max(2.4f, currentDistM_ * minFrac);
            desiredPos = pivot + (desiredPos - pivot) * minFrac;
        }
        pos_        = desiredPos;
        lookTarget_ = car.position + smoothedDir_ * 3.8f + Vec3(0.0f, 0.62f, 0.0f);
        upVec_      = Vec3(0.0f, 1.0f, 0.0f);
    }
}

void Camera::update(
    float dt, const VehicleState& car, const Track* track,
    const VehicleState* allCars, int carCount, int focusCarIndex)
{
    if (dt <= 0.0f) return;
    float clampedDt = std::min(dt, 0.05f);

    const Vec3 cFwd    = car.forwardDir();
    const Vec3 cRight  = car.rightDir();
    const Vec3 cUp     = car.upDir();
    const float speed  = car.speedMps();
    const float fwdSpd = car.forwardSpeedMps();

    float speedT = saturate(speed / 68.0f);
    float targetFov = ((mode_ == CameraMode::Hood) ? 60.0f : 56.0f) * kDeg2Rad
                    + (9.5f * kDeg2Rad) * (speedT * speedT * (3.0f - 2.0f * speedT));
    fovYRad_ = lerpf(fovYRad_, targetFov, 1.0f - std::exp(-clampedDt * 6.5f));

    if (car.lastCollision.occurred) {
        float jolt = clampf(car.lastCollision.normalImpactMps * 0.022f + car.lastCollision.scrapeIntensity * 0.008f, 0.0f, 0.24f);
        shakeAmp_ = std::max(shakeAmp_, jolt);
    }
    bool onCurb = false;
    for (int i = 0; i < 4; ++i) {
        if (car.wheels[i].inContact && car.wheels[i].surface == SurfaceType::Curb) {
            onCurb = true;
            break;
        }
    }
    if (onCurb && speed > 4.0f) {
        shakeAmp_ = std::max(shakeAmp_, 0.018f * saturate(speed / 35.0f));
    }
    shakeAmp_ *= std::exp(-clampedDt * 9.5f);
    shakePhase_ += clampedDt * 44.0f;
    Vec3 shakeOffset(
        std::sin(shakePhase_ * 1.13f) * shakeAmp_ * 0.45f,
        std::cos(shakePhase_ * 1.71f) * shakeAmp_,
        0.0f
    );

    float bodyRollSin = clampf(cRight.y, -0.25f, 0.25f);
    float targetRoll = clampf(bodyRollSin * 0.22f, -2.2f * kDeg2Rad, 2.2f * kDeg2Rad);
    rollAngleRad_ = lerpf(rollAngleRad_, targetRoll, 1.0f - std::exp(-clampedDt * 8.0f));

    if (mode_ == CameraMode::Hood) {
        pos_        = car.position + car.rotation.rotate(Vec3(0.0f, 0.68f, -0.34f)) + cUp * (shakeOffset.y * 0.4f);
        lookTarget_ = pos_ + cFwd * (22.0f + speed * 0.25f) - cUp * 0.35f;
        upVec_      = lerp(Vec3(0.0f, 1.0f, 0.0f), cUp, 0.32f).normalized();
        return;
    }

    Vec3 carHorizFwd = Vec3(cFwd.x, 0.25f * cFwd.y, cFwd.z).normalized(cFwd);
    Vec3 desiredDir  = carHorizFwd;
    if (fwdSpd > 4.5f) {
        Vec3 velHoriz(car.linearVel.x, 0.22f * car.linearVel.y, car.linearVel.z);
        float vhLen = velHoriz.length();
        if (vhLen > 3.5f) {
            Vec3 velDir = velHoriz / vhLen;
            if (dot(velDir, carHorizFwd) > -0.35f) {
                float blendWeight = 0.46f * smoothstepf(4.5f, 16.0f, fwdSpd);
                desiredDir = lerp(carHorizFwd, velDir, blendWeight).normalized(carHorizFwd);
            }
        }
    }

    float dirFollowRate = 7.2f + 3.0f * speedT;
    smoothedDir_ = lerp(smoothedDir_, desiredDir, 1.0f - std::exp(-clampedDt * dirFollowRate)).normalized(desiredDir);

    float idealDist = lerpf(5.75f, 6.35f, speedT);
    float heightAboveCom = lerpf(1.42f, 1.54f, speedT);

    Vec3 pivot = car.position + Vec3(0.0f, 0.88f, 0.0f);
    Vec3 rawDesiredPos = car.position - smoothedDir_ * idealDist + Vec3(0.0f, heightAboveCom, 0.0f);

    float allowedDist = idealDist;
    float rivalFrac = checkRivalOcclusionFraction(pivot, rawDesiredPos, allCars, carCount, focusCarIndex);
    if (rivalFrac < 0.99f) {
        allowedDist = std::min(allowedDist, std::max(2.55f, idealDist * rivalFrac));
    }

    if (track) {
        SurfaceHit groundHit{};
        if (track->raycastSurface(rawDesiredPos + Vec3(0.0f, 3.0f, 0.0f), Vec3(0.0f, -1.0f, 0.0f), 8.0f, groundHit)) {
            float minCamY = groundHit.point.y + 1.62f;
            if (rawDesiredPos.y < minCamY) rawDesiredPos.y = minCamY;
        }

        float hitFrac = 1.0f;
        if (track->raycastObstacle(pivot, rawDesiredPos, hitFrac) && hitFrac < 0.99f) {
            allowedDist = std::min(allowedDist, std::max(2.3f, idealDist * std::max(0.28f, hitFrac - 0.08f)));
        }
    }

    if (allowedDist < currentDistM_) {
        currentDistM_ = lerpf(currentDistM_, allowedDist, 1.0f - std::exp(-clampedDt * 28.0f));
    } else {
        currentDistM_ = lerpf(currentDistM_, allowedDist, 1.0f - std::exp(-clampedDt * 4.5f));
    }

    float extraLift = (rivalFrac < 0.95f) ? (0.32f * (1.0f - rivalFrac)) : 0.0f;
    Vec3 targetCamPos = car.position - smoothedDir_ * currentDistM_
                      + Vec3(0.0f, heightAboveCom * (currentDistM_ / idealDist * 0.35f + 0.65f) + extraLift, 0.0f);
    if (track) {
        SurfaceHit gh{};
        if (track->raycastSurface(targetCamPos + Vec3(0.0f, 2.5f, 0.0f), Vec3(0.0f, -1.0f, 0.0f), 6.0f, gh)) {
            targetCamPos.y = std::max(targetCamPos.y, gh.point.y + 1.58f);
        }
    }

    const float omega = 16.5f;
    Vec3 disp = pos_ - targetCamPos;
    Vec3 springAcc = -disp * (omega * omega) - vel_ * (2.0f * omega);
    vel_ += springAcc * clampedDt;
    pos_ += vel_ * clampedDt;

    Vec3 lagVec = pos_ - targetCamPos;
    if (lagVec.length() > 1.35f) {
        pos_ = targetCamPos + lagVec.normalized() * 1.35f;
    }

    float lookAheadM = lerpf(3.4f, 7.2f, speedT);
    Vec3 desiredLook = car.position + smoothedDir_ * lookAheadM + Vec3(0.0f, 0.56f, 0.0f);
    lookTarget_ = lerp(lookTarget_, desiredLook, 1.0f - std::exp(-clampedDt * 18.0f));

    Vec3 camFwd = (lookTarget_ - pos_).normalized(smoothedDir_);
    Vec3 camRight = cross(camFwd, Vec3(0.0f, 1.0f, 0.0f)).normalized(Vec3(1.0f, 0.0f, 0.0f));
    pos_ += camRight * shakeOffset.x + Vec3(0.0f, shakeOffset.y, 0.0f);

    upVec_ = Quat::fromAxisAngle(camFwd, rollAngleRad_).rotate(Vec3(0.0f, 1.0f, 0.0f)).normalized();
}

} // namespace cv
