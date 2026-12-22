#include "game/Camera.h"
#include <cmath>
#include <algorithm>

namespace sc {

void GameCamera::snapToVehicle(const VehicleRenderPose& pose) {
    Vec3 fwd = pose.orientation.forward();
    Vec3 horizFwd = normalizeSafe({fwd.x, 0.0f, fwd.z}, {0, 0, 1});
    smoothedLookDir_ = horizFwd;
    currentDist_ = 5.95f;
    fovDeg_ = 57.0f;
    currentRollRad_ = 0.0f;
    shakeMag_ = 0.0f;
    eyeVelocity_ = Vec3(0.0f);

    if (mode_ == CameraMode::Chase) {
        // Frames player coupe + all 3 rival cars staggered ahead on the grid + start arch & sea vista
        target_ = pose.position + Vec3(0.0f, 0.80f, 0.0f) + horizFwd * 2.8f;
        eye_ = pose.position - horizFwd * currentDist_ + Vec3(0.0f, 2.08f, 0.0f);
        smoothedEye_ = eye_;
        up_ = {0.0f, 1.0f, 0.0f};
    } else {
        Vec3 u = pose.orientation.up();
        eye_ = pose.position + fwd * 0.56f + u * 0.65f;
        target_ = eye_ + fwd * 28.0f - u * 0.35f;
        smoothedEye_ = eye_;
        up_ = normalize(lerp(Vec3(0, 1, 0), u, 0.45f));
    }
}

void GameCamera::setManualPose(const Vec3& eye, const Vec3& target, const Vec3& up, float fovDeg) {
    eye_ = eye;
    target_ = target;
    up_ = normalize(up);
    fovDeg_ = fovDeg;
}

bool GameCamera::raycastRivals(const Vec3& origin, const Vec3& dir, float maxDist,
                               const std::vector<CameraCarObstacle>* rivals, float& outHitDist) const
{
    if (!rivals || rivals->empty()) return false;
    bool hitAny = false;
    float bestT = maxDist;

    for (const auto& obs : *rivals) {
        // Slab ray-OBB test in obstacle's local frame (with slight safety inflation)
        Vec3 relOrig = obs.orientation.invRotate(origin - obs.position);
        Vec3 relDir  = obs.orientation.invRotate(dir);

        Vec3 minB(-(obs.halfWidth + 0.18f), -0.35f, -(obs.halfLength + 0.18f));
        Vec3 maxB( (obs.halfWidth + 0.18f), obs.height + 0.12f, (obs.halfLength + 0.18f));

        float tMin = 0.0f;
        float tMax = bestT;
        bool miss = false;
        for (int a = 0; a < 3; ++a) {
            float d = relDir[a];
            float o = relOrig[a];
            if (std::fabs(d) < 1e-6f) {
                if (o < minB[a] || o > maxB[a]) { miss = true; break; }
            } else {
                float invD = 1.0f / d;
                float t0 = (minB[a] - o) * invD;
                float t1 = (maxB[a] - o) * invD;
                if (t0 > t1) std::swap(t0, t1);
                tMin = std::max(tMin, t0);
                tMax = std::min(tMax, t1);
                if (tMin > tMax) { miss = true; break; }
            }
        }
        if (!miss && tMin > 0.15f && tMin < bestT) {
            bestT = tMin;
            hitAny = true;
        }
    }

    if (hitAny) outHitDist = bestT;
    return hitAny;
}

void GameCamera::update(const Track& track,
                        const VehiclePhysics& phys,
                        const VehicleRenderPose& pose,
                        float dt,
                        const std::vector<CameraCarObstacle>* rivalObstacles)
{
    dt = clampf(dt, 0.0005f, 0.05f);

    Vec3 carFwd = pose.orientation.forward();
    Vec3 carRight = pose.orientation.right();
    Vec3 carUp = pose.orientation.up();

    if (phys.lastCollision().occurred) {
        shakeMag_ = std::max(shakeMag_, clampf(phys.lastCollision().impactSpeed * 0.025f, 0.03f, 0.24f));
    }
    if (phys.curbImpactIntensity() > 0.05f) {
        shakeMag_ = std::max(shakeMag_, phys.curbImpactIntensity() * 0.032f);
    }
    shakeMag_ *= std::exp(-9.5f * dt);
    shakePhase_ += dt * 44.0f;

    Vec3 shakeOffset = (carRight * std::sin(shakePhase_ * 1.13f) +
                        Vec3(0, 1, 0) * std::cos(shakePhase_ * 1.71f)) * shakeMag_;

    float speed = phys.speedMps();
    float fwdSpeed = phys.forwardSpeedMps();

    float targetFov = lerpf(57.0f, 69.0f, smoothstep(8.0f, 68.0f, speed));
    fovDeg_ = lerpf(fovDeg_, targetFov, 1.0f - std::exp(-5.0f * dt));

    if (mode_ == CameraMode::Hood) {
        eye_ = pose.position + carFwd * 0.48f + carUp * 0.66f + shakeOffset * 0.35f;
        target_ = eye_ + carFwd * 32.0f - carUp * 0.45f;
        float rawRoll = clampf(-dot(carRight, Vec3(0, 1, 0)) * 0.35f, -5.0f * DEG2RAD, 5.0f * DEG2RAD);
        currentRollRad_ = lerpf(currentRollRad_, rawRoll, 1.0f - std::exp(-10.0f * dt));
        up_ = normalize(Quat::fromAxisAngle(carFwd, currentRollRad_).rotate(Vec3(0, 1, 0)));
        return;
    }

    // Chase Camera (5.7 - 6.5 m behind, 2.0 - 2.18 m above road)
    Vec3 horizCarFwd = normalizeSafe({carFwd.x, 0.0f, carFwd.z}, {0, 0, 1});

    Vec3 desiredDir = horizCarFwd;
    if (fwdSpeed > 4.5f && !phys.reverseLightsOn()) {
        Vec3 velHoriz = normalizeSafe({phys.linearVelocity().x, 0.0f, phys.linearVelocity().z}, horizCarFwd);
        float driftBlend = smoothstep(4.5f, 16.0f, fwdSpeed) * 0.52f;
        desiredDir = normalizeSafe(lerp(horizCarFwd, velHoriz, driftBlend), horizCarFwd);
    }

    float dirStiff = (fwdSpeed > 4.5f) ? 6.2f : 4.5f;
    smoothedLookDir_ = normalizeSafe(lerp(smoothedLookDir_, desiredDir, 1.0f - std::exp(-dirStiff * dt)), horizCarFwd);

    float idealDist = lerpf(5.80f, 6.55f, smoothstep(12.0f, 66.0f, speed));
    float idealHeight = lerpf(2.02f, 2.18f, smoothstep(12.0f, 66.0f, speed));

    Vec3 pivot = pose.position + Vec3(0.0f, 0.94f, 0.0f);
    Vec3 idealEye = pose.position - smoothedLookDir_ * idealDist + Vec3(0.0f, idealHeight, 0.0f);
    idealEye.y -= clampf(carFwd.y, -0.18f, 0.18f) * 2.2f;

    float omega = 13.5f;
    Vec3 disp = smoothedEye_ - idealEye;
    Vec3 acc = -disp * (omega * omega) - eyeVelocity_ * (2.0f * omega);
    eyeVelocity_ += acc * dt;
    smoothedEye_ += eyeVelocity_ * dt;

    // Combined track + rival car obstacle check
    Vec3 toCam = smoothedEye_ - pivot;
    float desiredLen = length(toCam);
    if (desiredLen > 0.5f) {
        Vec3 camDir = toCam / desiredLen;
        float closestHit = desiredLen + 0.35f;
        bool blocked = false;

        float trackHit = closestHit;
        if (track.raycastObstacle(pivot, camDir, closestHit, trackHit)) {
            closestHit = std::min(closestHit, trackHit);
            blocked = true;
        }
        float rivalHit = closestHit;
        if (raycastRivals(pivot, camDir, closestHit, rivalObstacles, rivalHit)) {
            closestHit = std::min(closestHit, rivalHit);
            blocked = true;
        }

        if (blocked) {
            float safeDist = clampf(closestHit - 0.38f, 1.90f, desiredLen);
            currentDist_ = std::min(currentDist_, safeDist);
        } else {
            currentDist_ = lerpf(currentDist_, desiredLen, 1.0f - std::exp(-4.5f * dt));
        }
        eye_ = pivot + camDir * currentDist_ + shakeOffset;
    } else {
        eye_ = smoothedEye_ + shakeOffset;
    }

    float lookAheadDist = lerpf(2.6f, 5.2f, smoothstep(5.0f, 55.0f, speed));
    target_ = pose.position + Vec3(0.0f, 0.76f, 0.0f) + smoothedLookDir_ * lookAheadDist;

    float targetRoll = clampf(-dot(carRight, Vec3(0, 1, 0)) * 0.25f, -3.5f * DEG2RAD, 3.5f * DEG2RAD);
    currentRollRad_ = lerpf(currentRollRad_, targetRoll, 1.0f - std::exp(-6.0f * dt));
    Vec3 lookFwd = normalizeSafe(target_ - eye_, smoothedLookDir_);
    up_ = normalize(Quat::fromAxisAngle(lookFwd, currentRollRad_).rotate(Vec3(0, 1, 0)));
}

void GameCamera::updateBenchmark(const Track& track,
                                 const VehicleRenderPose& pose,
                                 float timeSec,
                                 const std::vector<CameraCarObstacle>* rivalObstacles)
{
    Vec3 fwd = pose.orientation.forward();
    Vec3 right = pose.orientation.right();
    float orbit = std::sin(timeSec * 0.28f) * 0.22f;
    Vec3 dir = normalize(fwd * std::cos(orbit) + right * std::sin(orbit));
    Vec3 pivot = pose.position + Vec3(0.0f, 0.96f, 0.0f);
    Vec3 desiredEye = pose.position - dir * 6.05f + Vec3(0.0f, 2.12f, 0.0f);

    Vec3 toCam = desiredEye - pivot;
    float d = length(toCam);
    if (d > 0.5f) {
        Vec3 camDir = toCam / d;
        float closestHit = d + 0.3f;
        bool blocked = false;
        float h = closestHit;
        if (track.raycastObstacle(pivot, camDir, closestHit, h)) {
            closestHit = std::min(closestHit, h);
            blocked = true;
        }
        if (raycastRivals(pivot, camDir, closestHit, rivalObstacles, h)) {
            closestHit = std::min(closestHit, h);
            blocked = true;
        }
        if (blocked) {
            desiredEye = pivot + camDir * clampf(closestHit - 0.35f, 2.1f, d);
        }
    }

    eye_ = desiredEye;
    target_ = pose.position + Vec3(0.0f, 0.78f, 0.0f) + fwd * 3.5f;
    up_ = {0.0f, 1.0f, 0.0f};
    fovDeg_ = 61.0f;
}

Mat4 GameCamera::viewMatrix() const {
    return Mat4::lookAt(eye_, target_, up_);
}

Mat4 GameCamera::projMatrixReverseZ(float aspect, float zNear, float zFar) const {
    return Mat4::perspectiveReverseZ(fovDeg_ * DEG2RAD, std::max(0.25f, aspect), zNear, zFar);
}

} // namespace sc
