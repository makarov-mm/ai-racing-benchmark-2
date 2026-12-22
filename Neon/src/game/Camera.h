#pragma once
#include "core/Math.h"
#include "track/Track.h"
#include "physics/VehiclePhysics.h"
#include <vector>

namespace sc {

enum class CameraMode : uint8_t {
    Chase = 0,
    Hood  = 1
};

struct CameraCarObstacle {
    Vec3 position;
    Quat orientation;
    float halfWidth = 0.96f;
    float halfLength = 2.25f;
    float height = 1.35f;
};

class GameCamera {
public:
    GameCamera() = default;

    void setMode(CameraMode mode) { mode_ = mode; }
    void toggleMode() { mode_ = (mode_ == CameraMode::Chase) ? CameraMode::Hood : CameraMode::Chase; }
    CameraMode mode() const { return mode_; }

    // Immediately snap camera behind car (after R reset, Enter restart, or initial frame)
    void snapToVehicle(const VehicleRenderPose& pose);

    // Smooth spring-damped update with drift blend, speed FOV, curb/hit shake, horizon clamp,
    // track obstacle avoidance, AND rival car OBB anti-clipping
    void update(const Track& track,
                const VehiclePhysics& phys,
                const VehicleRenderPose& pose,
                float dt,
                const std::vector<CameraCarObstacle>* rivalObstacles = nullptr);

    // Dynamic chase camera for --benchmark mode
    void updateBenchmark(const Track& track,
                         const VehicleRenderPose& pose,
                         float timeSec,
                         const std::vector<CameraCarObstacle>* rivalObstacles = nullptr);

    // Direct camera override for deterministic verification captures
    void setManualPose(const Vec3& eye, const Vec3& target, const Vec3& up, float fovDeg);

    Mat4 viewMatrix() const;
    Mat4 projMatrixReverseZ(float aspect, float zNear = 0.12f, float zFar = 9500.0f) const;

    const Vec3& position() const { return eye_; }
    const Vec3& target() const { return target_; }
    const Vec3& up() const { return up_; }
    float fovYDeg() const { return fovDeg_; }

private:
    bool raycastRivals(const Vec3& origin, const Vec3& dir, float maxDist,
                       const std::vector<CameraCarObstacle>* rivals, float& outHitDist) const;

    CameraMode mode_ = CameraMode::Chase;

    Vec3 eye_{0.0f, 3.0f, -6.0f};
    Vec3 target_{0.0f, 1.0f, 0.0f};
    Vec3 up_{0.0f, 1.0f, 0.0f};

    Vec3 smoothedLookDir_{0.0f, 0.0f, 1.0f};
    Vec3 smoothedEye_{0.0f, 3.0f, -6.0f};
    Vec3 eyeVelocity_{0.0f};
    float currentDist_ = 5.95f;
    float fovDeg_ = 57.0f;
    float currentRollRad_ = 0.0f;

    float shakeMag_ = 0.0f;
    float shakePhase_ = 0.0f;
};

} // namespace sc
