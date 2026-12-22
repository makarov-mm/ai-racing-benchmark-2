#pragma once
// ============================================================================
// Chase & Hood Camera System — Costa Veloce
// - Damped spring pursuit camera (5.8-6.4 m behind, 1.85-2.05 m above road)
// - Smooth car-heading / velocity-vector blend in drifts
// - Never flips 180 deg at low speed or in reverse
// - Speed-dependent FOV, curb/collision decaying shake, horizon roll clamp
// - Obstacle & rival-car occlusion pull-in + smooth recovery, instant snap on R
// ============================================================================

#include "core/Math.h"
#include "core/VehiclePhysics.h"
#include "core/Track.h"

namespace cv {

enum class CameraMode : uint8_t {
    Chase = 0,
    Hood  = 1
};

class Camera {
public:
    Camera() = default;

    void setMode(CameraMode mode, const VehicleState& car, const Track* track);
    void toggleMode(const VehicleState& car, const Track* track);
    CameraMode mode() const { return mode_; }

    void setFixedPose(const Vec3& pos, const Vec3& target,
                      const Vec3& up = Vec3(0.0f, 1.0f, 0.0f), float fovDeg = 50.0f) {
        pos_        = pos;
        lookTarget_ = target;
        upVec_      = up;
        fovYRad_    = fovDeg * kDeg2Rad;
    }

    void snapToVehicle(const VehicleState& car, const Track* track,
                       const VehicleState* allCars = nullptr, int carCount = 0, int focusCarIndex = 0);

    void update(float dt, const VehicleState& car, const Track* track,
                const VehicleState* allCars = nullptr, int carCount = 0, int focusCarIndex = 0);

    const Vec3& position() const { return pos_; }
    const Vec3& target() const { return lookTarget_; }
    const Vec3& up() const { return upVec_; }
    float fovYRadians() const { return fovYRad_; }

    Mat4 viewMatrix() const { return Mat4::lookAtRH(pos_, lookTarget_, upVec_); }
    Mat4 projMatrix(float aspect) const { return Mat4::perspectiveVulkan(fovYRad_, aspect, 0.18f, 4800.0f, true); }

private:
    float checkRivalOcclusionFraction(const Vec3& pivot, const Vec3& desiredPos,
                                      const VehicleState* allCars, int carCount, int focusCarIndex) const;

    CameraMode mode_            = CameraMode::Chase;
    Vec3       pos_{0.0f, 2.5f, 6.0f};
    Vec3       vel_{0.0f, 0.0f, 0.0f};
    Vec3       lookTarget_{0.0f, 1.0f, 0.0f};
    Vec3       upVec_{0.0f, 1.0f, 0.0f};
    Vec3       smoothedDir_{0.0f, 0.0f, -1.0f};
    float      currentDistM_    = 5.9f;
    float      fovYRad_         = 56.0f * kDeg2Rad;
    float      rollAngleRad_    = 0.0f;

    float      shakeAmp_        = 0.0f;
    float      shakePhase_      = 0.0f;
};

} // namespace cv
