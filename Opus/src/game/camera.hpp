// Chase camera and hood view. All smoothing depends on time, not on the frame rate.
#pragma once

#include "gfx/renderer.hpp"
#include "sim/simulation.hpp"
#include "world/terrain.hpp"

namespace kromka {

// Another car that the chase camera must neither enter nor look through.
struct CameraObstacle {
    Vec3 center, forward;
    float halfLength{}, halfWidth{}, roof{};  // roof is the height in the world
};

class CameraRig {
public:
    CameraRig(const CollisionWorld& world, const Terrain& terrain) : world_(world), terrain_(terrain) {}

    void toggle() { hood_ = !hood_; }
    bool hood() const { return hood_; }
    void snap() { snap_ = true; }                 // after a start or a teleport
    void addShake(float amount) { shake_ = std::min(shake_ + amount, 1.0f); }
    gfx::Camera update(const VehiclePose& pose, const Vehicle& vehicle, std::span<const CameraObstacle> cars, float dt);

private:
    gfx::Camera chase(const VehiclePose& pose, const Vehicle& vehicle, std::span<const CameraObstacle> cars, float dt);
    gfx::Camera hoodView(const VehiclePose& pose, const Vehicle& vehicle, float dt);
    float clearDistance(const Vec3& target, const Vec3& direction, float wanted) const;

    const CollisionWorld& world_;
    const Terrain& terrain_;
    bool hood_{}, snap_{true};
    float yaw_{}, slope_{}, distance_{6}, distanceVelocity_{}, height_{}, heightVelocity_{}, fov_{}, roll_{}, lookSide_{}, lift_{};
    float shake_{}, clock_{};
    mutable std::vector<std::uint32_t> walls_;
};

}  // namespace kromka
