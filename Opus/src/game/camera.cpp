#include "game/camera.hpp"

#include "core/random.hpp"

namespace kromka {
namespace {

// Critically damped spring in closed form: stable for any step.
float spring(float value, float target, float& velocity, float frequency, float dt) {
    const float x = value - target, e = std::exp(-frequency * dt);
    const float t = (velocity + frequency * x) * dt;
    velocity = (velocity - frequency * t) * e;
    return target + (x + t) * e;
}

}  // namespace

gfx::Camera CameraRig::update(const VehiclePose& pose, const Vehicle& vehicle, std::span<const CameraObstacle> cars, float dt) {
    clock_ += dt;
    shake_ *= std::exp(-6.5f * dt);
    gfx::Camera camera = hood_ ? hoodView(pose, vehicle, dt) : chase(pose, vehicle, cars, dt);

    // Short decaying shake from kerbs and impacts.
    if (shake_ > 0.002f) {
        const float t = clock_ * 19.0f, a = shake_ * shake_;
        const Vec3 right = normalize(cross(camera.forward, camera.up));
        camera.position += (right * gradientNoise(t, 1.5f, 901) + camera.up * gradientNoise(t, 7.5f, 902)) * (0.10f * a);
        camera.forward = normalize(camera.forward + (right * gradientNoise(t, 13.5f, 903) + camera.up * gradientNoise(t, 19.5f, 904)) * (0.022f * a));
    }
    // Horizon roll is limited to two degrees.
    const float target = std::clamp(float(vehicle.lateralAcceleration()) * -0.0024f, -radians(2.0f), radians(2.0f));
    roll_ += (target - roll_) * (snap_ ? 1.0f : damp(3.5f, dt));
    const Vec3 right = normalize(cross(camera.forward, camera.up));
    camera.up = normalize(cross(right, camera.forward) * std::cos(roll_) + right * std::sin(roll_));
    snap_ = false;
    return camera;
}

gfx::Camera CameraRig::chase(const VehiclePose& pose, const Vehicle& vehicle, std::span<const CameraObstacle> cars, float dt) {
    const Vec3 position = toFloat(pose.position);
    const Vec3 forward = toFloat(rotate(pose.orientation, DVec3{0, 0, -1}));
    const Vec3 velocity = toFloat(vehicle.state().velocity);
    const float speed = std::hypot(velocity.x, velocity.z);
    const float carYaw = std::atan2(forward.x, -forward.z);

    // In a slide the camera turns towards the direction of motion: both the car and the corner exit are visible.
    // At low speed, in reverse and while turning round it stays behind the body.
    float wanted = carYaw;
    if (speed > 1.0f) {
        const float slide = wrapAngle(std::atan2(velocity.x, -velocity.z) - carYaw);
        const float follow = 0.62f * smoothstep(5.0f, 15.0f, speed) * (1 - smoothstep(radians(55.0f), radians(100.0f), std::abs(slide)));
        wanted = carYaw + slide * follow;
    }
    // A small lead from the yaw rate opens the inside of the bend.
    const float yawRate = -float(vehicle.state().angularVelocity.y);
    wanted += std::clamp(yawRate * 0.10f, -0.10f, 0.10f) * smoothstep(4.0f, 14.0f, speed);
    yaw_ += wrapAngle(wanted - yaw_) * (snap_ ? 1.0f : damp(lerp(3.2f, 7.0f, smoothstep(2.0f, 28.0f, speed)), dt));

    slope_ += (forward.y - slope_) * (snap_ ? 1.0f : damp(5.0f, dt));
    const Vec3 heading = normalize(Vec3{std::sin(yaw_), slope_ * 0.85f, -std::cos(yaw_)});

    // Acceleration moves the camera back, braking brings it closer.
    const float surge = std::clamp(float(vehicle.bodyPitchAcceleration()) * 0.050f, -0.55f, 0.55f);
    const float wantedDistance = 5.75f + 0.55f * smoothstep(5.0f, 60.0f, speed) + surge;
    const float wantedHeight = position.y + 1.38f + 0.12f * smoothstep(10.0f, 60.0f, speed);
    if (snap_) {
        distance_ = wantedDistance;
        height_ = wantedHeight;
        distanceVelocity_ = heightVelocity_ = 0;
        fov_ = radians(57.0f);
        lookSide_ = 0;
    } else {
        distance_ = spring(distance_, wantedDistance, distanceVelocity_, 6.0f, dt);
        height_ = spring(height_, wantedHeight, heightVelocity_, 11.0f, dt);
        height_ = std::clamp(height_, wantedHeight - 0.35f, wantedHeight + 0.35f);
    }

    const Vec3 target = position + Vec3{0, 0.55f, 0};
    const float allowed = clearDistance(target, -heading, distance_);
    if (allowed < distance_) {
        distance_ = allowed;  // obstacle: move in at once, the spring returns it smoothly
        distanceVelocity_ = 0;
    }
    gfx::Camera camera;
    camera.position = position - heading * distance_;
    camera.position.y = height_ - heading.y * distance_;
    camera.position.y = std::max(camera.position.y, terrain_.height(camera.position.x, camera.position.z) + 0.7f);

    // A car right behind the player is seen from above: the camera rises over its roof and over the line of sight.
    float lift = 0;
    for (const CameraObstacle& car : cars) {
        const Vec3 across{-car.forward.z, 0, car.forward.x};
        const auto outside = [&](const Vec3& p) {
            const Vec3 d = p - car.center;
            return std::max(std::abs(dot(d, car.forward)) - car.halfLength, std::abs(dot(d, across)) - car.halfWidth);
        };
        // Samples of the way from the player to the camera; the last one is the camera itself.
        for (int i = 1; i <= 6; ++i) {
            const float t = lerp(0.42f, 1.0f, float(i - 1) / 5);
            const Vec3 p = lerp(target, camera.position, t);
            const float inside = smoothstep(1.3f, 0.3f, outside(p));
            const float clear = car.roof + (i == 6 ? 0.55f : 0.20f);  // height of the ray over this point
            lift = std::max(lift, inside * std::max(clear - p.y, 0.0f) / t);
        }
    }
    lift_ += (std::min(lift, 1.4f) - lift_) * (snap_ ? 1.0f : damp(lift > lift_ ? 9.0f : 2.5f, dt));
    camera.position.y += lift_;

    // The look-at point moves ahead with speed and slightly sideways into the corner.
    lookSide_ += (std::clamp(yawRate, -1.0f, 1.0f) * 0.55f - lookSide_) * damp(3.0f, dt);
    const Vec3 right{std::cos(yaw_), 0, std::sin(yaw_)};
    const Vec3 look = position + heading * lerp(2.2f, 6.5f, smoothstep(0.0f, 45.0f, speed)) + right * lookSide_ + Vec3{0, 0.62f, 0};
    camera.forward = normalize(look - camera.position);
    const float wantedFov = radians(lerp(57.0f, 69.0f, smoothstep(12.0f, 66.0f, speed)));
    fov_ += (wantedFov - fov_) * damp(2.5f, dt);
    camera.fovY = fov_;
    return camera;
}

gfx::Camera CameraRig::hoodView(const VehiclePose& pose, const Vehicle& vehicle, float dt) {
    gfx::Camera camera;
    const Quat q = toFloat(pose.orientation);
    camera.position = toFloat(pose.position) + rotate(q, Vec3{0, 0.60f, -0.62f});
    const float speed = float(length(vehicle.state().velocity));
    const float side = std::clamp(-float(vehicle.state().angularVelocity.y) * 0.13f, -0.16f, 0.16f) * smoothstep(3.0f, 12.0f, speed);
    lookSide_ += (side - lookSide_) * (snap_ ? 1.0f : damp(5.0f, dt));
    camera.forward = normalize(rotate(q, Vec3{lookSide_, -0.045f, -1}));
    camera.up = rotate(q, Vec3{0, 1, 0});
    const float wantedFov = radians(lerp(60.0f, 74.0f, smoothstep(10.0f, 65.0f, speed)));
    fov_ += (wantedFov - fov_) * (snap_ ? 1.0f : damp(2.5f, dt));
    camera.fovY = fov_;
    // After switching back the chase camera continues from the correct direction.
    const Vec3 forward = rotate(q, Vec3{0, 0, -1});
    yaw_ = std::atan2(forward.x, -forward.z);
    height_ = toFloat(pose.position).y + 1.4f;
    distance_ = 5.8f;
    distanceVelocity_ = heightVelocity_ = 0;
    return camera;
}

float CameraRig::clearDistance(const Vec3& target, const Vec3& direction, float wanted) const {
    const DVec2 from{double(target.x), double(target.z)};
    const DVec2 to{from.x + double(direction.x * (wanted + 0.4f)), from.y + double(direction.z * (wanted + 0.4f))};
    world_.collectWalls((from + to) * 0.5, double(wanted), walls_);
    double nearest = 1;
    for (const std::uint32_t i : walls_) {
        const WallSegment& wall = world_.walls()[i];
        // The camera looks over guardrails and blocks, rock and the gallery obstruct the view.
        if (wall.kind != BarrierKind::Rock && wall.kind != BarrierKind::Gallery) continue;
        const double t = segmentIntersection(from, to, wall.a, wall.b);
        if (t >= 0) nearest = std::min(nearest, t);
    }
    return nearest < 1 ? std::max(float(nearest) * (wanted + 0.4f) - 0.4f, 2.0f) : wanted;
}

}  // namespace kromka
