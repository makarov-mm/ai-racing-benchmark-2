// A race on the screen: the simulation with the camera, marks, particles and the car poses for the renderer.
#pragma once

#include "game/camera.hpp"
#include "game/particles.hpp"
#include "game/skid_marks.hpp"
#include "world/world.hpp"

namespace kromka {

class GameSession {
public:
    GameSession(const Track& track, const CollisionWorld& world, const Terrain& terrain, const WorldData& data, const RaceSetup& setup);

    void restart();                       // new race: marks, particles and physics start clean, the records stay
    void restart(std::uint32_t seed);
    void tick(const TickInput& input);    // one physics step and everything born from its contacts
    void present(float dt, double alpha); // particles, camera, poses; dt = 0 while paused
    gfx::FrameInput frame(std::span<const gfx::HudItem> hud);
    void frameSubmitted() { skids_.consumeDirty(); }
    void graphicsRebuilt();               // the new renderer knows nothing yet: marks, reflections and exposure start over
    void cut() { ++generation_; }         // the picture jumps to another place: exposure and reflections start afresh

    Simulation& simulation() { return simulation_; }
    const Simulation& simulation() const { return simulation_; }
    CameraRig& camera() { return camera_; }
    const SkidMarks& skids() const { return skids_; }
    const ParticleSystem& particles() const { return particles_; }
    // External camera of the benchmark and capture modes; without it the player camera is used.
    void overrideCamera(const std::optional<gfx::Camera>& camera) { override_ = camera; }
    const gfx::Camera& view() const { return view_; }
    const VehiclePose& pose(std::size_t car = Simulation::kPlayer) const { return cars_[car].pose; }
    // Placement for captures; lights and exposure settle at once.
    void place(std::size_t car, double s, double lateral, double speed);

private:
    struct CarVisual {
        VehiclePose pose;
        float sky{1}, headlights{}, brakeGlow{}, reverseGlow{};
        std::uint32_t seenTeleport{};
    };
    void clean();
    void settle(std::size_t car);
    gfx::CarPose carPose(std::size_t car) const;
    float skyAt(const Vec3& p, double s) const;
    void logEvents();

    const Terrain& terrain_;
    const WorldData& data_;
    Simulation simulation_;
    CameraRig camera_;
    SkidMarks skids_;
    ParticleSystem particles_;
    std::vector<CarVisual> cars_;
    std::vector<gfx::CarPose> carPoses_;
    std::vector<CameraObstacle> obstacles_;
    gfx::Camera view_;
    std::optional<gfx::Camera> override_;
    double time_{};
    float frameTime_{};
    std::uint32_t generation_{};      // restarts and teleports of the player: exposure and reflections start afresh
    std::size_t loggedEvents_{};
};

}  // namespace kromka
