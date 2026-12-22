// Tyre smoke, dust, stones, water spray and sparks. Everything is born from the contacts of the physics.
#pragma once

#include <vector>

#include "core/random.hpp"
#include "gfx/shader_types.hpp"
#include "sim/simulation.hpp"

namespace kromka {

class ParticleSystem {
public:
    // The numbers match the kinds in shaders/particle.vert.
    enum class Kind : std::uint8_t { Smoke, Dust, Mist, Sheet, Droplet, Stone, Spark };
    static constexpr std::size_t kKinds = 7;
    // Every kind has its own pool, so a cloud of drops never pushes out the smoke of another car.
    static constexpr std::array<std::size_t, kKinds> kCapacity{700, 900, 1400, 2400, 5600, 500, 500};
    static constexpr std::size_t kTotalCapacity = 12000;

    ParticleSystem();
    void clear();
    // Emission of one car during one physics tick. detail falls from 1 to 0 with the distance to the eye.
    void addTick(std::size_t car, const Vehicle& vehicle, float skyVisibility, float detail);
    // Paint against paint: a few sparks where two bodies grind along each other.
    void addTouch(const CarContact& contact, float skyVisibility);
    void update(float dt);
    // Instances from far to near.
    std::span<const gfx::ParticleInstance> build(const Vec3& eye, const Vec3& forward);
    std::size_t count() const;
    std::size_t count(Kind kind) const { return pools_[std::size_t(kind)].size(); }

private:
    struct Particle {
        Vec3 position, velocity, color;
        float radius{}, growth{}, alpha{}, age{}, life{}, rotation{}, spin{}, seed{}, sky{1};
        Vec3 ground{0, -1e9f, 0};  // slopes of the road along x and z, y is its height at the origin of the world
        float floorAt(const Vec3& p) const { return ground.y + ground.x * p.x + ground.z * p.z; }
    };
    struct Wheel {
        std::array<float, kKinds> debt{};  // fractional particles carried over to the next tick
    };

    void emit(Kind kind, const Particle& p);
    // Whole number of particles for this tick at the given rate per second.
    int portion(Wheel& wheel, Kind kind, float rate);
    void spray(Wheel& wheel, const WheelState& w, const Particle& base, const Vec3& carVelocity, const Vec3& outwards, float width, float detail);
    Vec3 jitter(float amount) { return Vec3{rng_.range(-1, 1), rng_.range(-1, 1), rng_.range(-1, 1)} * amount; }

    std::array<std::vector<Particle>, kKinds> pools_;
    std::array<std::array<Wheel, kWheelCount>, kCarCount> wheels_{};
    std::vector<gfx::ParticleInstance> instances_;
    struct Order {
        float depth{};
        std::uint16_t kind{}, index{};
    };
    std::vector<Order> order_;
    Rng rng_{99};
};

}  // namespace kromka
