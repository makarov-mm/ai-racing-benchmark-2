#include "game/particles.hpp"

#include <functional>

namespace kromka {
namespace {

constexpr Vec3 kWind{0.9f, 0.05f, 0.5f};
static_assert(std::ranges::fold_left(ParticleSystem::kCapacity, std::size_t{0}, std::plus{}) == ParticleSystem::kTotalCapacity);

}  // namespace

ParticleSystem::ParticleSystem() {
    for (std::size_t k = 0; k < kKinds; ++k) pools_[k].reserve(kCapacity[k]);
    instances_.reserve(kTotalCapacity);
    order_.reserve(kTotalCapacity);
}

void ParticleSystem::clear() {
    for (std::vector<Particle>& pool : pools_) pool.clear();
    wheels_ = {};
    rng_ = Rng(99);
}

std::size_t ParticleSystem::count() const {
    std::size_t sum = 0;
    for (const std::vector<Particle>& pool : pools_) sum += pool.size();
    return sum;
}

void ParticleSystem::emit(Kind kind, const Particle& p) {
    std::vector<Particle>& pool = pools_[std::size_t(kind)];
    if (pool.size() < kCapacity[std::size_t(kind)]) {
        pool.push_back(p);
        return;
    }
    // The pool is full: replace the oldest of several random particles.
    std::size_t oldest = 0;
    float worst = -1;
    for (int i = 0; i < 6; ++i) {
        const auto k = std::size_t(rng_.index(int(pool.size())));
        const float age = pool[k].age / pool[k].life;
        if (age > worst) {
            worst = age;
            oldest = k;
        }
    }
    pool[oldest] = p;
}

int ParticleSystem::portion(Wheel& wheel, Kind kind, float rate) {
    float& debt = wheel.debt[std::size_t(kind)];
    debt = rate > 0 ? debt + rate * float(kPhysicsStep) : 0;
    const int whole = int(debt);
    debt -= float(whole);
    return whole;
}

void ParticleSystem::addTick(std::size_t car, const Vehicle& vehicle, float sky, float detail) {
    const Vec3 carVelocity = toFloat(vehicle.state().velocity);
    const Vec3 right = toFloat(rotate(vehicle.state().orientation, DVec3{1, 0, 0}));
    const float amount = lerp(0.35f, 1.0f, saturate(detail));
    for (std::size_t i = 0; i < kWheelCount; ++i) {
        const WheelState& w = vehicle.state().wheels[i];
        Wheel& wheel = wheels_[car][i];
        if (!w.contact || detail <= 0) {
            wheel = {};
            continue;
        }
        const Vec3 point = toFloat(w.point), up = toFloat(w.normal), slide = toFloat(w.slipVelocity);
        const float sliding = float(length(w.slipVelocity)), rolling = float(length(w.patchVelocity));
        const float load = saturate(float(w.load / vehicle.config().nominalLoad)), wet = float(w.wetness);
        const Vec3 rubberVelocity = carVelocity - slide;  // speed of the tyre surface at the road
        const bool hard = w.surface == Surface::Asphalt || w.surface == Surface::Concrete || w.surface == Surface::Kerb;
        const auto width = float(i < 2 ? vehicle.config().front.tyreWidth : vehicle.config().rear.tyreWidth);

        Particle base;
        base.sky = sky;
        base.ground = {-up.x / up.y, 0, -up.z / up.y};
        base.ground.y = point.y - base.ground.x * point.x - base.ground.z * point.z;

        // Rubber smokes only on a dry surface: a film of water cools the contact patch.
        const float heat = hard ? smoothstep(1.4f, 4.2f, float(w.slipIntensity)) * smoothstep(2.0f, 9.0f, sliding) * load * smoothstep(0.35f, 0.05f, wet) : 0.0f;
        for (int n = portion(wheel, Kind::Smoke, heat * 58.0f * amount); n > 0; --n) {
            Particle p = base;
            p.position = point + up * 0.06f + jitter(0.07f);
            p.velocity = carVelocity * 0.20f - slide * 0.10f + up * rng_.range(0.3f, 1.0f) + jitter(0.45f);
            p.color = Vec3{0.76f, 0.77f, 0.79f};
            p.radius = rng_.range(0.10f, 0.19f);
            p.growth = rng_.range(0.7f, 1.4f);
            p.alpha = rng_.range(0.12f, 0.24f) * (0.40f + 0.60f * heat);
            p.life = rng_.range(0.9f, 1.9f);
            p.rotation = rng_.range(0, 6.28f);
            p.spin = rng_.range(-0.7f, 0.7f);
            p.seed = rng_.unit();
            emit(Kind::Smoke, p);
        }

        if (hard) {
            spray(wheel, w, base, carVelocity, right * (i % 2 == 0 ? -1.0f : 1.0f), width, amount);
            continue;
        }
        const bool gravel = w.surface == Surface::Gravel;
        const float loose = (smoothstep(3.0f, 24.0f, rolling) * 26.0f + smoothstep(1.0f, 8.0f, sliding) * 60.0f) * load * amount;
        for (int n = portion(wheel, Kind::Stone, loose * (gravel ? 0.45f : 0.22f)); n > 0; --n) {
            Particle p = base;
            p.position = point + up * 0.05f + jitter(0.09f);
            p.velocity = carVelocity * rng_.range(0.4f, 0.9f) - rubberVelocity * 0.12f + up * rng_.range(1.2f, 4.2f) + jitter(1.2f);
            p.color = gravel ? Vec3{0.42f, 0.37f, 0.30f} * rng_.range(0.6f, 1.2f) : Vec3{0.12f, 0.13f, 0.05f};
            p.radius = rng_.range(0.007f, 0.022f);
            p.alpha = 1;
            p.life = rng_.range(0.5f, 1.2f);
            p.seed = rng_.unit();
            emit(Kind::Stone, p);
        }
        for (int n = portion(wheel, Kind::Dust, loose * (gravel ? 0.55f : 0.78f)); n > 0; --n) {
            Particle p = base;
            p.position = point + up * 0.05f + jitter(0.09f);
            p.velocity = carVelocity * 0.30f + up * rng_.range(0.4f, 1.5f) + jitter(0.8f);
            p.color = gravel ? Vec3{0.60f, 0.51f, 0.39f} : Vec3{0.36f, 0.31f, 0.20f};
            p.radius = rng_.range(0.16f, 0.32f);
            p.growth = rng_.range(1.0f, 1.9f);
            p.alpha = rng_.range(0.09f, 0.20f);
            p.life = rng_.range(0.9f, 2.0f);
            p.rotation = rng_.range(0, 6.28f);
            p.spin = rng_.range(-0.6f, 0.6f);
            p.seed = rng_.unit();
            emit(Kind::Dust, p);
        }
    }

    // Sparks: only metal against metal or stone with noticeable sliding.
    for (const ImpactEvent& e : vehicle.impacts()) {
        const float slide = float(length(e.slide));
        if (slide < 7 || e.impulse < 60 || detail <= 0) continue;
        const float strength = saturate(float(e.impulse) / 2500.0f) * smoothstep(7.0f, 25.0f, slide);
        const int count = std::min(int(1 + strength * 22 * amount + rng_.unit()), 22);
        for (int k = 0; k < count; ++k) {
            Particle p;
            p.sky = sky;
            p.position = toFloat(e.point) + Vec3{0, rng_.range(-0.15f, 0.20f), 0} + toFloat(e.normal) * 0.03f;
            p.velocity = toFloat(e.slide) * rng_.range(0.35f, 1.0f) + toFloat(e.normal) * rng_.range(0.4f, 4.2f) + Vec3{0, rng_.range(-0.4f, 4.0f), 0} + jitter(1.6f);
            p.color = Vec3{30.0f, 13.0f, 4.0f} * rng_.range(0.5f, 1.4f);
            p.radius = rng_.range(0.0035f, 0.0085f);
            p.alpha = 1;
            p.life = rng_.range(0.22f, 0.85f);
            p.seed = rng_.unit();
            p.ground.y = toFloat(vehicle.state().position).y - 0.45f;
            emit(Kind::Spark, p);
        }
    }
}

void ParticleSystem::spray(Wheel& wheel, const WheelState& w, const Particle& base, const Vec3& carVelocity, const Vec3& outwards, float width, float detail) {
    // Litres per second pushed aside by the tread; saturated asphalt without standing water still gives a little mist.
    const auto rolling = float(length(w.patchVelocity)), depth = float(w.waterDepth);
    const float load = smoothstep(200.0f, 2400.0f, float(w.load));
    const float moist = 0.00012f * smoothstep(0.55f, 1.0f, float(w.wetness));
    const float displaced = (depth + moist) * width * rolling * 1000.0f * load;
    // A sliding or locked tyre ploughs: it pushes more water in front of it than a rolling one.
    const float plough = 1 + 0.6f * smoothstep(1.0f, 4.0f, float(w.slipIntensity));
    const float strength = (1 - std::exp(-displaced * plough / 30.0f)) * smoothstep(1.2f, 7.0f, rolling);
    if (strength < 0.004f) {
        wheel.debt[std::size_t(Kind::Droplet)] = wheel.debt[std::size_t(Kind::Sheet)] = wheel.debt[std::size_t(Kind::Mist)] = 0;
        return;
    }
    const Vec3 point = toFloat(w.point), up = toFloat(w.normal), slide = toFloat(w.slipVelocity);
    // Everything is laid out along the motion of the contact patch, so reversing throws the water the other way.
    const Vec3 travel = normalize(toFloat(w.patchVelocity), {0, 0, -1}), side = normalize(cross(travel, up), {1, 0, 0});
    const float outward = dot(side, outwards) >= 0 ? 1.0f : -1.0f;
    const float reach = std::min(rolling, 45.0f);
    // Particles are born all along the way that the wheel has covered during the tick: at speed the curtain stays closed.
    const auto along = [&] { return travel * (-rng_.unit() * rolling * float(kPhysicsStep)); };

    // Larger drops: a low fan to both sides, mostly outwards because the floor of the car is in the way, and a tail behind the wheel.
    for (int n = portion(wheel, Kind::Droplet, strength * smoothstep(2.0f, 20.0f, rolling) * 620.0f * detail); n > 0; --n) {
        Particle p = base;
        const bool fan = rng_.chance(0.58f);
        const float s = rng_.chance(0.78f) ? outward : -outward;
        p.position = point + along() + side * (s * width * (fan ? 0.5f : rng_.range(0.0f, 0.5f))) + up * rng_.range(0.02f, 0.07f);
        if (fan) p.velocity = carVelocity * rng_.range(0.30f, 0.66f) + side * (s * rng_.range(0.07f, 0.20f) * reach) + up * (rng_.range(0.02f, 0.085f) * reach + 0.3f) - slide * 0.15f + jitter(0.5f);
        else p.velocity = carVelocity * rng_.range(0.20f, 0.55f) + side * (s * rng_.range(0.0f, 0.05f) * reach) + up * (rng_.range(0.04f, 0.15f) * reach + 0.3f) - slide * 0.10f + jitter(0.5f);
        p.color = Vec3{0.90f, 0.94f, 1.0f};
        p.radius = (fan ? rng_.range(0.0030f, 0.0085f) : rng_.range(0.0020f, 0.0055f));
        const float body = rng_.unit();
        p.alpha = 0.10f + 0.60f * body * body;  // many faint drops, few that stand out
        p.life = rng_.range(0.40f, 1.0f);
        p.seed = rng_.unit();
        emit(Kind::Droplet, p);
    }
    // Sheets: thin curtains that leave the shoulder of the tyre sideways and its tread backwards, stretch and tear into drops.
    for (int n = portion(wheel, Kind::Sheet, strength * smoothstep(4.0f, 22.0f, rolling) * 190.0f * detail); n > 0; --n) {
        Particle p = base;
        const bool fan = rng_.chance(0.55f);
        const float rise = fan ? rng_.range(0.020f, 0.070f) : rng_.range(0.035f, 0.125f);
        p.position = point + along() + side * ((fan ? outward * 0.5f : rng_.range(-0.45f, 0.45f)) * width) + up * rng_.range(0.03f, 0.09f);
        p.velocity = carVelocity * (fan ? rng_.range(0.40f, 0.72f) : rng_.range(0.26f, 0.55f)) + up * (rise * reach + 0.25f) +
                     side * (outward * (fan ? rng_.range(0.07f, 0.17f) : rng_.range(-0.02f, 0.03f)) * reach) + jitter(0.35f);
        p.color = Vec3{0.84f, 0.89f, 0.95f};
        p.radius = rng_.range(0.05f, 0.11f);
        p.growth = rng_.range(0.45f, 1.05f);
        p.alpha = rng_.range(0.16f, 0.36f) * (0.40f + 0.60f * strength);
        p.life = fan ? rng_.range(0.22f, 0.45f) : rng_.range(0.28f, 0.60f);
        p.seed = rng_.unit();
        emit(Kind::Sheet, p);
    }
    // Fine mist that rises behind the car and hangs in its wake for a moment.
    for (int n = portion(wheel, Kind::Mist, strength * smoothstep(8.0f, 32.0f, rolling) * 80.0f * detail); n > 0; --n) {
        Particle p = base;
        p.position = point + along() - travel * rng_.range(0.1f, 0.6f) + side * (outward * rng_.range(-0.2f, 0.35f)) + up * rng_.range(0.12f, 0.45f) + jitter(0.12f);
        p.velocity = carVelocity * rng_.range(0.30f, 0.62f) + up * rng_.range(0.5f, 2.4f) + side * (outward * rng_.range(-0.3f, 1.6f)) + jitter(0.7f);
        p.color = Vec3{0.80f, 0.85f, 0.90f};
        p.radius = rng_.range(0.18f, 0.34f);
        p.growth = rng_.range(1.1f, 2.1f);
        p.alpha = rng_.range(0.06f, 0.14f) * (0.35f + 0.65f * strength);
        p.life = rng_.range(0.8f, 1.9f);
        p.rotation = rng_.range(0, 6.28f);
        p.spin = rng_.range(-0.5f, 0.5f);
        p.seed = rng_.unit();
        emit(Kind::Mist, p);
    }
}

void ParticleSystem::addTouch(const CarContact& contact, float sky) {
    const auto slide = float(length(contact.slide));
    if (slide < 5 || contact.impulse < 250) return;
    const int count = std::min(int(float(contact.impulse) / 700.0f + rng_.unit()), 6);
    for (int k = 0; k < count; ++k) {
        Particle p;
        p.sky = sky;
        p.position = toFloat(contact.point) + jitter(0.06f);
        p.velocity = toFloat(contact.slide) * rng_.range(-0.4f, 0.8f) + Vec3{0, rng_.range(0.3f, 3.0f), 0} + jitter(1.2f);
        p.color = Vec3{26.0f, 12.0f, 4.0f} * rng_.range(0.4f, 1.0f);
        p.radius = rng_.range(0.0030f, 0.0065f);
        p.alpha = 1;
        p.life = rng_.range(0.15f, 0.5f);
        p.seed = rng_.unit();
        p.ground.y = toFloat(contact.point).y - 0.6f;
        emit(Kind::Spark, p);
    }
}

void ParticleSystem::update(float dt) {
    if (dt <= 0) return;
    for (std::size_t k = 0; k < kKinds; ++k) {
        const auto kind = Kind(k);
        std::vector<Particle>& pool = pools_[k];
        const bool cloud = kind == Kind::Smoke || kind == Kind::Dust || kind == Kind::Mist;
        const float drag = kind == Kind::Smoke ? 1.9f : kind == Kind::Dust ? 2.4f : 2.8f;
        const float lift = kind == Kind::Smoke ? 0.35f : kind == Kind::Dust ? -0.25f : -0.55f;
        for (std::size_t i = 0; i < pool.size();) {
            Particle& p = pool[i];
            p.age += dt;
            if (p.age >= p.life) {
                p = pool.back();
                pool.pop_back();
                continue;
            }
            if (cloud) {
                // A cloud slows down in the air, is picked up by the wind and expands.
                p.velocity += (kWind - p.velocity) * damp(drag, dt);
                p.velocity.y += lift * dt;
                p.radius += p.growth * dt / (1 + p.age * 1.4f);
                p.rotation += p.spin * dt;
            } else {
                // Small drops lose their speed first: drag grows with the ratio of surface to mass.
                const float resistance = kind == Kind::Droplet ? 0.0045f / p.radius : kind == Kind::Sheet ? 2.6f : 0.5f;
                p.velocity.y -= 9.81f * dt;
                p.velocity *= std::exp(-resistance * dt);
                p.radius += p.growth * dt;
                const float floor = p.floorAt(p.position);
                if (p.position.y < floor && p.velocity.y < 0) {
                    p.position.y = floor;
                    p.velocity = {p.velocity.x * 0.5f, -p.velocity.y * 0.35f, p.velocity.z * 0.5f};
                    if (kind == Kind::Droplet) p.age = std::max(p.age, p.life * 0.9f);  // the drop splashes and is gone
                }
            }
            p.position += p.velocity * dt;
            ++i;
        }
    }
}

std::span<const gfx::ParticleInstance> ParticleSystem::build(const Vec3& eye, const Vec3& forward) {
    order_.clear();
    for (std::size_t k = 0; k < kKinds; ++k)
        for (std::size_t i = 0; i < pools_[k].size(); ++i) {
            const float depth = dot(pools_[k][i].position - eye, forward);
            if (depth > 0.2f && depth < 260) order_.push_back({depth, std::uint16_t(k), std::uint16_t(i)});
        }
    std::ranges::sort(order_, std::greater{}, &Order::depth);
    instances_.clear();
    for (const Order& o : order_) {
        const auto kind = Kind(o.kind);
        const Particle& p = pools_[o.kind][o.index];
        const float t = p.age / p.life;
        float fade = 1 - smoothstep(0.6f, 1.0f, t);
        if (kind == Kind::Smoke || kind == Kind::Dust || kind == Kind::Mist) fade = smoothstep(0.0f, 0.10f, t) * sq(1 - t);
        if (kind == Kind::Sheet) fade = smoothstep(0.0f, 0.08f, t) * (1 - t);
        // Clouds close to the eye turn thin instead of covering the road.
        if (kind == Kind::Mist || kind == Kind::Sheet) fade *= lerp(0.35f, 1.0f, smoothstep(2.0f, 7.0f, o.depth));
        Vec3 color = p.color;
        if (kind == Kind::Spark) color = lerp(color, color * Vec3{0.8f, 0.25f, 0.05f}, t) * (1 - t);
        instances_.push_back({{p.position, p.radius}, {color, p.alpha * fade}, {p.velocity, float(o.kind)}, {p.rotation, p.seed, p.sky, t}});
    }
    return instances_;
}

}  // namespace kromka
