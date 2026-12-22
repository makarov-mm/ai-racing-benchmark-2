#include "game/skid_marks.hpp"

namespace kromka {

SkidMarks::SkidMarks(const CollisionWorld& world) : world_(world), vertices_(std::size_t(gfx::kSkidCapacity) * 4) {
    for (std::uint32_t first = 0; first < gfx::kSkidCapacity; first += kBlockSize) blocks_.push_back({first, 0, {}});
}

void SkidMarks::clear() {
    head_ = 0;
    for (gfx::SkidView::Block& b : blocks_) {
        b.count = 0;
        b.bounds = {};
    }
    dirty_.clear();
    strips_ = {};
}

void SkidMarks::breakStrips(std::size_t car) { strips_[car] = {}; }

gfx::SkidView SkidMarks::view() const { return {vertices_, dirty_, blocks_, float(head_), float(gfx::kSkidCapacity)}; }

void SkidMarks::addTick(std::size_t car, const Vehicle& vehicle, double time) {
    const auto clock = float(std::fmod(time, 4096.0));
    for (std::size_t i = 0; i < kWheelCount; ++i) {
        const WheelState& w = vehicle.state().wheels[i];
        const double width = i < 2 ? vehicle.config().front.tyreWidth : vehicle.config().rear.tyreWidth;
        const bool hard = w.contact && (w.surface == Surface::Asphalt || w.surface == Surface::Concrete);
        const double rolling = length(w.patchVelocity), load = std::clamp(w.load / vehicle.config().nominalLoad, 0.0, 1.4);

        // Rubber is laid beyond the grip peak; load and sliding speed strengthen the mark. A film of water carries it away.
        Trace rubber{Kind::Rubber, 0, 26, 16, 0.16, 0};
        if (hard) {
            rubber.target = smoothstep(1.02, 3.2, w.slipIntensity) * smoothstep(0.35, 3.0, length(w.slipVelocity)) * std::clamp(load, 0.25, 1.15);
            rubber.target *= lerp(1.0, 0.12, w.wetness);
        }
        const DVec3 direction = normalize(rejectFrom(w.patchVelocity, w.normal), {0, 0, -1});
        const DVec3 wheelway = normalize(rejectFrom(w.patchVelocity - w.slipVelocity, w.normal), direction);
        const double straight = std::abs(dot(direction, wheelway));
        // In a sideways slide the length of the contact patch works instead of the tyre width.
        rubber.halfWidth = 0.5 * (width * 0.86 * straight + 0.15 * std::sqrt(std::max(1 - straight * straight, 0.0)));

        // A soaked tread prints on dry asphalt until the water is used up.
        Trace print{Kind::Print, 0, 60, 60, 0.34, 0.5 * width * 0.84};
        if (hard && w.waterDepth < 0.0002) print.target = smoothstep(0.06, 0.75, w.tread) * (1 - smoothstep(0.35, 0.8, w.wetness)) * smoothstep(0.1, 0.5, load);
        // Rolling through standing water leaves a short wake.
        Trace wake{Kind::Wake, 0, 60, 40, 0.30, 0.70};
        if (hard) wake.target = smoothstep(0.0004, 0.0030, w.waterDepth) * smoothstep(0.3, 5.0, rolling) * smoothstep(0.05, 0.4, load);

        for (const Trace& trace : {rubber, print, wake}) updateStrip(strips_[car][i][std::size_t(trace.kind)], w, trace, clock);
    }
}

void SkidMarks::updateStrip(Strip& strip, const WheelState& wheel, const Trace& trace, float time) {
    const bool broken = trace.target <= 0 && !wheel.contact;
    const bool changed = strip.active && wheel.surface != strip.surface;
    strip.intensity += (trace.target - strip.intensity) * damp(trace.target > strip.intensity ? trace.rise : trace.fall, kPhysicsStep);
    if (broken || changed || strip.intensity < 0.035) {
        if (strip.active && !broken && !changed) append(strip, trace.kind, strip.left, strip.right, 0, strip.along, time);
        strip.active = false;
        if (broken || changed) strip.intensity = 0;
        return;
    }

    const DVec3 motion = strip.active ? wheel.point - strip.lastPoint : wheel.patchVelocity * kPhysicsStep;
    const double moved = length(motion);
    if (strip.active && moved < trace.step) return;
    if (moved < 1e-4) return;
    // The section is perpendicular to the motion of the contact patch.
    const DVec3 direction = normalize(rejectFrom(motion, wheel.normal), {0, 0, -1});
    const DVec3 across = normalize(cross(direction, wheel.normal)) * trace.halfWidth;
    if (!strip.active) {
        const Edge left = project(wheel.point - across), right = project(wheel.point + across);
        strip = {true, strip.intensity, wheel.point, left.position, right.position, 0, strip.along, time, wheel.surface};
        return;
    }
    // A long step at speed is subdivided so the strip follows the bends of the surface.
    const int pieces = std::clamp(int(std::ceil(moved / 0.45)), 1, 6);
    const DVec3 from = strip.lastPoint;
    const float startValue = strip.lastValue;
    for (int k = 1; k <= pieces; ++k) {
        const double t = double(k) / pieces;
        const DVec3 p = from + motion * t;
        const Edge left = project(p - across), right = project(p + across);
        float value = lerp(startValue, float(strip.intensity), float(t));
        if (!left.hard && !right.hard) value = 0;
        const float along = strip.along + float(moved / pieces);
        append(strip, trace.kind, left.position, right.position, value, along, time);
        strip.left = left.position;
        strip.right = right.position;
        strip.lastValue = value;
        strip.along = along;
        strip.born = time;
    }
    strip.lastPoint = wheel.point;
}

SkidMarks::Edge SkidMarks::project(const DVec3& p) const {
    if (const auto hit = world_.raycast(p + DVec3{0, 0.4, 0}, {0, -1, 0}, 1.0))
        return {toFloat(hit->point) + Vec3{0, 0.004f, 0}, hit->surface == Surface::Asphalt || hit->surface == Surface::Concrete};
    return {toFloat(p), false};
}

void SkidMarks::append(const Strip& strip, Kind kind, const Vec3& left, const Vec3& right, float value, float along, float time) {
    const auto slot = std::uint32_t(head_ % gfx::kSkidCapacity);
    const float serial = float(++head_), base = 8192.0f * float(kind);
    const float from = kind == Kind::Rubber ? 0 : base + strip.born, to = kind == Kind::Rubber ? 0 : base + time;
    SkidVertex* v = &vertices_[std::size_t(slot) * 4];
    v[0] = {{strip.left, strip.lastValue}, {strip.along, -1, serial, from}};
    v[1] = {{strip.right, strip.lastValue}, {strip.along, 1, serial, from}};
    v[2] = {{left, value}, {along, -1, serial, to}};
    v[3] = {{right, value}, {along, 1, serial, to}};

    gfx::SkidView::Block& block = blocks_[slot / kBlockSize];
    const std::uint32_t inside = slot % kBlockSize;
    block.count = std::max(block.count, inside + 1);
    for (int i = 0; i < 4; ++i) block.bounds.add(v[i].position.xyz());
    if (inside == kBlockSize - 1) {
        // The block is fully rewritten: the bounds of the old marks are no longer needed.
        block.bounds = {};
        for (std::uint32_t i = 0; i < kBlockSize * 4; ++i) block.bounds.add(vertices_[std::size_t(block.firstSegment) * 4 + i].position.xyz());
    }
    if (!dirty_.empty() && dirty_.back().first + dirty_.back().second == slot) ++dirty_.back().second;
    else dirty_.emplace_back(slot, 1u);
}

}  // namespace kromka
