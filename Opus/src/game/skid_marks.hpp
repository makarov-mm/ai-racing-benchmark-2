// Strips along the tyre paths in one ring buffer: rubber on the asphalt, prints of wet tyres and wakes in standing water.
#pragma once

#include <vector>

#include "gfx/renderer.hpp"
#include "sim/simulation.hpp"

namespace kromka {

class SkidMarks {
public:
    explicit SkidMarks(const CollisionWorld& world);

    void clear();
    void breakStrips(std::size_t car);  // recovery, teleport
    // time is the clock of the renderer: prints and wakes fade with it and stand still in a pause.
    void addTick(std::size_t car, const Vehicle& vehicle, double time);
    gfx::SkidView view() const;
    void consumeDirty() { dirty_.clear(); }
    void uploadAgain() { dirty_.assign(1, {0u, count()}); }  // a new graphics device starts with an empty buffer
    std::uint32_t count() const { return std::uint32_t(std::min<std::uint64_t>(head_, gfx::kSkidCapacity)); }

private:
    enum class Kind : std::uint8_t { Rubber, Print, Wake };
    static constexpr std::size_t kKinds = 3;
    static constexpr std::uint32_t kBlockSize = 512;

    struct Strip {
        bool active{};
        double intensity{};
        DVec3 lastPoint;
        Vec3 left, right;       // edges of the last section
        float lastValue{};
        float along{};
        float born{};
        Surface surface{Surface::Asphalt};
    };
    struct Edge {
        Vec3 position;
        bool hard{};
    };
    // What a wheel leaves behind during this tick.
    struct Trace {
        Kind kind{};
        double target{};        // wanted intensity, 0 ends the strip
        double rise{}, fall{};  // 1/s
        double step{};          // m between sections
        double halfWidth{};
    };

    void updateStrip(Strip& strip, const WheelState& wheel, const Trace& trace, float time);
    Edge project(const DVec3& p) const;
    void append(const Strip& strip, Kind kind, const Vec3& left, const Vec3& right, float value, float along, float time);

    const CollisionWorld& world_;
    std::array<std::array<std::array<Strip, kKinds>, kWheelCount>, kCarCount> strips_;
    std::vector<SkidVertex> vertices_;
    std::vector<gfx::SkidView::Block> blocks_;
    std::vector<std::pair<std::uint32_t, std::uint32_t>> dirty_;
    std::uint64_t head_{};
};

}  // namespace kromka
