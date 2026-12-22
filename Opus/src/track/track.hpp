// The Kromka track: the single source of road geometry.
// This class supplies the visible surface, physics contacts, barriers,
// markings, minimap, checkpoint gates, recovery points and the racing line.
#pragma once

#include <span>
#include <string_view>
#include <vector>

#include "core/math.hpp"

namespace kromka {

enum class Surface : std::uint8_t { Asphalt, Kerb, Gravel, Grass, Concrete };
inline constexpr std::size_t kSurfaceCount = 5;

enum class Side : std::uint8_t { Left, Right };
constexpr double sideSign(Side side) { return side == Side::Left ? -1.0 : 1.0; }

enum class BarrierKind : std::uint8_t { Guardrail, ConcreteBlocks, StoneWall, Rock, Gallery };

// Track cross section at the given distance s from the start line.
struct TrackFrame {
    DVec3 position;       // road axis
    DVec3 tangent;        // unit vector along the driving direction including the grade
    DVec3 right;          // horizontal unit vector to the right
    DVec3 up;             // road normal including grade and banking
    double curvature{};   // 1/m in plan, plus means a right-hand corner
    double grade{};       // dy/ds
    double bank{};        // rad, plus means the right edge is lower
    double halfWidth{};   // m, half of the asphalt width
};

// Layout of one verge: distances are measured outwards from the asphalt edge.
struct SideProfile {
    BarrierKind barrier{BarrierKind::Guardrail};
    double barrierOffset{2.0};
    double kerb{};   // 0 means no kerb, 1 means full height
    double drain{};  // 0 means no gutter, 1 means full depth
};

struct TrackCoord {
    double s{};        // along the axis, [0, length)
    double lateral{};  // across, plus means right
};

struct Gate {
    double s{};
    DVec3 center;
    DVec3 forward;  // horizontal counting direction
    DVec3 right;
    double left{}, rightExtent{};  // half-widths up to the barriers
};

class Track {
public:
    static constexpr double kKerbWidth = 0.95;
    static constexpr double kShoulderWidth = 1.5;
    static constexpr double kDrainStart = 1.55;
    static constexpr double kDrainWidth = 0.7;
    static constexpr double kDrainDepth = 0.13;
    static constexpr double kGalleryFrom = 1130.0;
    static constexpr double kGalleryTo = 1270.0;
    static constexpr double kGalleryClearHeight = 5.4;
    static constexpr double kArchS = 3.0;
    static constexpr double kGridS = -14.0;
    static constexpr std::size_t kGateCount = 32;

    Track();

    double length() const { return length_; }
    double step() const { return step_; }
    std::size_t sampleCount() const { return frames_.size(); }
    const TrackFrame& sample(std::size_t i) const { return frames_[i % frames_.size()]; }
    TrackFrame frame(double s) const;
    SideProfile sideProfile(Side side, double s) const;

    // Surface height relative to the axis within the cross section.
    double profileHeight(double s, double lateral) const;
    DVec3 surfacePoint(double s, double lateral) const;
    DVec3 surfaceNormal(double s, double lateral) const;
    Surface surfaceAt(double s, double lateral) const;

    // Projection of a point onto the axis: global and local near a known s.
    TrackCoord project(const DVec3& p) const;
    TrackCoord project(const DVec3& p, double hintS) const;

    double racingLine(double s) const;                 // lateral offset of the racing line
    double racingCurvature(double s) const;            // curvature of the racing line
    std::string_view sectorName(double s) const;
    std::span<const Gate> gates() const { return gates_; }

    double hairpinEntry() const { return hairpinEntry_; }  // braking distances are measured to this point
    double hairpinApex() const { return hairpinApex_; }
    bool insideGallery(double s) const { return s > kGalleryFrom && s < kGalleryTo; }

private:
    struct SideArrays {
        std::vector<BarrierKind> barrier;
        std::vector<double> barrierOffset, kerb, drain;
    };

    double lerpSamples(const std::vector<double>& values, double s) const;
    const SideArrays& sideArrays(Side side) const { return sides_[std::size_t(side)]; }

    void buildCenterline();
    void buildSides();
    void buildRacingLine();
    void buildGates();

    double length_{}, step_{};
    double hairpinEntry_{}, hairpinApex_{};
    std::vector<TrackFrame> frames_;
    std::array<SideArrays, 2> sides_;
    std::vector<double> racingLine_, racingCurvature_;
    std::vector<Gate> gates_;
};

}  // namespace kromka
