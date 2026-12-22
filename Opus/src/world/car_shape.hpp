// Body shape of a car: a series of cross sections with controlled curvature.
// Every design line (width, shoulder, bonnet, roof, radii) is a cubic spline over stations along the car,
// so sections blend with continuous curvature and highlights on the panels do not break.
//
// CarDesign holds all numbers of one model, CarShape evaluates them. Each of the four cars has a design of its own.
// Drawing coordinates: x sideways from the symmetry axis, y height above the road, z backwards; z = 0 is the centre of mass.
#pragma once

#include <functional>
#include <initializer_list>
#include <optional>
#include <span>
#include <vector>

#include "core/math.hpp"
#include "sim/car_models.hpp"
#include "world/mesh.hpp"

namespace kromka {

// Natural cubic spline through the given stations.
class DesignCurve {
public:
    DesignCurve(std::initializer_list<DVec2> stations);
    double operator()(double x) const;

private:
    std::vector<DVec2> knots_;
    std::vector<double> second_;  // second derivatives at the knots
};

// Closed outline in one of the projections: signed distance, negative inside.
class Outline {
public:
    Outline(std::vector<DVec2> points, double rounding = 0, bool smooth = false);
    static Outline circle(DVec2 center, double radius);
    double distance(DVec2 p) const;

private:
    std::vector<DVec2> points_;
    double rounding_{};
};

// Smooth maximum of two distances: the edge between them gets a fillet of about k.
double softMax(double a, double b, double k);

// Signed distance to the edge of an area on the body; the point has x >= 0.
using Feature = std::function<double(const DVec3&)>;

// An outline drawn on one view of the car. The limit cuts off the opposite side: a rear lamp must not appear on the nose.
Feature topView(Outline outline, double minHeight);
Feature sideView(Outline outline, double minAcross);
Feature frontView(Outline outline, double maxZ);
Feature rearView(Outline outline, double minZ);
Feature unionOf(std::vector<Feature> parts);

// What an area of the skin is made of.
enum class Region : std::uint8_t {
    Removed, Paint, Trim, Skirt, Splitter, Insert, Cowl, Seam, Glass, Headlight, TailLight, Intake, Vent, Plate, ReverseLamp, Underbody, Count
};

// Recess or seam: rounded edge, wall and floor.
struct Recess {
    double roll{0.003};
    double depth{0.01};
    std::optional<DVec3> direction;     // by default inwards along the normal
    std::optional<Color> wall;          // by default the colour of the neighbouring panel
    std::optional<Color> bottom;
    float innerLight{0.25f};            // shading at the bottom
    float edgeLight{1};                 // edge shading: kills glints on tight radii
    std::optional<Color> edge;          // edge colour when it does not continue the panel
};

struct Area {
    Region region{};
    Feature edge;
    std::optional<Recess> recess;  // replaces the usual recess of the region
};
struct SeamLine {
    Feature edge;
    bool rightOnly{};              // the filler cap exists on one side
};

// Range along the car with soft ends.
struct Reach {
    double from{}, to{}, soft{0.075};
};

struct CarDesign {
    CarId id{};
    Vec3 paint;  // linear colour of the metallic base coat
    double centerHeight{}, frontAxle{}, rearAxle{}, axleHeight{}, archRadius{0.392};
    double fanFrom{-1.50}, fanTo{1.70};  // between them the skin unrolls with rays across the axis, beyond them with a fan

    // Design lines over the length of the car
    DesignCurve deck, halfWidth, shoulder, shoulderRadius, frontCrest, rearCrest, bottom, crease;
    DesignCurve roof, cabinWidth, belt, axisHeight;
    DesignCurve noseProfile, tailProfile;  // z over the height
    double profileTop{1.10};               // height up to which the tail profile is drawn

    // Ends: curvature in plan and edge fillets
    double noseRound{0.47}, nosePower{2.7}, tailRound{0.27}, tailPower{3.1};
    double noseFillet{0.016}, tailFillet{0.0085};
    // Wings and decks
    double frontCrestFrom{-2.3}, frontCrestX{0.735}, frontCrestWidth{0.140}, rearCrestX{0.760}, rearCrestWidth{0.150}, rearCrestFrom{0.45};
    double ducktail{0.036}, ducktailFrom{1.96}, ducktailTo{2.40};
    double ridge{0.013}, ridgeNose{0.225}, ridgeScreen{0.365}, ridgeStart{-2.0}, ridgeLength{1.1};  // bonnet pressing
    Reach ridgeReach{-1.97, -0.70, 0.045};
    // Sides
    double hollow{0.024}, hollowHeight{0.455}, hollowWidth{0.125}, creaseDepth{0.0125}, flange{0.013}, sill{0.020}, sillTop{0.246};
    Reach hollowReach{-0.74, 0.70, 0.075}, creaseReach{-0.80, 0.98, 0.075}, sillReach{-0.93, 0.98, 0.018};
    double tumbleLow{0.46}, tumbleHigh{1.6}, waist{0.115};
    // Cabin
    double roofCrown{0.150}, screenWrap{0.60}, rearWrap{0.42}, lean{0.50}, leanCurve{0.42}, leanFrom{0.85}, roofEdge{0.021}, cabinFloor{0.60};
    DVec2 screenWrapReach{-0.35, 0.55}, rearWrapReach{0.40, 1.20};

    std::vector<Area> areas;      // the first match wins
    std::vector<SeamLine> seams;
    Feature glassSplit;           // black pillar inside the side glazing
    double glassTrim{0.013};      // black glass surround
    double liningFrom{-0.62}, liningTo{1.66};  // extent of the visible roof lining
};

class CarShape {
public:
    explicit CarShape(const CarDesign& design) : d_(design) {}
    const CarDesign& design() const { return d_; }

    double field(const DVec3& p) const;    // negative inside the body; x is taken by absolute value
    DVec3 normal(const DVec3& p) const;    // outwards, for x >= 0
    // Surface point by parameters: section angle -pi/2..pi/2 and position along the car 0..kAlong.
    static constexpr double kAlong = 3.0;
    DVec3 surface(DVec2 uv) const;
    // First intersection of a ray coming from outside; returns the distance or -1.
    double hit(const DVec3& origin, const DVec3& direction, double reach) const;
    double occlusion(const DVec3& p, const DVec3& n) const;
    double lowerField(const DVec3& p) const { return lowerBody(std::abs(p.x), p.y, p.z); }  // without the cabin
    // Edges where the top and sides turn into the ends: zero at the middle of the fillet, one at its scale.
    double noseEdge(const DVec3& p) const;
    double tailEdge(const DVec3& p) const;
    double arch(const DVec3& p) const;  // wheel openings

private:
    struct Faces {
        double body, nose, tail;
    };
    Faces faces(const DVec3& p) const;
    double deckHeight(double x, double z) const;
    double sideWidth(double y, double z) const;
    double lowerBody(double x, double y, double z) const;
    double cabin(double x, double y, double z) const;

    const CarDesign& d_;
};

}  // namespace kromka
