// Sosna GT, the green car: long bonnet, cabin far back, a roof that runs down to the tail, two round lamps on each side.
#include "world/car_parts.hpp"

namespace kromka {
namespace {

enum AreaIndex : std::size_t { Screen, SideWindow, RearGlass, Lamp, RoundLamps, Grille, LowerIntake, CornerIntake };

constexpr std::array<Vec2, 2> kTailLamps{Vec2{0.545f, 0.742f}, Vec2{0.735f, 0.734f}};
constexpr float kLampRadius = 0.068f;

CarDesign design() {
    CarDesign d{
        .id = CarId::Sosna,
        .paint = {0.004f, 0.135f, 0.052f},  // emerald
        .centerHeight = 0.48,
        .frontAxle = -1.40,
        .rearAxle = 1.40,
        .axleHeight = 0.345,
        .archRadius = 0.396,
        .fanFrom = -1.62,
        .fanTo = 1.75,
        .deck = {{-2.34, 0.640}, {-2.10, 0.735}, {-1.75, 0.800}, {-1.40, 0.838}, {-1.00, 0.868}, {-0.60, 0.888}, {-0.10, 0.902}, {0.60, 0.914}, {1.30, 0.922}, {1.90, 0.914}, {2.45, 0.880}},
        .halfWidth = {{-2.34, 0.780}, {-2.05, 0.862}, {-1.75, 0.908}, {-1.40, 0.930}, {-1.00, 0.912}, {-0.50, 0.888}, {0.10, 0.880}, {0.60, 0.892}, {1.05, 0.924}, {1.40, 0.944}, {1.80, 0.930}, {2.15, 0.890}, {2.45, 0.832}},
        .shoulder = {{-2.34, 0.600}, {-2.05, 0.690}, {-1.75, 0.746}, {-1.40, 0.778}, {-1.00, 0.798}, {-0.40, 0.818}, {0.30, 0.838}, {0.90, 0.862}, {1.40, 0.884}, {1.90, 0.876}, {2.45, 0.836}},
        .shoulderRadius = {{-2.34, 0.034}, {-1.40, 0.034}, {-0.50, 0.024}, {0.30, 0.020}, {1.00, 0.026}, {1.40, 0.036}, {2.45, 0.036}},
        .frontCrest = {{-2.50, 0.000}, {-2.10, 0.012}, {-1.60, 0.030}, {-1.20, 0.030}, {-0.70, 0.018}, {-0.20, 0.006}, {0.10, 0.000}, {0.40, 0.000}},
        .rearCrest = {{0.30, 0.000}, {0.90, 0.010}, {1.30, 0.034}, {1.65, 0.036}, {2.00, 0.018}, {2.45, 0.004}},
        .bottom = {{-2.34, 0.185}, {-1.80, 0.160}, {0.00, 0.152}, {1.40, 0.158}, {1.90, 0.195}, {2.20, 0.245}, {2.45, 0.300}},
        .crease = {{-1.20, 0.640}, {-0.40, 0.655}, {0.40, 0.680}, {1.10, 0.715}, {1.80, 0.750}},
        .roof = {{-1.10, 0.560}, {-0.70, 0.790}, {-0.40, 0.955}, {-0.12, 1.092}, {0.10, 1.182}, {0.32, 1.246}, {0.55, 1.282}, {0.80, 1.286}, {1.05, 1.262}, {1.35, 1.202}, {1.65, 1.120}, {1.95, 1.024}, {2.20, 0.936}, {2.45, 0.840}},
        .cabinWidth = {{-0.80, 0.730}, {-0.30, 0.764}, {0.20, 0.782}, {0.60, 0.784}, {1.00, 0.764}, {1.40, 0.706}, {1.80, 0.616}, {2.15, 0.520}, {2.45, 0.430}},
        .belt = {{-0.80, 0.010}, {0.30, 0.010}, {0.90, 0.016}, {1.40, 0.034}, {1.90, 0.030}, {2.45, 0.016}},
        .axisHeight = {{-1.80, 0.46}, {-0.90, 0.56}, {0.00, 0.62}, {0.90, 0.64}, {1.90, 0.62}},
        .noseProfile = {{0.05, -2.110}, {0.20, -2.180}, {0.34, -2.215}, {0.48, -2.240}, {0.60, -2.252}, {0.70, -2.232}, {0.80, -2.130}, {0.95, -1.900}},
        .tailProfile = {{0.10, 2.150}, {0.26, 2.270}, {0.40, 2.365}, {0.54, 2.405}, {0.68, 2.412}, {0.80, 2.396}, {0.90, 2.372}, {1.00, 2.340}, {1.10, 2.300}},
        .noseRound = 0.34,
        .nosePower = 2.4,
        .tailRound = 0.30,
        .tailPower = 2.7,
        .noseFillet = 0.022,
        .tailFillet = 0.018,
        .frontCrestFrom = -2.5,
        .frontCrestX = 0.700,
        .rearCrestX = 0.770,
        .rearCrestFrom = 0.60,
        .ducktail = 0.014,
        .ducktailFrom = 2.05,
        .ducktailTo = 2.42,
        .ridge = 0.022,  // power dome over the engine
        .ridgeNose = 0.200,
        .ridgeScreen = 0.300,
        .ridgeStart = -2.0,
        .ridgeLength = 1.4,
        .ridgeReach = {-1.96, -0.46, 0.090},
        .hollow = 0.018,
        .hollowHeight = 0.470,
        .hollowWidth = 0.150,
        .creaseDepth = 0.0085,
        .flange = 0.011,
        .sill = 0.014,
        .sillTop = 0.262,
        .hollowReach = {-0.90, 0.90, 0.090},
        .creaseReach = {-0.92, 1.02, 0.090},
        .sillReach = {-0.98, 0.98, 0.018},
        .waist = 0.120,
        .roofCrown = 0.165,
        .screenWrap = 0.55,
        .rearWrap = 0.30,
        .lean = 0.52,
        .leanCurve = 0.46,
        .leanFrom = 0.88,
        .cabinFloor = 0.62,
        .screenWrapReach = {-0.05, 0.85},
        .rearWrapReach = {0.75, 1.55},
        .liningFrom = -0.35,
        .liningTo = 2.05,
    };
    const Outline screen{{{0, -0.560}, {0.20, -0.543}, {0.36, -0.495}, {0.50, -0.415}, {0.60, -0.312}, {0.675, -0.200}, {0.725, -0.095}, {0.714, 0.000}, {0.680, 0.090}, {0.640, 0.180}, {0.600, 0.265}, {0.565, 0.340}, {0.30, 0.300}, {0, 0.286}, {-0.30, 0.300}, {-0.36, -0.495}, {-0.20, -0.543}}, 0.004, true};
    // The quarter window tapers to a point above the rear axle.
    const Outline sideWindow{{{0.000, 0.916}, {0.090, 0.976}, {0.190, 1.040}, {0.300, 1.096}, {0.430, 1.138}, {0.620, 1.162}, {0.860, 1.160}, {1.100, 1.128}, {1.320, 1.072}, {1.500, 1.006}, {1.480, 0.984}, {1.260, 0.966}, {0.950, 0.944}, {0.600, 0.926}, {0.250, 0.914}, {0.050, 0.908}}, 0.004, true};
    const Outline rearGlass{{{0, 1.120}, {0.30, 1.108}, {0.470, 1.092}, {0.520, 1.240}, {0.520, 1.520}, {0.480, 1.800}, {0.400, 1.960}, {0.22, 2.010}, {0, 2.022}, {-0.22, 2.010}, {-0.30, 1.108}}, 0.012, true};
    const Outline grille{{{0, 0.392}, {0.300, 0.394}, {0.420, 0.420}, {0.462, 0.482}, {0.430, 0.556}, {0.320, 0.592}, {0, 0.600}, {-0.320, 0.592}, {-0.300, 0.394}}, 0.004, true};
    const Outline lowerIntake{{{0, 0.232}, {0.42, 0.236}, {0.470, 0.272}, {0.430, 0.318}, {0, 0.324}, {-0.43, 0.318}, {-0.47, 0.272}, {-0.42, 0.236}}, 0.008};
    const Outline cornerIntake{{{0.590, 0.262}, {0.760, 0.284}, {0.790, 0.340}, {0.740, 0.392}, {0.600, 0.372}}, 0.010, true};
    const Outline gill{{{-0.905, 0.560}, {-0.870, 0.548}, {-0.820, 0.690}, {-0.845, 0.704}}, 0.004};
    const Outline plate{{{-0.274, 0.522}, {0.274, 0.522}, {0.284, 0.664}, {-0.284, 0.664}}, 0.012};
    const Outline reverseLamp{{{0.420, 0.452}, {0.560, 0.456}, {0.566, 0.476}, {0.426, 0.474}}, 0.002};
    const Outline door{{{-0.420, 0.296}, {0.640, 0.296}, {0.800, 0.480}, {0.850, 0.720}, {0.850, 0.980}, {0.500, 0.970}, {0.150, 0.940}, {0.050, 0.900}, {-0.060, 0.872}, {-0.200, 0.868}, {-0.380, 0.900}, {-0.450, 0.660}}, 0.032, true};
    const Outline bonnet{{{0, -2.120}, {0.30, -2.095}, {0.48, -2.010}, {0.560, -1.860}, {0.600, -1.400}, {0.640, -0.900}, {0.680, -0.330}, {0.590, -0.400}, {0.480, -0.500}, {0.340, -0.575}, {0.170, -0.618}, {0, -0.632}, {-0.17, -0.618}, {-0.34, -0.575}, {-0.48, -2.010}, {-0.30, -2.095}}, 0.006, true};
    const Outline tailgate{{{0, 1.050}, {0.36, 1.036}, {0.530, 1.060}, {0.580, 1.300}, {0.580, 1.800}, {0.560, 2.080}, {0.480, 2.230}, {0, 2.280}, {-0.480, 2.230}, {-0.36, 1.036}}, 0.014, true};

    const Color black = carColor(CarMaterial::GlossBlack);
    d.areas.resize(8);
    d.areas[Screen] = {Region::Glass, topView(screen, 0.72), {}};
    d.areas[SideWindow] = {Region::Glass, sideView(sideWindow, 0.45), {}};
    d.areas[RearGlass] = {Region::Glass, topView(rearGlass, 0.80), {}};
    d.areas[Lamp] = {Region::Headlight, frontView(Outline::circle({0.655, 0.655}, 0.088), -1.55), {}};
    d.areas[RoundLamps] = {Region::TailLight,
                           unionOf({rearView(Outline::circle({double(kTailLamps[0].x), double(kTailLamps[0].y)}, double(kLampRadius)), 1.9), rearView(Outline::circle({double(kTailLamps[1].x), double(kTailLamps[1].y)}, double(kLampRadius)), 1.9)}),
                           Recess{0.0040, 0.042, normalize(DVec3{-0.15, 0, -1}), black, black, 0.35f}};
    d.areas[Grille] = {Region::Intake, frontView(grille, -1.8), {}};
    d.areas[LowerIntake] = {Region::Intake, frontView(lowerIntake, -1.8), {}};
    d.areas[CornerIntake] = {Region::Intake, frontView(cornerIntake, -1.7), {}};
    for (const double shift : {0.0, 0.065, 0.130}) d.areas.push_back({Region::Vent, [edge = sideView(gill, 0.60), shift](const DVec3& p) { return edge({p.x, p.y, p.z - shift}); }, {}});
    d.areas.push_back({Region::Plate, rearView(plate, 2.0), {}});
    d.areas.push_back({Region::ReverseLamp, rearView(reverseLamp, 2.0), {}});
    d.areas.push_back({Region::Insert, [](const DVec3& p) { return std::max(softMax(p.y - 0.352, std::abs(p.x) - 0.640, 0.020), 1.95 - p.z); }, {}});
    d.areas.push_back({Region::Skirt, [](const DVec3& p) { return std::max({p.y - 0.262, -0.98 - p.z, p.z - 0.98}); }, {}});
    d.areas.push_back({Region::Splitter, [](const DVec3& p) { return std::max(p.y - 0.216, p.z + 1.72); }, {}});
    d.areas.push_back({Region::Cowl, [bonnet](const DVec3& p) {
                           const double x = std::abs(p.x);
                           return std::max({x - 0.680 - 0.17 * (p.z + 0.33), 0.72 - p.y, -bonnet.distance({x, p.z}) + 0.004, p.z + 0.14, -0.66 - p.z});
                       }, {}});
    d.glassSplit = [side = sideView(sideWindow, 0.45)](const DVec3& p) { return std::max(std::abs(p.z - 0.880 - 0.26 * (p.y - 0.94)) - 0.016, side(p)); };
    d.seams = {
        {sideView(door, 0.60)},
        {topView(bonnet, 0.60)},
        {topView(tailgate, 0.80)},
        {[](const DVec3& p) { return std::max(p.y - 0.618 - 0.06 * std::max(p.z + 2.10, 0.0), p.z + 1.62); }},
        {[](const DVec3& p) { return std::max(p.y - 0.500, 1.55 - p.z); }},
        {[](const DVec3& p) { return std::max(std::hypot(p.z - 1.28, p.y - 0.815) - 0.062, 0.60 - std::abs(p.x)); }, true},
    };
    return d;
}

void parts(CarToolkit& kit) {
    MeshBuilder& b = kit.mesh();
    const std::vector<Area>& areas = kit.design().areas;
    const float down = float(kit.design().centerHeight);

    // Small chin and slim sills: a road car, not a racer.
    kit.material(CarMaterial::Plastic);
    constexpr std::array lip{Vec2{-0.10f, 0.004f}, Vec2{-0.10f, -0.010f}, Vec2{0.012f, -0.010f}, Vec2{0.018f, -0.002f}, Vec2{0.012f, 0.006f}};
    std::vector<Vec3> path;
    const int across = kit.segments(34);
    for (int i = across; i >= -across; --i) {
        const float x = 0.840f * std::sin(float(i) / float(across) * kPi<float> / 2);
        path.push_back({x, 0.186f, kit.frontZ(x, 0.206f)});
    }
    kit.blade(path, lip, false);
    // Bright strip along the sills
    kit.material(CarMaterial::Metal, {0.85f, 0.86f, 0.88f});
    for (const float side : {-1.0f, 1.0f}) {
        constexpr std::array strip{Vec2{-0.010f, 0.006f}, Vec2{-0.010f, -0.006f}, Vec2{0.006f, -0.005f}, Vec2{0.007f, 0.004f}};
        std::vector<Vec3> line;
        const int steps = kit.segments(24);
        for (int i = 0; i <= steps; ++i) {
            const float z = lerp(-0.92f, 0.92f, float(i) / float(steps));
            line.push_back({side * kit.sideX(0.276f, z), 0.276f, z});
        }
        if (side < 0) std::ranges::reverse(line);
        kit.blade(line, strip, true);
    }

    // Oval grille with a bright frame and horizontal bars.
    b.ao = 0.8f;
    kit.slats(-0.46f, 0.46f, 0.400f, 0.592f, 5, 0.026f, false, areas[Grille].edge);
    kit.slats(-0.47f, 0.47f, 0.236f, 0.320f, 3, 0.040f, false, areas[LowerIntake].edge);
    for (const float side : {-1.0f, 1.0f}) kit.slats(side * 0.58f, side * 0.80f, 0.270f, 0.390f, 3, 0.040f, false, areas[CornerIntake].edge);
    b.ao = 1;
    kit.material(CarMaterial::Metal, {0.90f, 0.91f, 0.93f});
    std::vector<Vec3> ringPath;
    const int ringSteps = kit.segments(72);
    for (int i = 0; i <= ringSteps; ++i) {
        const float a = 2 * kPi<float> * float(i) / float(ringSteps), c = std::cos(a), s = std::sin(a);
        const float x = 0.458f * std::copysign(std::pow(std::abs(c), 0.72f), c), y = 0.496f + 0.106f * std::copysign(std::pow(std::abs(s), 0.72f), s);
        ringPath.push_back({x, y, kit.frontZ(std::abs(x), y) + 0.002f});
    }
    b.tube(ringPath, 0.0060f, kit.segments(8));

    // One large round headlamp per side: a lens, a ring of daytime light and a bright bezel.
    const auto ringOnNose = [&](float side, Vec2 center, float radius, float tube, float depth, bool rear) {
        std::vector<Vec3> circle;
        const int steps = kit.segments(40);
        for (int i = 0; i <= steps; ++i) {
            const float a = 2 * kPi<float> * float(i) / float(steps), x = center.x + radius * std::cos(a), y = center.y + radius * std::sin(a);
            circle.push_back({side * x, y, rear ? kit.rearZ(x, y) - depth : kit.frontZ(x, y) + depth});
        }
        b.tube(circle, tube, kit.segments(8));
    };
    for (std::size_t i = 0; i < 2; ++i) {
        const float side = i == 0 ? -1.0f : 1.0f;
        kit.projector(side, 0.655f, 0.655f, 0.036f, 0.050f);
        kit.material(CarMaterial::Running);
        ringOnNose(side, {0.655f, 0.655f}, 0.068f, 0.0046f, 0.018f, false);
        kit.material(CarMaterial::Metal, {0.88f, 0.89f, 0.92f});
        ringOnNose(side, {0.655f, 0.655f}, 0.089f, 0.0048f, 0.000f, false);
        kit.out().headlights[i] = Vec3{side * 0.655f, 0.655f - down, kit.frontZ(0.655f, 0.655f) - 0.02f};

        // Paired round tail lamps: a glowing ring with a bright core.
        for (const Vec2 c : kTailLamps) {
            kit.material(CarMaterial::Tail);
            ringOnNose(side, c, 0.048f, 0.0095f, 0.014f, true);
            const float z = kit.rearZ(c.x, c.y);
            kit.frame({side * c.x, c.y, z - 0.026f}, Quat::axisAngle({1, 0, 0}, kPi<float> / 2));
            b.lathe(std::array{Vec2{0.026f, 0.0f}, Vec2{0.022f, 0.008f}, Vec2{0.012f, 0.012f}, Vec2{0.0f, 0.013f}}, kit.segments(24), 1.5f);
            kit.frame();
            kit.material(CarMaterial::Metal, {0.80f, 0.81f, 0.84f});
            ringOnNose(side, c, kLampRadius + 0.001f, 0.0042f, 0.000f, true);
        }
        kit.out().tailLights[i] = Vec3{side * 0.64f, 0.738f - down, kit.rearZ(0.64f, 0.738f) + 0.03f};
        kit.material(CarMaterial::Tail, {0.6f, 0.6f, 0.6f});
        b.beveledBox({side * 0.700f, 0.440f, kit.rearZ(0.700f, 0.440f) - 0.002f}, {0.042f, 0.008f, 0.006f}, 0.002f);
        // Twin oval pipes at each corner
        for (const float offset : {0.390f, 0.500f}) kit.tailpipe(side * offset, 0.262f, 0.0470f, 2.08f, 2.345f);
    }
    kit.material(CarMaterial::Tail);
    b.beveledBox({0, kit.topY(0, 1.115f) - 0.010f, 1.118f}, {0.120f, 0.005f, 0.006f}, 0.002f);

    // Slim lip that ends the falling roof line
    kit.paint();
    constexpr std::array profile{Vec2{-0.090f, 0.0f}, Vec2{0.006f, -0.004f}, Vec2{0.018f, 0.012f}, Vec2{0.014f, 0.022f}, Vec2{0.002f, 0.020f}, Vec2{-0.04f, 0.008f}};
    path.clear();
    const int lipSteps = kit.segments(26);
    for (int i = lipSteps; i >= -lipSteps; --i) {
        const float x = 0.640f * float(i) / float(lipSteps), crest = kit.topY(x, 2.16f), z = kit.rearZ(x, crest - 0.012f) - 0.075f;
        path.push_back({x, kit.topY(x, z) + 0.001f, z});
    }
    kit.blade(path, profile, true);

    kit.plates(0.592f, -0.02f, 0.350f, -0.06f, 0.654f);
    kit.mirrors({{0.785f, kit.topY(0.785f, -0.085f) - 0.012f, -0.085f}, {0.975f, 0.965f, -0.080f}, 0.092f, 0.062f});
    kit.handles(0.752f, 0.560f, 0.740f);
    constexpr std::array spans{std::pair{0.09f, 0.58f}, std::pair{-0.50f, -0.01f}};
    kit.wipers(spans, -0.480f, -0.445f, -0.530f, 0.50f);
    kit.material(CarMaterial::Metal, {0.92f, 0.92f, 0.94f});
    kit.letteringOnTail("SOSNA", 0, 0.812f, 0.026f, 0.030f);
    kit.letteringOnTail("GT", -0.60f, 0.560f, 0.028f, 0.012f);
    kit.wheelWells(0.43f, 0.50f, 0.86f);
}

}  // namespace

CarRecipe sosnaRecipe() {
    WheelDesign wheels;
    wheels.radius = 0.345f;
    wheels.rim = 0.2500f;
    wheels.width = {0.235f, 0.270f};
    wheels.style = SpokeStyle::Mesh;
    wheels.face = {1.35f, 1.36f, 1.38f};  // bright silver
    wheels.barrel = {0.42f, 0.42f, 0.44f};
    wheels.caliper = {0.10f, 0.10f, 0.11f};
    return {design(), wheels, {0.300f, 0.010f, 1.0f, {0.36f, 0.25f, 0.14f}, true, -0.770f}, SignId::PlateGreen, &parts};
}

}  // namespace kromka
