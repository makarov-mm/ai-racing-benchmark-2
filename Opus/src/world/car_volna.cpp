// Volna R, the blue car: low and wide, engine behind the seats, short nose, one thin line of light at the back.
#include "world/car_parts.hpp"

namespace kromka {
namespace {

enum AreaIndex : std::size_t { Screen, SideWindow, EngineGlass, Lamp, LightBar, NoseIntake, CornerIntake, FlankIntake, MeshPanel };

CarDesign design() {
    CarDesign d{
        .id = CarId::Volna,
        .paint = {0.010f, 0.066f, 0.40f},  // metallic cobalt
        .centerHeight = 0.44,
        .frontAxle = -1.38,
        .rearAxle = 1.27,
        .axleHeight = 0.34,
        .archRadius = 0.382,
        .fanFrom = -1.62,
        .fanTo = 1.52,
        .deck = {{-2.36, 0.430}, {-2.15, 0.525}, {-1.85, 0.612}, {-1.38, 0.706}, {-1.00, 0.762}, {-0.55, 0.810}, {0.00, 0.852}, {0.60, 0.880}, {1.20, 0.892}, {1.70, 0.886}, {2.15, 0.872}},
        .halfWidth = {{-2.36, 0.850}, {-2.05, 0.930}, {-1.70, 0.966}, {-1.38, 0.974}, {-1.00, 0.955}, {-0.45, 0.930}, {0.05, 0.930}, {0.45, 0.950}, {0.85, 0.976}, {1.27, 0.988}, {1.70, 0.980}, {2.15, 0.950}},
        .shoulder = {{-2.36, 0.400}, {-2.05, 0.555}, {-1.70, 0.694}, {-1.38, 0.750}, {-1.00, 0.744}, {-0.40, 0.728}, {0.10, 0.742}, {0.60, 0.790}, {1.00, 0.822}, {1.27, 0.834}, {1.70, 0.834}, {2.15, 0.820}},
        .shoulderRadius = {{-2.36, 0.028}, {-1.38, 0.030}, {-0.50, 0.022}, {0.30, 0.018}, {1.00, 0.030}, {1.40, 0.036}, {2.15, 0.024}},
        .frontCrest = {{-2.50, 0.000}, {-2.05, 0.030}, {-1.62, 0.056}, {-1.25, 0.058}, {-0.90, 0.036}, {-0.45, 0.008}, {0.00, 0.000}, {0.40, 0.000}},
        .rearCrest = {{0.10, 0.000}, {0.50, 0.010}, {0.90, 0.044}, {1.25, 0.060}, {1.65, 0.046}, {2.00, 0.020}, {2.25, 0.010}},
        .bottom = {{-2.36, 0.120}, {-1.80, 0.112}, {0.00, 0.112}, {1.20, 0.120}, {1.60, 0.170}, {1.90, 0.270}, {2.15, 0.360}},
        .crease = {{-1.10, 0.560}, {-0.40, 0.585}, {0.30, 0.640}, {0.80, 0.700}, {1.60, 0.780}},
        .roof = {{-1.70, 0.420}, {-1.30, 0.640}, {-1.00, 0.808}, {-0.70, 0.955}, {-0.42, 1.062}, {-0.18, 1.116}, {0.05, 1.138}, {0.28, 1.130}, {0.55, 1.092}, {0.85, 1.036}, {1.15, 0.976}, {1.45, 0.914}, {1.80, 0.836}, {2.15, 0.750}},
        .cabinWidth = {{-1.30, 0.720}, {-0.80, 0.762}, {-0.30, 0.776}, {0.10, 0.770}, {0.45, 0.735}, {0.80, 0.670}, {1.20, 0.580}, {1.60, 0.490}, {2.15, 0.390}},
        .belt = {{-1.30, 0.010}, {0.00, 0.011}, {0.50, 0.020}, {1.00, 0.034}, {1.50, 0.026}, {2.15, 0.014}},
        .axisHeight = {{-1.80, 0.32}, {-1.20, 0.40}, {-0.50, 0.50}, {0.20, 0.54}, {1.00, 0.55}, {1.70, 0.55}},
        .noseProfile = {{0.05, -2.250}, {0.14, -2.300}, {0.24, -2.320}, {0.34, -2.305}, {0.43, -2.250}, {0.52, -2.130}, {0.62, -1.930}, {0.80, -1.560}},
        .tailProfile = {{0.10, 1.840}, {0.26, 1.950}, {0.40, 2.050}, {0.54, 2.095}, {0.68, 2.105}, {0.78, 2.090}, {0.86, 2.100}, {0.95, 2.135}, {1.10, 2.180}},
        .noseRound = 0.40,
        .nosePower = 2.5,
        .tailRound = 0.20,
        .tailPower = 3.4,
        .noseFillet = 0.020,
        .frontCrestFrom = -2.5,
        .frontCrestX = 0.770,
        .frontCrestWidth = 0.170,
        .rearCrestX = 0.800,
        .rearCrestWidth = 0.170,
        .rearCrestFrom = 0.25,
        .ducktail = 0.030,
        .ducktailFrom = 1.70,
        .ducktailTo = 2.12,
        .ridge = 0.016,
        .ridgeNose = 0.120,
        .ridgeScreen = 0.460,
        .ridgeStart = -2.15,
        .ridgeLength = 1.05,
        .ridgeReach = {-2.12, -1.00, 0.050},
        .hollow = 0.034,
        .hollowHeight = 0.400,
        .hollowWidth = 0.140,
        .creaseDepth = 0.018,
        .flange = 0.012,
        .sill = 0.026,
        .sillTop = 0.205,
        .hollowReach = {-0.86, 0.62, 0.080},
        .creaseReach = {-0.92, 0.70, 0.080},
        .sillReach = {-0.98, 0.86, 0.018},
        .waist = 0.105,
        .roofCrown = 0.130,
        .screenWrap = 0.66,
        .rearWrap = 0.36,
        .lean = 0.62,
        .leanCurve = 0.60,
        .leanFrom = 0.80,
        .cabinFloor = 0.52,
        .screenWrapReach = {-0.60, 0.25},
        .rearWrapReach = {0.20, 1.00},
        .glassTrim = 0.015,
        .liningFrom = -1.00,
        .liningTo = 0.60,
    };
    const Outline screen{{{0, -1.170}, {0.20, -1.150}, {0.36, -1.092}, {0.50, -0.998}, {0.60, -0.880}, {0.668, -0.760}, {0.708, -0.655}, {0.700, -0.565}, {0.668, -0.470}, {0.625, -0.375}, {0.582, -0.285}, {0.545, -0.215}, {0.30, -0.262}, {0, -0.282}, {-0.30, -0.262}, {-0.36, -1.092}, {-0.20, -1.150}}, 0.004, true};
    const Outline sideWindow{{{-0.560, 0.812}, {-0.460, 0.872}, {-0.340, 0.936}, {-0.200, 0.990}, {-0.050, 1.020}, {0.110, 1.026}, {0.270, 1.006}, {0.410, 0.966}, {0.510, 0.916}, {0.490, 0.884}, {0.330, 0.856}, {0.080, 0.838}, {-0.200, 0.822}, {-0.440, 0.808}}, 0.004, true};
    const Outline engineGlass{{{0, 0.420}, {0.28, 0.412}, {0.420, 0.405}, {0.415, 0.600}, {0.370, 0.800}, {0.310, 0.960}, {0.20, 1.000}, {0, 1.012}, {-0.20, 1.000}, {-0.28, 0.412}}, 0.010, true};
    const Outline lamp{{{0.500, 0.505}, {0.620, 0.508}, {0.740, 0.530}, {0.830, 0.562}, {0.880, 0.600}, {0.855, 0.612}, {0.760, 0.588}, {0.640, 0.556}, {0.520, 0.530}}, 0.003, true};
    const Outline lightBar{{{0, 0.7560}, {0.45, 0.7550}, {0.700, 0.7500}, {0.860, 0.7400}, {0.955, 0.7280}, {0.955, 0.7680}, {0.860, 0.7780}, {0.700, 0.7860}, {0.45, 0.7900}, {0, 0.7905}, {-0.45, 0.7900}, {-0.45, 0.7550}}, 0.002, true};
    const Outline noseIntake{{{0, 0.150}, {0.36, 0.152}, {0.440, 0.190}, {0.360, 0.262}, {0, 0.272}, {-0.36, 0.262}, {-0.44, 0.190}, {-0.36, 0.152}}, 0.008};
    const Outline cornerIntake{{{0.530, 0.170}, {0.800, 0.190}, {0.865, 0.300}, {0.800, 0.408}, {0.640, 0.372}, {0.560, 0.290}}, 0.012};
    const Outline flankIntake{{{0.585, 0.420}, {0.660, 0.360}, {0.780, 0.372}, {0.838, 0.470}, {0.876, 0.590}, {0.930, 0.690}, {0.860, 0.735}, {0.735, 0.700}, {0.650, 0.600}}, 0.008, true};
    const Outline meshPanel{{{0, 0.430}, {0.70, 0.430}, {0.880, 0.520}, {0.880, 0.660}, {0.80, 0.700}, {0, 0.706}, {-0.70, 0.706}, {-0.70, 0.430}}, 0.012};
    const Outline door{{{-0.620, 0.245}, {0.330, 0.245}, {0.470, 0.400}, {0.520, 0.600}, {0.500, 0.760}, {0.440, 0.850}, {0.100, 0.826}, {-0.300, 0.812}, {-0.500, 0.800}, {-0.610, 0.770}, {-0.680, 0.560}}, 0.030, true};
    const Outline frunk{{{0, -2.120}, {0.26, -2.095}, {0.42, -2.010}, {0.520, -1.860}, {0.580, -1.500}, {0.640, -1.100}, {0.660, -0.900}, {0.560, -1.020}, {0.440, -1.130}, {0.280, -1.215}, {0, -1.245}, {-0.28, -1.215}, {-0.42, -2.010}, {-0.26, -2.095}}, 0.006, true};
    const Outline outlet{{{0.130, -1.760}, {0.330, -1.690}, {0.395, -1.590}, {0.330, -1.600}, {0.150, -1.665}}, 0.006, true};
    const Outline engineLid{{{0, 0.355}, {0.36, 0.350}, {0.500, 0.380}, {0.560, 0.700}, {0.600, 1.200}, {0.660, 1.720}, {0.50, 1.800}, {0, 1.815}, {-0.50, 1.800}, {-0.36, 0.350}}, 0.010, true};

    const Color plastic = carColor(CarMaterial::Plastic), dark = carColor(CarMaterial::Cabin), black = carColor(CarMaterial::GlossBlack);
    d.areas.resize(9);
    d.areas[Screen] = {Region::Glass, topView(screen, 0.62), {}};
    d.areas[SideWindow] = {Region::Glass, sideView(sideWindow, 0.42), {}};
    d.areas[EngineGlass] = {Region::Glass, topView(engineGlass, 0.70), {}};
    d.areas[Lamp] = {Region::Headlight, frontView(lamp, -1.50), {}};
    d.areas[LightBar] = {Region::TailLight, rearView(lightBar, 1.70), {}};
    d.areas[NoseIntake] = {Region::Intake, frontView(noseIntake, -1.7), {}};
    d.areas[CornerIntake] = {Region::Intake, frontView(cornerIntake, -1.7), {}};
    // Air for the engine: the opening behind the door leads inwards and backwards.
    d.areas[FlankIntake] = {Region::Intake, sideView(flankIntake, 0.55), Recess{0.0100, 0.105, normalize(DVec3{-0.92, 0, 0.40}), black, dark, 0.06f}};
    d.areas[MeshPanel] = {Region::Insert, rearView(meshPanel, 1.70), Recess{0.0060, 0.045, DVec3{0, 0, -1}, plastic, dark, 0.30f}};
    // The air from the nose leaves through two slits in the bonnet.
    d.areas.push_back({Region::Vent, topView(outlet, 0.42), Recess{0.0060, 0.045, normalize(DVec3{0, -0.75, -0.66}), black, dark, 0.10f}});
    d.areas.push_back({Region::Skirt, [](const DVec3& p) { return std::max({p.y - 0.205, -0.98 - p.z, p.z - 0.86}); }, {}});
    d.areas.push_back({Region::Splitter, [](const DVec3& p) { return std::max(p.y - 0.142, p.z + 1.72); }, {}});
    d.areas.push_back({Region::Insert, [](const DVec3& p) { return std::max(softMax(p.y - 0.400, std::abs(p.x) - 0.800, 0.014), 1.62 - p.z); }, {}});  // dark diffuser
    d.areas.push_back({Region::Cowl, [frunk](const DVec3& p) {
                           const double x = std::abs(p.x);
                           return std::max({x - 0.655 - 0.15 * (p.z + 0.90), 0.62 - p.y, -frunk.distance({x, p.z}) + 0.004, p.z + 0.70, -1.27 - p.z});
                       }, {}});
    d.seams = {
        {sideView(door, 0.60)},
        {topView(frunk, 0.42)},
        {topView(engineLid, 0.80)},
        {[](const DVec3& p) { return std::max(p.y - 0.470 - 0.12 * std::max(p.z + 2.05, 0.0), p.z + 1.62); }},
        {[](const DVec3& p) { return std::max(std::hypot(p.z + 1.02, p.y - 0.640) - 0.058, 0.60 - std::abs(p.x)); }, true},
    };
    return d;
}

void parts(CarToolkit& kit) {
    MeshBuilder& b = kit.mesh();
    const std::vector<Area>& areas = kit.design().areas;

    // Front splitter with two steps, long side blades.
    kit.material(CarMaterial::Carbon);
    constexpr std::array lip{Vec2{-0.14f, 0.004f}, Vec2{-0.14f, -0.010f}, Vec2{0.040f, -0.010f}, Vec2{0.048f, -0.004f}, Vec2{0.046f, 0.003f}, Vec2{0.036f, 0.007f}};
    std::vector<Vec3> path;
    const int across = kit.segments(34);
    for (int i = across; i >= -across; --i) {
        const float x = 0.915f * std::sin(float(i) / float(across) * kPi<float> / 2);
        path.push_back({x, 0.118f, kit.frontZ(x, 0.138f)});
    }
    kit.blade(path, lip, false);
    for (const float side : {-1.0f, 1.0f}) {
        constexpr std::array sill{Vec2{-0.05f, 0.005f}, Vec2{-0.05f, -0.009f}, Vec2{0.034f, -0.009f}, Vec2{0.046f, 0.010f}, Vec2{0.040f, 0.014f}, Vec2{0.026f, 0.004f}};
        std::vector<Vec3> line;
        const int steps = kit.segments(24);
        for (int i = 0; i <= steps; ++i) {
            const float z = lerp(-0.93f, 0.82f, float(i) / float(steps));
            line.push_back({side * kit.sideX(0.160f, z), 0.122f, z});
        }
        if (side < 0) std::ranges::reverse(line);
        kit.blade(line, sill, true);
        for (const float y : {0.235f, 0.300f}) b.beveledBox({side * 0.800f, y, kit.frontZ(0.80f, y) + 0.020f}, {0.070f, 0.004f, 0.030f}, 0.002f);  // flaps in the corner intakes
    }

    // Tall diffuser with six strakes and two round pipes in the middle.
    kit.material(CarMaterial::Plastic);
    constexpr std::array finTop{Vec3{0.8f, 0.215f, 1.62f}, Vec3{1.0f, 0.385f, 2.030f}, Vec3{0.6f, 0.390f, 2.090f}}, finBottom{Vec3{0.8f, 0.145f, 1.62f}, Vec3{1.0f, 0.256f, 1.990f}, Vec3{0.6f, 0.292f, 2.070f}};
    for (const float x : {-0.62f, -0.44f, -0.26f, 0.26f, 0.44f, 0.62f}) kit.diffuserFin(x, 0.006f, finTop, finBottom);
    for (const float side : {-1.0f, 1.0f}) kit.tailpipe(side * 0.095f, 0.455f, 0.0560f, 1.90f, 2.135f, 0.0f);

    // Wing blade over the tail edge
    kit.material(CarMaterial::Carbon);
    constexpr std::array wing{Vec2{-0.120f, 0.004f}, Vec2{0.018f, 0.002f}, Vec2{0.034f, 0.016f}, Vec2{0.032f, 0.026f}, Vec2{0.018f, 0.024f}, Vec2{-0.05f, 0.012f}};
    path.clear();
    const int wingSteps = kit.segments(26);
    for (int i = wingSteps; i >= -wingSteps; --i) {
        const float x = 0.850f * float(i) / float(wingSteps), crest = kit.topY(x, 1.95f), z = kit.rearZ(x, crest - 0.006f) - 0.045f;
        path.push_back({x, kit.topY(x, z) + 0.001f, z});
    }
    kit.blade(path, wing, true);

    // Louvres over the engine follow the slope of the lid.
    kit.material(CarMaterial::GlossBlack);
    constexpr std::array louvre{Vec2{0.0f, 0.004f}, Vec2{0.0f, -0.006f}, Vec2{0.075f, 0.010f}, Vec2{0.078f, 0.016f}};
    for (int k = 0; k < 5; ++k) {
        const float z = 1.075f + 0.115f * float(k), half = 0.36f + 0.022f * float(k);
        path.clear();
        const int steps = kit.segments(12);
        for (int i = steps; i >= -steps; --i) {
            const float x = half * float(i) / float(steps);
            path.push_back({x, kit.topY(x, z) + 0.004f, z - 0.05f * sq(x / half)});
        }
        kit.blade(path, louvre, true);
    }

    b.ao = 0.75f;
    kit.slats(-0.43f, 0.43f, 0.150f, 0.270f, 3, 0.040f, false, areas[NoseIntake].edge);
    kit.slats(-0.86f, 0.86f, 0.440f, 0.700f, kit.fine() ? 9 : 4, 0.014f, true, areas[MeshPanel].edge);
    if (kit.fine()) {
        kit.material(CarMaterial::GlossBlack);
        for (int k = -11; k <= 11; ++k) {
            const float x = 0.076f * float(k);
            if (std::abs(x) > 0.06f) b.box({x, 0.570f, kit.rearZ(x, 0.57f) - 0.034f}, {0.0022f, 0.125f, 0.006f});
        }
    }
    for (const float side : {-1.0f, 1.0f}) {
        kit.material(CarMaterial::GlossBlack);
        for (int k = 0; k < 3; ++k) {
            const float y = 0.450f + 0.085f * float(k), z = 0.735f + 0.030f * float(k);
            b.beveledBox({side * (kit.sideX(0.55f, 0.55f) - 0.040f), y, z}, {0.030f, 0.004f, 0.075f}, 0.002f);  // vanes in the flank intakes
        }
    }
    b.ao = 1;

    for (std::size_t i = 0; i < 2; ++i) {
        const float side = i == 0 ? -1.0f : 1.0f;
        kit.projector(side, 0.605f, 0.532f, 0.0165f, 0.034f);
        kit.projector(side, 0.690f, 0.548f, 0.0165f, 0.034f);
        kit.projector(side, 0.770f, 0.572f, 0.0150f, 0.034f);
        kit.out().headlights[i] = Vec3{side * 0.68f, 0.545f - 0.44f, kit.frontZ(0.68f, 0.545f) - 0.02f};
        kit.material(CarMaterial::Running);
        std::vector<Vec2> line;
        const int steps = kit.segments(16);
        for (int k = 0; k <= steps; ++k) {
            const float t = float(k) / float(steps);
            line.push_back({lerp(0.512f, 0.866f, t), 0.514f + 0.004f * t + 0.082f * t * t});
        }
        kit.glowLine(line, side, 0.0046f, 0.012f, false);
        kit.out().tailLights[i] = Vec3{side * 0.70f, 0.770f - 0.44f, kit.rearZ(0.70f, 0.77f) + 0.03f};
    }
    // One continuous thread of light from corner to corner.
    kit.material(CarMaterial::Tail);
    std::vector<Vec3> thread;
    const int bar = kit.segments(60);
    for (int k = -bar; k <= bar; ++k) {
        const float x = 0.930f * float(k) / float(bar), y = 0.7725f - 0.022f * std::pow(std::abs(x) / 0.93f, 3.0f);
        thread.push_back({x, y, kit.rearZ(x, y) - 0.012f});
    }
    b.tube(thread, 0.0078f, kit.segments(8));
    b.beveledBox({0, kit.topY(0, 0.392f) + 0.004f, 0.392f}, {0.150f, 0.006f, 0.005f}, 0.002f);  // high brake lamp at the rear edge of the roof
    kit.material(CarMaterial::ReverseLamp);
    for (const float side : {-1.0f, 1.0f}) b.beveledBox({side * 0.30f, 0.418f, kit.rearZ(0.30f, 0.418f) + 0.002f}, {0.045f, 0.007f, 0.006f}, 0.003f);

    kit.plates(0.610f, 0.0f, 0.335f, -0.10f, 0.682f);
    kit.mirrors({{0.830f, kit.topY(0.830f, -0.560f) - 0.012f, -0.560f}, {0.995f, 0.890f, -0.545f}, 0.096f, 0.050f, false});
    kit.handles(0.655f, 0.335f, 0.470f);
    constexpr std::array spans{std::pair{-0.34f, 0.30f}};
    kit.wipers(spans, -1.090f, -1.055f, -1.140f, 0.52f);
    kit.material(CarMaterial::Metal, {0.92f, 0.92f, 0.94f});
    kit.letteringOnTail("VOLNA", -0.56f, 0.728f, 0.020f, 0.020f);
    kit.letteringOnTail("R", 0.60f, 0.728f, 0.022f, 0.006f);
    kit.wheelWells(0.47f, 0.52f, 0.88f);
}

}  // namespace

CarRecipe volnaRecipe() {
    WheelDesign wheels;
    wheels.width = {0.245f, 0.305f};
    wheels.style = SpokeStyle::Blades;
    wheels.face = {0.150f, 0.152f, 0.165f};
    wheels.barrel = {0.050f, 0.052f, 0.060f};
    wheels.caliper = {0.70f, 0.72f, 0.75f};
    return {design(), wheels, {-0.385f, -0.105f, 0.86f, {0.020f, 0.045f, 0.16f}, false, -0.800f}, SignId::PlateBlue, &parts};
}

}  // namespace kromka
