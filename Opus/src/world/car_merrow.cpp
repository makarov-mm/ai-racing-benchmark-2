// Merrow 265, the player's car: front-engined coupe with a ducktail and a thin light bar.
#include "world/car_parts.hpp"

namespace kromka {
namespace {

CarDesign design() {
    CarDesign d{
        .id = CarId::Merrow,
        .paint = {0.36f, 0.006f, 0.010f},  // glossy deep red
        .centerHeight = 0.47,
        .frontAxle = -1.30,
        .rearAxle = 1.35,
        .axleHeight = 0.34,
        .deck = {{-2.20, 0.560}, {-2.00, 0.640}, {-1.70, 0.712}, {-1.30, 0.774}, {-0.90, 0.820}, {-0.50, 0.852}, {0.00, 0.878}, {0.60, 0.900}, {1.20, 0.920}, {1.60, 0.930}, {2.00, 0.934}, {2.40, 0.934}},
        .halfWidth = {{-2.20, 0.800}, {-1.90, 0.876}, {-1.60, 0.924}, {-1.30, 0.945}, {-0.95, 0.930}, {-0.50, 0.905}, {0.00, 0.896}, {0.50, 0.907}, {0.95, 0.935}, {1.35, 0.952}, {1.75, 0.943}, {2.10, 0.918}, {2.40, 0.885}},
        .shoulder = {{-2.20, 0.530}, {-1.90, 0.612}, {-1.60, 0.680}, {-1.30, 0.728}, {-0.90, 0.762}, {-0.40, 0.784}, {0.10, 0.800}, {0.60, 0.822}, {1.00, 0.846}, {1.35, 0.866}, {1.75, 0.880}, {2.10, 0.884}, {2.40, 0.882}},
        .shoulderRadius = {{-2.20, 0.024}, {-1.30, 0.032}, {-0.50, 0.021}, {0.30, 0.017}, {1.00, 0.024}, {1.40, 0.032}, {2.00, 0.026}, {2.40, 0.020}},
        .frontCrest = {{-2.30, 0.000}, {-1.90, 0.016}, {-1.45, 0.044}, {-1.15, 0.044}, {-0.80, 0.028}, {-0.35, 0.007}, {0.00, 0.000}, {0.40, 0.000}},
        .rearCrest = {{0.30, 0.000}, {0.80, 0.004}, {1.15, 0.022}, {1.45, 0.030}, {1.85, 0.016}, {2.20, 0.004}, {2.45, 0.000}},
        .bottom = {{-2.20, 0.150}, {-1.70, 0.140}, {0.00, 0.138}, {1.35, 0.148}, {1.80, 0.215}, {2.10, 0.312}, {2.40, 0.395}},  // the tail rises and shows the tyres on the road
        .crease = {{-1.10, 0.625}, {-0.40, 0.652}, {0.40, 0.694}, {1.00, 0.735}, {1.60, 0.780}},
        .roof = {{-1.40, 0.535}, {-0.90, 0.820}, {-0.50, 1.034}, {-0.20, 1.170}, {0.02, 1.240}, {0.25, 1.283}, {0.50, 1.294}, {0.80, 1.266}, {1.10, 1.200}, {1.40, 1.106}, {1.70, 0.994}, {2.00, 0.872}, {2.40, 0.700}},
        .cabinWidth = {{-1.00, 0.790}, {-0.50, 0.802}, {0.00, 0.806}, {0.40, 0.800}, {0.80, 0.774}, {1.20, 0.712}, {1.60, 0.622}, {2.00, 0.520}, {2.40, 0.420}},
        .belt = {{-1.00, 0.009}, {0.20, 0.009}, {0.80, 0.016}, {1.25, 0.030}, {1.70, 0.022}, {2.40, 0.012}},
        .axisHeight = {{-1.60, 0.42}, {-0.70, 0.54}, {0.00, 0.60}, {0.80, 0.62}, {1.80, 0.62}},
        .noseProfile = {{0.05, -2.090}, {0.18, -2.135}, {0.32, -2.150}, {0.46, -2.142}, {0.56, -2.105}, {0.66, -2.020}, {0.80, -1.850}},
        .tailProfile = {{0.10, 2.080}, {0.28, 2.190}, {0.42, 2.300}, {0.56, 2.325}, {0.70, 2.305}, {0.80, 2.278}, {0.88, 2.284}, {0.95, 2.325}, {1.05, 2.365}},
    };
    const Outline windscreen{{{0, -0.880}, {0.20, -0.861}, {0.36, -0.808}, {0.50, -0.722}, {0.60, -0.612}, {0.680, -0.495}, {0.742, -0.385}, {0.730, -0.290}, {0.697, -0.200}, {0.652, -0.100}, {0.606, 0.000}, {0.570, 0.082}, {0.30, 0.044}, {0, 0.030}, {-0.30, 0.044}, {-0.36, -0.808}, {-0.20, -0.861}}, 0.004, true};
    const Outline sideGlass{{{-0.245, 0.870}, {-0.155, 0.942}, {-0.055, 1.026}, {0.050, 1.100}, {0.160, 1.150}, {0.330, 1.186}, {0.580, 1.194}, {0.820, 1.158}, {1.050, 1.088}, {1.235, 1.008}, {1.215, 0.984}, {1.020, 0.945}, {0.700, 0.908}, {0.300, 0.884}, {0.000, 0.872}, {-0.200, 0.864}}, 0.004, true};
    const Outline rearGlass{{{0, 0.735}, {0.34, 0.722}, {0.492, 0.712}, {0.520, 0.960}, {0.496, 1.240}, {0.448, 1.500}, {0.25, 1.590}, {0, 1.615}, {-0.25, 1.590}, {-0.25, 0.73}}, 0.012, true};
    const Outline door{{{-0.560, 0.292}, {0.440, 0.292}, {0.612, 0.480}, {0.668, 0.720}, {0.680, 0.955}, {0.300, 0.955}, {-0.080, 0.915}, {-0.190, 0.862}, {-0.270, 0.832}, {-0.400, 0.830}, {-0.540, 0.870}, {-0.610, 0.640}}, 0.032, true};
    const Outline hood{{{0, -2.010}, {0.30, -1.985}, {0.50, -1.905}, {0.585, -1.780}, {0.628, -1.400}, {0.668, -1.000}, {0.712, -0.575}, {0.620, -0.668}, {0.500, -0.785}, {0.360, -0.870}, {0.180, -0.922}, {0, -0.940}, {-0.18, -0.922}, {-0.36, -0.870}, {-0.50, -1.905}, {-0.30, -1.985}}, 0.006, true};
    const Outline headlight{{{0.500, 0.590}, {0.640, 0.574}, {0.780, 0.584}, {0.865, 0.622}, {0.892, 0.672}, {0.850, 0.682}, {0.740, 0.652}, {0.610, 0.628}, {0.500, 0.612}}, 0.003, true};
    const Outline tailLight{{{0, 0.8245}, {0.46, 0.8205}, {0.640, 0.8060}, {0.780, 0.7780}, {0.900, 0.7440}, {0.915, 0.8300}, {0.840, 0.8520}, {0.640, 0.8565}, {0.46, 0.8515}, {0, 0.8480}, {-0.46, 0.8515}, {-0.46, 0.8205}}, 0.002, true};
    const Outline mainIntake{{{0, 0.212}, {0.40, 0.212}, {0.452, 0.262}, {0.392, 0.424}, {0, 0.440}, {-0.39, 0.424}, {-0.45, 0.262}, {-0.40, 0.212}}, 0.010};
    const Outline sideIntake{{{0.560, 0.268}, {0.806, 0.300}, {0.822, 0.372}, {0.742, 0.452}, {0.610, 0.418}}, 0.010};
    const Outline noseSlot{{{-0.31, 0.5000}, {0.31, 0.5000}, {0.35, 0.5140}, {0.31, 0.5260}, {-0.31, 0.5260}, {-0.35, 0.5140}}, 0.002};
    const Outline vent{{{-0.842, 0.440}, {-0.792, 0.420}, {-0.716, 0.612}, {-0.748, 0.628}}, 0.004};
    const Outline plate{{{-0.272, 0.545}, {0.272, 0.545}, {0.292, 0.688}, {-0.292, 0.688}}, 0.010};
    const Outline reverseLamp{{{0.500, 0.480}, {0.680, 0.488}, {0.690, 0.510}, {0.510, 0.504}}, 0.002};

    d.areas = {
        {Region::Glass, topView(windscreen, 0.70), {}},
        {Region::Glass, sideView(sideGlass, 0.45), {}},
        {Region::Glass, topView(rearGlass, 0.70), {}},
        {Region::Headlight, frontView(headlight, -1.44), {}},
        {Region::TailLight, rearView(tailLight, 1.80), {}},
        {Region::Intake, frontView(mainIntake, -1.6), {}},
        {Region::Intake, frontView(sideIntake, -1.6), {}},
        {Region::Intake, frontView(noseSlot, -1.6), {}},
        {Region::Vent, sideView(vent, 0.60), {}},
        {Region::Plate, rearView(plate, 1.9), {}},
        {Region::Insert, [](const DVec3& p) { return softMax(softMax(p.y - 0.446, std::abs(p.x) - 0.735 + 0.35 * (p.y - 0.30), 0.014), 1.80 - p.z, 0.010); }, {}},
        {Region::ReverseLamp, rearView(reverseLamp, 1.9), {}},
        {Region::Skirt, [](const DVec3& p) { return std::max({p.y - 0.246, -0.93 - p.z, p.z - 0.98}); }, {}},
        {Region::Splitter, [](const DVec3& p) { return std::max(p.y - 0.186, p.z + 1.55); }, {}},
        // Strip between bonnet and glass: plastic with the wipers. At the side it is cut by a line from the bonnet corner to the glass corner.
        {Region::Cowl, [hood](const DVec3& p) {
             const double x = std::abs(p.x);
             return std::max({x - 0.712 - 0.17 * (p.z + 0.575), 0.70 - p.y, -hood.distance({x, p.z}) + 0.004, p.z + 0.42});
         }, {}},
    };
    d.glassSplit = [side = sideView(sideGlass, 0.45)](const DVec3& p) { return std::max(std::abs(p.z - 0.690 - 0.30 * (p.y - 0.9)) - 0.017, side(p)); };
    d.seams = {
        {sideView(door, 0.60)},
        {topView(hood, 0.50)},
        {[](const DVec3& p) { return softMax(std::abs(p.x) - 0.635, softMax(1.672 - 0.18 * p.x * p.x - p.z, 0.772 - p.y, 0.020), 0.020); }},  // boot lid
        {[](const DVec3& p) { return std::max(p.y - 0.548 - 0.10 * std::max(p.z + 1.95, 0.0), p.z + 1.50); }},                                // front bumper
        {[](const DVec3& p) { return std::max(p.y - 0.716, 1.46 - p.z); }},                                                                  // rear bumper
        {[](const DVec3& p) { return std::max(std::hypot(p.z - 1.045, p.y - 0.800) - 0.066, 0.60 - std::abs(p.x)); }, true},                 // filler cap
    };
    return d;
}

void parts(CarToolkit& kit) {
    MeshBuilder& b = kit.mesh();
    const int across = kit.segments(34);

    // Splitter and sills
    kit.material(CarMaterial::Carbon);
    constexpr std::array lip{Vec2{-0.12f, 0.004f}, Vec2{-0.12f, -0.010f}, Vec2{0.030f, -0.010f}, Vec2{0.036f, -0.004f}, Vec2{0.034f, 0.003f}, Vec2{0.026f, 0.007f}};
    std::vector<Vec3> path;
    for (int i = across; i >= -across; --i) {
        const float x = 0.885f * std::sin(float(i) / float(across) * kPi<float> / 2);  // denser near the curved ends
        path.push_back({x, 0.152f, kit.frontZ(x, 0.172f)});
    }
    kit.blade(path, lip, false);
    for (const float side : {-1.0f, 1.0f}) {
        constexpr std::array sill{Vec2{-0.05f, 0.004f}, Vec2{-0.05f, -0.008f}, Vec2{0.030f, -0.008f}, Vec2{0.036f, -0.001f}, Vec2{0.030f, 0.004f}};
        std::vector<Vec3> line;
        const int steps = kit.segments(24);
        for (int i = 0; i <= steps; ++i) {
            const float z = lerp(-0.87f, 0.93f, float(i) / float(steps));
            line.push_back({side * kit.sideX(0.190f, z), 0.150f, z});
        }
        if (side < 0) std::ranges::reverse(line);
        kit.blade(line, sill, true);
        // Vertical fin on the bumper corner.
        const float z = kit.frontZ(0.70f, 0.20f);
        b.beveledBox({side * 0.865f, 0.185f, z + 0.265f}, {0.005f, 0.030f, 0.085f}, 0.003f);
    }

    // Diffuser: low strakes on the rising floor, and the exhaust
    kit.material(CarMaterial::Plastic);
    constexpr std::array finTop{Vec3{0.8f, 0.260f, 1.86f}, Vec3{1.0f, 0.372f, 2.235f}, Vec3{0.6f, 0.374f, 2.262f}}, finBottom{Vec3{0.8f, 0.195f, 1.86f}, Vec3{1.0f, 0.300f, 2.205f}, Vec3{0.6f, 0.318f, 2.232f}};
    for (const float x : {-0.30f, -0.15f, 0.0f, 0.15f, 0.30f}) kit.diffuserFin(x, 0.005f, finTop, finBottom);
    constexpr std::array shelf{Vec2{-0.06f, 0.005f}, Vec2{-0.06f, -0.006f}, Vec2{0.018f, -0.006f}, Vec2{0.022f, 0.0f}, Vec2{0.018f, 0.005f}};
    path.clear();
    const int shelfSteps = kit.segments(20);
    for (int i = shelfSteps; i >= -shelfSteps; --i) {
        const float x = 0.66f * float(i) / float(shelfSteps);
        path.push_back({x, 0.384f, kit.rearZ(x, 0.392f) - 0.010f});
    }
    kit.blade(path, shelf, true);
    for (const float side : {-1.0f, 1.0f})
        for (const float offset : {0.445f, 0.555f}) kit.tailpipe(side * offset, 0.330f, 0.0425f, 2.02f, 2.285f);

    // Spoiler lip
    kit.material(CarMaterial::Carbon);
    constexpr std::array profile{Vec2{-0.075f, 0.0f}, Vec2{0.030f, -0.004f}, Vec2{0.040f, 0.012f}, Vec2{0.038f, 0.020f}, Vec2{0.028f, 0.020f}, Vec2{-0.02f, 0.008f}};
    path.clear();
    const int lipSteps = kit.segments(26);
    for (int i = lipSteps; i >= -lipSteps; --i) {
        const float x = 0.775f * float(i) / float(lipSteps), crest = kit.topY(x, 2.10f);
        const float z = kit.rearZ(x, crest - 0.004f) - 0.050f;
        path.push_back({x, kit.topY(x, z) + 0.001f, z});
    }
    kit.blade(path, profile, true);

    // Grilles; vertical struts with the radiator behind them.
    b.ao = 0.75f;
    const std::vector<Area>& areas = kit.design().areas;
    kit.slats(-0.47f, 0.47f, 0.205f, 0.445f, 8, 0.030f, false, areas[5].edge);
    for (const float side : {-1.0f, 1.0f}) {
        kit.slats(side * 0.55f, side * 0.83f, 0.275f, 0.455f, 4, 0.050f, false, areas[6].edge);
        kit.slats(side * 0.02f, side * 0.35f, 0.500f, 0.526f, 1, 0.016f, false, areas[7].edge);
    }
    kit.material(CarMaterial::Plastic);
    for (const float x : {-0.23f, 0.0f, 0.23f}) b.box({x, 0.325f, kit.frontZ(x, 0.32f) + 0.055f}, {0.006f, 0.115f, 0.012f});
    b.ao = 1;

    for (std::size_t i = 0; i < 2; ++i) {
        const float side = i == 0 ? -1.0f : 1.0f;
        kit.projector(side, 0.615f, 0.606f, 0.020f);
        kit.projector(side, 0.722f, 0.621f, 0.0215f);
        kit.out().headlights[i] = Vec3{side * 0.67f, 0.614f - 0.47f, kit.frontZ(0.67f, 0.614f) - 0.02f};
        // Running light: a light guide along the lower edge of the headlamp that hooks upwards.
        kit.material(CarMaterial::Running);
        std::vector<Vec2> lower;
        const int steps = kit.segments(18);
        for (int k = 0; k <= steps; ++k) {
            const float t = float(k) / float(steps);
            lower.push_back({lerp(0.508f, 0.870f, t), 0.594f - 0.012f * std::sin(t * 2.2f) + 0.052f * t * t * t});
        }
        kit.glowLine(lower, side, 0.0050f, 0.016f, false);
        kit.material(CarMaterial::GlossBlack);
        if (kit.fine())
            for (int k = 0; k < 5; ++k) {  // housing ribs between the lenses
                const float x = 0.785f + 0.018f * float(k);
                b.beveledBox({side * x, 0.640f + 0.007f * float(k), kit.frontZ(x, 0.640f) + 0.050f}, {0.002f, 0.014f, 0.022f}, 0.001f);
            }
    }

    // Tail lamps: a central filament and sections that widen towards the corners, all behind smoked glass.
    const auto tubeAlong = [&](float x0, float x1, auto height, float radius, float depth) {
        std::vector<Vec3> line;
        const int n = std::max(4, int(std::abs(x1 - x0) / (kit.fine() ? 0.022f : 0.08f)));
        for (int k = 0; k <= n; ++k) {
            const float x = lerp(x0, x1, float(k) / float(n)), y = height(std::abs(x));
            line.push_back({x, y, kit.rearZ(x, y) - depth});
        }
        b.tube(line, radius, kit.segments(8));
    };
    kit.material(CarMaterial::Tail);
    tubeAlong(-0.60f, 0.60f, [](float x) { return 0.8365f - 0.004f * x; }, 0.0052f, 0.014f);
    for (std::size_t i = 0; i < 2; ++i) {
        const float side = i == 0 ? -1.0f : 1.0f;
        const auto blend = [](float x) { return smoothstep(0.58f, 0.86f, x); };
        tubeAlong(side * 0.60f, side * 0.872f, [&](float x) { return 0.8340f + 0.004f * blend(x); }, 0.0066f, 0.015f);
        tubeAlong(side * 0.655f, side * 0.878f, [&](float x) { return 0.8175f - 0.006f * blend(x); }, 0.0048f, 0.018f);
        tubeAlong(side * 0.715f, side * 0.882f, [&](float x) { return 0.8000f - 0.016f * blend(x); }, 0.0048f, 0.020f);
        tubeAlong(side * 0.785f, side * 0.886f, [&](float x) { return 0.7800f - 0.022f * blend(x); }, 0.0042f, 0.022f);
        kit.out().tailLights[i] = Vec3{side * 0.72f, 0.82f - 0.47f, kit.rearZ(0.72f, 0.82f) + 0.03f};
        b.beveledBox({side * 0.795f, 0.470f, kit.rearZ(0.795f, 0.470f) - 0.002f}, {0.050f, 0.007f, 0.006f}, 0.002f);  // bumper reflector
    }
    // High-mounted brake lamp under the roof edge.
    b.beveledBox({0, kit.topY(0, 0.752f) - 0.034f, 0.782f}, {0.110f, 0.005f, 0.006f}, 0.002f);

    kit.plates(0.612f, -0.05f, 0.470f, -0.03f, 0.684f);
    // The mirror stalks grow from the door shoulders ahead of the side windows.
    kit.mirrors({{0.800f, kit.topY(0.800f, -0.375f) - 0.012f, -0.375f}, {0.985f, 0.952f, -0.372f}});
    kit.handles(0.742f, 0.395f, 0.575f);
    constexpr std::array spans{std::pair{0.10f, 0.60f}, std::pair{-0.52f, -0.02f}};
    kit.wipers(spans, -0.800f, -0.765f, -0.850f, 0.50f);

    kit.material(CarMaterial::Metal, {0.92f, 0.92f, 0.94f});
    kit.letteringOnTail("MERROW", 0, 0.758f, 0.024f, 0.034f);
    kit.letteringOnTail("265", 0.555f, 0.660f, 0.026f, 0.008f);
    if (kit.fine())
        // Bonnet emblem: two spreading wings, the edge of the shore and a wave.
        for (const float side : {-1.0f, 1.0f})
            for (int k = 0; k < 2; ++k) {
                std::vector<std::vector<Vec3>> rings;
                for (int i = 0; i <= 6; ++i) {
                    const float t = float(i) / 6, x = 0.006f + t * 0.036f, z = -1.962f + 0.012f * float(k) - 0.016f * std::sin(t * 1.4f), w = 0.0042f * (1 - 0.75f * t);
                    std::vector<Vec3> r;
                    for (const Vec2 p : {Vec2{-1, 0}, Vec2{-0.5f, 1}, Vec2{0.5f, 1}, Vec2{1, 0}}) r.push_back({side * x, kit.topY(x, z + p.x * w) + p.y * 0.0030f, z + p.x * w});
                    if (side > 0) std::ranges::reverse(r);
                    rings.push_back(std::move(r));
                }
                b.loft(rings, true, true, 0.3f);
            }
    kit.wheelWells(0.43f, 0.50f, 0.86f);
}

}  // namespace

CarRecipe merrowRecipe() { return {design(), {}, {}, SignId::Plate, &parts}; }

}  // namespace kromka
