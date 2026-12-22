// Iskra 16, the yellow car: compact upright hatchback with a short tail, a roof spoiler and lamps that stand in the rear pillars.
#include "world/car_parts.hpp"

namespace kromka {
namespace {

enum AreaIndex : std::size_t { Screen, SideWindow, HatchGlass, Lamp, TallLamp, Slot, Mouth, FogPocket };

CarDesign design() {
    CarDesign d{
        .id = CarId::Iskra,
        .paint = {0.86f, 0.49f, 0.006f},  // racing yellow
        .centerHeight = 0.49,
        .frontAxle = -1.24,
        .rearAxle = 1.30,
        .axleHeight = 0.325,
        .archRadius = 0.372,
        .fanFrom = -1.42,
        .fanTo = 1.34,
        .deck = {{-2.14, 0.700}, {-1.95, 0.800}, {-1.65, 0.872}, {-1.24, 0.922}, {-0.85, 0.956}, {-0.45, 0.972}, {0.10, 0.978}, {0.80, 0.986}, {1.40, 0.992}, {2.00, 0.992}},
        .halfWidth = {{-2.14, 0.740}, {-1.90, 0.820}, {-1.60, 0.866}, {-1.24, 0.884}, {-0.80, 0.870}, {-0.20, 0.858}, {0.40, 0.860}, {0.90, 0.874}, {1.30, 0.888}, {1.65, 0.880}, {2.00, 0.850}},
        .shoulder = {{-2.14, 0.680}, {-1.90, 0.772}, {-1.60, 0.828}, {-1.24, 0.860}, {-0.80, 0.880}, {-0.20, 0.898}, {0.50, 0.916}, {1.00, 0.936}, {1.40, 0.950}, {2.00, 0.952}},
        .shoulderRadius = {{-2.14, 0.034}, {-1.24, 0.034}, {-0.50, 0.026}, {0.50, 0.022}, {1.20, 0.028}, {2.00, 0.030}},
        .frontCrest = {{-2.40, 0.000}, {-1.90, 0.010}, {-1.50, 0.022}, {-1.10, 0.020}, {-0.70, 0.008}, {-0.30, 0.000}, {0.40, 0.000}},
        .rearCrest = {{0.30, 0.000}, {0.90, 0.006}, {1.30, 0.012}, {1.70, 0.010}, {2.00, 0.006}},
        .bottom = {{-2.14, 0.200}, {-1.70, 0.180}, {0.00, 0.172}, {1.30, 0.178}, {1.60, 0.215}, {1.80, 0.262}, {2.00, 0.320}},
        .crease = {{-1.10, 0.690}, {-0.40, 0.712}, {0.40, 0.740}, {1.00, 0.764}, {1.70, 0.790}},
        .roof = {{-1.60, 0.720}, {-1.20, 0.905}, {-0.90, 1.055}, {-0.62, 1.196}, {-0.38, 1.306}, {-0.16, 1.378}, {0.08, 1.420}, {0.35, 1.444}, {0.70, 1.456}, {1.05, 1.450}, {1.40, 1.428}, {1.70, 1.398}, {2.00, 1.360}},
        .cabinWidth = {{-1.20, 0.735}, {-0.60, 0.760}, {0.00, 0.776}, {0.60, 0.780}, {1.10, 0.774}, {1.50, 0.758}, {2.00, 0.728}},
        .belt = {{-1.20, 0.011}, {0.40, 0.011}, {1.00, 0.013}, {1.60, 0.016}, {2.00, 0.016}},
        .axisHeight = {{-1.60, 0.52}, {-1.00, 0.62}, {-0.40, 0.72}, {0.40, 0.78}, {1.50, 0.80}},
        .noseProfile = {{0.05, -1.950}, {0.20, -2.010}, {0.36, -2.040}, {0.52, -2.050}, {0.66, -2.040}, {0.76, -1.995}, {0.85, -1.880}, {0.95, -1.690}},
        .tailProfile = {{0.10, 1.780}, {0.26, 1.880}, {0.40, 1.942}, {0.54, 1.952}, {0.70, 1.940}, {0.86, 1.918}, {1.00, 1.886}, {1.14, 1.838}, {1.28, 1.774}, {1.40, 1.706}, {1.55, 1.610}},
        .profileTop = 1.50,
        .noseRound = 0.34,
        .nosePower = 2.6,
        .tailRound = 0.14,
        .tailPower = 3.6,
        .noseFillet = 0.022,
        .tailFillet = 0.022,
        .frontCrestFrom = -2.4,
        .frontCrestX = 0.690,
        .rearCrestX = 0.740,
        .ducktail = 0.0,
        .ridge = 0.012,
        .ridgeNose = 0.330,
        .ridgeScreen = 0.460,
        .ridgeStart = -1.85,
        .ridgeLength = 0.9,
        .ridgeReach = {-1.80, -0.98, 0.050},
        .hollow = 0.016,
        .hollowHeight = 0.500,
        .hollowWidth = 0.160,
        .creaseDepth = 0.0100,
        .flange = 0.017,
        .sill = 0.022,
        .sillTop = 0.300,
        .hollowReach = {-0.72, 0.72, 0.070},
        .creaseReach = {-1.50, 1.80, 0.060},
        .sillReach = {-0.85, 0.92, 0.018},
        .waist = 0.130,
        .roofCrown = 0.120,
        .screenWrap = 0.46,
        .rearWrap = 0.0,
        .lean = 0.26,
        .leanCurve = 0.20,
        .leanFrom = 0.95,
        .roofEdge = 0.030,
        .cabinFloor = 0.66,
        .screenWrapReach = {-0.45, 0.35},
        .liningFrom = -0.80,
        .liningTo = 1.62,
    };
    const Outline screen{{{0, -1.070}, {0.20, -1.055}, {0.36, -1.012}, {0.50, -0.940}, {0.60, -0.852}, {0.672, -0.755}, {0.712, -0.665}, {0.702, -0.575}, {0.684, -0.485}, {0.662, -0.395}, {0.638, -0.310}, {0.610, -0.225}, {0.30, -0.256}, {0, -0.266}, {-0.30, -0.256}, {-0.36, -1.012}, {-0.20, -1.055}}, 0.004, true};
    // Upright glasshouse; the lower edge rises towards the thick rear pillar
    const Outline sideWindow{{{-0.560, 1.004}, {-0.450, 1.074}, {-0.330, 1.146}, {-0.190, 1.214}, {-0.040, 1.264}, {0.140, 1.292}, {0.420, 1.308}, {0.760, 1.308}, {1.000, 1.294}, {1.140, 1.262}, {1.150, 1.212}, {1.080, 1.130}, {0.950, 1.050}, {0.800, 1.016}, {0.500, 1.004}, {0.000, 0.996}, {-0.350, 0.992}}, 0.004, true};
    const Outline hatchGlass{{{0, 1.030}, {0.400, 1.032}, {0.500, 1.054}, {0.508, 1.180}, {0.486, 1.296}, {0.430, 1.332}, {0, 1.342}, {-0.430, 1.332}, {-0.400, 1.032}}, 0.010, true};
    const Outline lamp{{{0.470, 0.690}, {0.640, 0.682}, {0.752, 0.700}, {0.778, 0.748}, {0.766, 0.802}, {0.700, 0.822}, {0.540, 0.816}, {0.470, 0.790}}, 0.006, true};
    const Outline tallLamp{{{0.650, 0.690}, {0.760, 0.690}, {0.808, 0.728}, {0.800, 0.830}, {0.758, 0.930}, {0.694, 1.020}, {0.660, 1.110}, {0.634, 1.200}, {0.606, 1.236}, {0.566, 1.232}, {0.556, 1.160}, {0.564, 1.050}, {0.588, 0.940}, {0.622, 0.820}, {0.632, 0.740}}, 0.004, true};
    const Outline slot{{{0, 0.716}, {0.30, 0.716}, {0.450, 0.720}, {0.450, 0.770}, {0.30, 0.776}, {0, 0.778}, {-0.30, 0.776}, {-0.30, 0.716}}, 0.004};
    const Outline mouth{{{0, 0.256}, {0.50, 0.258}, {0.560, 0.300}, {0.500, 0.480}, {0, 0.500}, {-0.50, 0.480}, {-0.56, 0.300}, {-0.50, 0.258}}, 0.014};
    const Outline fogPocket{{{0.612, 0.300}, {0.752, 0.330}, {0.772, 0.440}, {0.700, 0.520}, {0.630, 0.480}}, 0.012};
    const Outline plate{{{-0.274, 0.722}, {0.274, 0.722}, {0.284, 0.862}, {-0.284, 0.862}}, 0.012};
    const Outline reverseLamp{{{0.655, 0.500}, {0.745, 0.504}, {0.748, 0.536}, {0.658, 0.532}}, 0.004};
    const Outline frontDoor{{{-0.560, 0.330}, {0.420, 0.330}, {0.470, 0.420}, {0.470, 1.000}, {0.360, 1.010}, {-0.100, 1.004}, {-0.440, 0.994}, {-0.560, 0.960}, {-0.610, 0.700}}, 0.026, true};
    const Outline rearDoor{{{0.480, 0.330}, {0.800, 0.330}, {0.905, 0.480}, {1.020, 0.680}, {1.160, 0.780}, {1.200, 1.020}, {0.900, 1.022}, {0.480, 1.012}}, 0.020, true};
    const Outline bonnet{{{0, -1.900}, {0.30, -1.880}, {0.50, -1.815}, {0.600, -1.690}, {0.640, -1.300}, {0.690, -0.870}, {0.590, -0.950}, {0.480, -1.035}, {0.340, -1.095}, {0.170, -1.130}, {0, -1.142}, {-0.17, -1.130}, {-0.34, -1.095}, {-0.50, -1.815}, {-0.30, -1.880}}, 0.006, true};
    const Outline hatch{{{0, 0.640}, {0.50, 0.640}, {0.600, 0.690}, {0.604, 0.800}, {0.560, 0.940}, {0.536, 1.060}, {0.530, 1.250}, {0.480, 1.366}, {0, 1.388}, {-0.48, 1.366}, {-0.50, 0.640}}, 0.014, true};

    const Color black = carColor(CarMaterial::GlossBlack);
    d.areas.resize(8);
    d.areas[Screen] = {Region::Glass, topView(screen, 0.80), {}};
    d.areas[SideWindow] = {Region::Glass, sideView(sideWindow, 0.45), {}};
    d.areas[HatchGlass] = {Region::Glass, rearView(hatchGlass, 1.50), {}};
    d.areas[Lamp] = {Region::Headlight, frontView(lamp, -1.45), {}};
    d.areas[TallLamp] = {Region::TailLight, rearView(tallLamp, 1.60), Recess{0.0040, 0.044, normalize(DVec3{-0.25, 0, -1}), black, black, 0.35f}};
    d.areas[Slot] = {Region::Intake, frontView(slot, -1.6), {}};
    d.areas[Mouth] = {Region::Intake, frontView(mouth, -1.5), {}};
    d.areas[FogPocket] = {Region::Intake, frontView(fogPocket, -1.5), {}};
    d.areas.push_back({Region::Plate, rearView(plate, 1.6), {}});
    d.areas.push_back({Region::ReverseLamp, rearView(reverseLamp, 1.6), {}});
    d.areas.push_back({Region::Insert, [](const DVec3& p) { return std::max(softMax(p.y - 0.420, std::abs(p.x) - 0.560, 0.020), 1.50 - p.z); }, {}});
    // Unpainted cladding around the wheels and along the sills
    d.areas.push_back({Region::Skirt, [](const DVec3& p) {
                           const double front = std::hypot(p.z + 1.24, p.y - 0.325), rear = std::hypot(p.z - 1.30, p.y - 0.325);
                           return std::max({std::min(front, rear) - 0.424, 0.44 - std::abs(p.x), p.y - 0.80});
                       }, {}});
    d.areas.push_back({Region::Skirt, [](const DVec3& p) { return std::max({p.y - 0.300, -0.86 - p.z, p.z - 0.93}); }, {}});
    d.areas.push_back({Region::Splitter, [](const DVec3& p) { return std::max(p.y - 0.236, p.z + 1.50); }, {}});
    d.areas.push_back({Region::Cowl, [bonnet](const DVec3& p) {
                           const double x = std::abs(p.x);
                           return std::max({x - 0.690 - 0.17 * (p.z + 0.87), 0.80 - p.y, -bonnet.distance({x, p.z}) + 0.004, p.z + 0.70, -1.16 - p.z});
                       }, {}});
    d.glassSplit = [side = sideView(sideWindow, 0.45)](const DVec3& p) {
        return std::max(std::min(std::abs(p.z - 0.475 + 0.05 * (p.y - 1.0)) - 0.034, std::abs(p.z - 0.930 - 0.10 * (p.y - 1.0)) - 0.018), side(p));
    };
    d.seams = {
        {sideView(frontDoor, 0.60)},
        {sideView(rearDoor, 0.60)},
        {topView(bonnet, 0.60)},
        {rearView(hatch, 1.45)},
        {[](const DVec3& p) { return std::max(p.y - 0.655 - 0.05 * std::max(p.z + 1.90, 0.0), p.z + 1.55); }},
        {[](const DVec3& p) { return std::max(p.y - 0.590, 1.62 - p.z); }},
        {[](const DVec3& p) { return std::max(std::hypot(p.z - 1.30, p.y - 0.872) - 0.058, 0.60 - std::abs(p.x)); }, true},
    };
    d.glassTrim = 0.016;
    return d;
}

void parts(CarToolkit& kit) {
    MeshBuilder& b = kit.mesh();
    const std::vector<Area>& areas = kit.design().areas;
    const float down = float(kit.design().centerHeight);

    // Short chin
    kit.material(CarMaterial::Plastic);
    constexpr std::array lip{Vec2{-0.10f, 0.004f}, Vec2{-0.10f, -0.012f}, Vec2{0.016f, -0.012f}, Vec2{0.024f, -0.002f}, Vec2{0.016f, 0.006f}};
    std::vector<Vec3> path;
    const int across = kit.segments(34);
    for (int i = across; i >= -across; --i) {
        const float x = 0.800f * std::sin(float(i) / float(across) * kPi<float> / 2);
        path.push_back({x, 0.208f, kit.frontZ(x, 0.228f)});
    }
    kit.blade(path, lip, false);

    b.ao = 0.8f;
    kit.slats(-0.44f, 0.44f, 0.720f, 0.774f, 2, 0.016f, false, areas[Slot].edge);
    kit.slats(-0.55f, 0.55f, 0.265f, 0.495f, 6, 0.034f, false, areas[Mouth].edge);
    b.ao = 1;
    // Round auxiliary lamps in the bumper pockets
    for (const float side : {-1.0f, 1.0f}) kit.projector(side, 0.692f, 0.412f, 0.036f, 0.030f);

    const auto outline = [&](std::span<const Vec2> points, float side, float tube, float depth, bool rear) {
        std::vector<Vec3> line;
        for (std::size_t i = 0; i <= points.size(); ++i) {
            const Vec2 a = points[i % points.size()];
            line.push_back({side * a.x, a.y, rear ? kit.rearZ(a.x, a.y) - depth : kit.frontZ(a.x, a.y) + depth});
        }
        b.tube(line, tube, kit.segments(8));
    };
    for (std::size_t i = 0; i < 2; ++i) {
        const float side = i == 0 ? -1.0f : 1.0f;
        kit.projector(side, 0.565f, 0.752f, 0.030f, 0.046f);
        kit.projector(side, 0.678f, 0.752f, 0.028f, 0.046f);
        // Daytime light: a rounded frame around the lenses
        kit.material(CarMaterial::Running);
        constexpr std::array frame{Vec2{0.500f, 0.708f}, Vec2{0.620f, 0.702f}, Vec2{0.735f, 0.714f}, Vec2{0.756f, 0.752f}, Vec2{0.744f, 0.794f}, Vec2{0.690f, 0.804f}, Vec2{0.560f, 0.800f}, Vec2{0.492f, 0.782f}};
        outline(frame, side, 0.0052f, 0.014f, false);
        kit.out().headlights[i] = Vec3{side * 0.62f, 0.752f - down, kit.frontZ(0.62f, 0.752f) - 0.02f};

        // Tall tail lamps: two vertical light guides joined by steps
        kit.material(CarMaterial::Tail);
        const auto across01 = [](float y, float t) {
            // Edges of the lamp at this height: it leans inwards with the rear pillar.
            const float lean = smoothstep(0.76f, 1.08f, y), inner = lerp(0.648f, 0.572f, lean), outer = lerp(0.792f, 0.662f, lean) - 0.12f * std::max(y - 1.08f, 0.0f);
            return lerp(inner, outer, t);
        };
        for (const float t : {0.18f, 0.80f}) {
            std::vector<Vec3> line;
            const int steps = kit.segments(20);
            for (int k = 0; k <= steps; ++k) {
                const float y = lerp(0.722f, 1.200f, float(k) / float(steps)), x = across01(y, t);
                line.push_back({side * x, y, kit.rearZ(x, y) - 0.014f});
            }
            b.tube(line, 0.0080f, kit.segments(8));
        }
        for (int k = 0; k < 5; ++k) {
            const float y = 0.750f + 0.106f * float(k), x = across01(y, 0.49f), half = 0.24f * (across01(y, 1) - across01(y, 0));
            b.beveledBox({side * x, y, kit.rearZ(x, y) - 0.020f}, {half, 0.0055f, 0.006f}, 0.002f);
        }
        kit.out().tailLights[i] = Vec3{side * 0.70f, 0.95f - down, kit.rearZ(0.70f, 0.95f) + 0.03f};
        b.beveledBox({side * 0.690f, 0.462f, kit.rearZ(0.690f, 0.462f) - 0.002f}, {0.045f, 0.010f, 0.006f}, 0.002f);
    }

    // Roof spoiler over the hatch glass, with the high brake lamp in its edge
    kit.material(CarMaterial::GlossBlack);
    constexpr std::array spoiler{Vec2{-0.175f, 0.006f}, Vec2{-0.02f, -0.020f}, Vec2{0.052f, -0.012f}, Vec2{0.062f, 0.006f}, Vec2{0.052f, 0.018f}, Vec2{-0.05f, 0.016f}};
    path.clear();
    const int steps = kit.segments(24);
    for (int i = steps; i >= -steps; --i) {
        const float x = 0.625f * float(i) / float(steps);
        path.push_back({x, kit.topY(x, 1.60f) - 0.014f, 1.772f - 0.05f * sq(x / 0.625f)});
    }
    kit.blade(path, spoiler, true);
    for (const float side : {-1.0f, 1.0f}) b.beveledBox({side * 0.606f, 1.366f, 1.728f}, {0.008f, 0.026f, 0.070f}, 0.004f);
    kit.material(CarMaterial::Tail);
    b.beveledBox({0, kit.topY(0, 1.60f) - 0.012f, 1.834f}, {0.140f, 0.006f, 0.005f}, 0.002f);

    // Rear apron: two short fins and one large pipe on the left
    kit.material(CarMaterial::Plastic);
    constexpr std::array finTop{Vec3{0.8f, 0.250f, 1.56f}, Vec3{1.0f, 0.372f, 1.880f}, Vec3{0.6f, 0.376f, 1.905f}}, finBottom{Vec3{0.8f, 0.190f, 1.56f}, Vec3{1.0f, 0.246f, 1.862f}, Vec3{0.6f, 0.262f, 1.890f}};
    for (const float x : {-0.12f, 0.06f, 0.24f, 0.42f}) kit.diffuserFin(x, 0.006f, finTop, finBottom);
    kit.tailpipe(-0.350f, 0.302f, 0.0540f, 1.62f, 1.905f);
    // Rear wiper
    if (kit.fine()) {
        kit.material(CarMaterial::Plastic);
        const std::vector<Vec3> arm{{0.02f, 1.045f, kit.rearZ(0.02f, 1.045f) + 0.010f}, {-0.16f, 1.085f, kit.rearZ(0.16f, 1.085f) + 0.012f}, {-0.36f, 1.110f, kit.rearZ(0.36f, 1.110f) + 0.008f}};
        b.tube(arm, 0.0050f, 6);
    }

    kit.plates(0.792f, 0.06f, 0.560f, 0.02f, 0.852f);
    kit.mirrors({{0.775f, kit.topY(0.775f, -0.640f) - 0.012f, -0.640f}, {0.930f, 1.045f, -0.630f}, 0.088f, 0.070f, false});
    kit.handles(0.866f, 0.250f, 0.390f);
    kit.handles(0.884f, 0.990f, 1.120f);
    constexpr std::array spans{std::pair{0.06f, 0.58f}, std::pair{-0.52f, -0.04f}};
    kit.wipers(spans, -0.985f, -0.950f, -1.035f, 0.40f);
    kit.material(CarMaterial::Metal, {0.92f, 0.92f, 0.94f});
    kit.letteringOnTail("ISKRA", -0.44f, 0.950f, 0.026f, 0.014f);
    kit.letteringOnTail("16", 0.50f, 0.950f, 0.030f, 0.008f);
    kit.wheelWells(0.42f, 0.48f, 0.80f);
}

}  // namespace

CarRecipe iskraRecipe() {
    WheelDesign wheels;
    wheels.radius = 0.325f;
    wheels.rim = 0.2280f;
    wheels.width = {0.225f, 0.225f};
    wheels.discRadius = {0.172f, 0.158f};
    wheels.style = SpokeStyle::Rally;
    wheels.face = {1.70f, 1.70f, 1.68f};  // white
    wheels.barrel = {0.85f, 0.85f, 0.84f};
    wheels.caliper = {0.62f, 0.020f, 0.015f};
    return {design(), wheels, {-0.160f, 0.140f, 1.06f, {0.40f, 0.26f, 0.020f}, true, -0.790f}, SignId::PlateYellow, &parts};
}

}  // namespace kromka
