// Atlas of boards, signs, number plates and cut-out meshes. All text is set in the in-house font.
#include "core/parallel.hpp"
#include "core/random.hpp"
#include "world/builders.hpp"
#include "world/canvas.hpp"
#include "world/sign_atlas.hpp"

namespace kromka {
namespace {

constexpr int kAtlasSize = 2048;

struct Cell {
    int x, y, width, height;
};
constexpr std::array<Cell, std::size_t(SignId::Count)> kCells{{
    {0, 0, 1024, 216},                                              // number plate
    {0, 224, 384, 512}, {384, 224, 384, 512}, {768, 224, 384, 512},  // 150, 100, 50
    {1152, 224, 448, 448}, {1600, 224, 448, 448},                    // chevrons
    {0, 744, 2048, 200}, {0, 952, 2048, 200},                        // arch
    {0, 1160, 680, 200}, {684, 1160, 680, 200}, {1368, 1160, 680, 200},
    {0, 1368, 256, 256}, {256, 1368, 256, 256}, {512, 1368, 256, 256}, {768, 1368, 256, 256}, {1024, 1368, 256, 256},
    {1280, 1368, 256, 256}, {1024, 0, 512, 216}, {1536, 0, 512, 216}, {1536, 1368, 128, 160}, {1664, 1368, 384, 160},
    {0, 1632, 512, 416}, {512, 1632, 512, 416},
    {1024, 1632, 512, 108}, {1536, 1632, 512, 108}, {1024, 1744, 512, 108},  // plates of the rivals
}};

constexpr Vec4 kInk{0.055f, 0.060f, 0.070f, 1}, kPaper{0.93f, 0.93f, 0.90f, 1}, kRed{0.78f, 0.10f, 0.07f, 1}, kYellow{0.96f, 0.74f, 0.10f, 1}, kBlue{0.06f, 0.20f, 0.42f, 1}, kGreen{0.05f, 0.27f, 0.17f, 1},
    kCoral{0.90f, 0.33f, 0.13f, 1}, kNavy{0.035f, 0.065f, 0.115f, 1};

// Canvas of one sheet: the origin is the upper-left corner of the cell.
class Sheet {
public:
    explicit Sheet(SignId id) : cell_(kCells[std::size_t(id)]), canvas(cell_.width, cell_.height, {0, 0, 0, 1}) {}
    float w() const { return float(cell_.width); }
    float h() const { return float(cell_.height); }
    void fill(Vec4 color) { canvas.rect({-4, -4}, {w() + 4, h() + 4}, color); }

    // Board ageing: dust, rust streaks from the fixings, faded patches.
    void weather(float amount, std::uint32_t seed) {
        for (int y = 0; y < cell_.height; ++y)
            for (int x = 0; x < cell_.width; ++x) {
                Vec4& c = canvas.at(x, y);
                const float u = float(x) / 64, v = float(y) / 64;
                const float dirt = saturate(0.25f + 0.6f * fbm(u, v * 0.6f, 4, seed) + 0.35f * std::pow(float(y) / h(), 3.0f));
                const float streak = saturate(gradientNoise(u * 5.0f, v * 0.35f, seed + 7) - 0.25f) * 1.2f;
                const float k = amount * saturate(dirt * 0.8f + streak * 0.5f);
                c = {lerp(c.x, 0.34f, k * 0.45f), lerp(c.y, 0.30f, k * 0.45f), lerp(c.z, 0.25f, k * 0.45f), c.w};
            }
    }

private:
    Cell cell_;

public:
    Canvas canvas;
};

void drawPlate(Sheet& s, std::string_view number, std::string_view region) {
    const float k = s.w() / 1024;  // the rivals have plates of half the resolution
    const auto at = [&](float x, float y) { return Vec2{x * k, y * k}; };
    s.fill(kPaper);
    s.canvas.frame(at(5, 5), at(1019, 211), kInk, 20 * k, 5 * k);
    s.canvas.rect(at(5, 5), at(112, 211), kNavy, 18 * k);
    s.canvas.rect(at(90, 5), at(112, 211), kNavy);
    // Plate badge: the sun above the edge of the water.
    s.canvas.circle(at(58, 78), 25 * k, kCoral);
    s.canvas.rect(at(24, 82), at(94, 110), kNavy);
    for (int i = 0; i < 3; ++i) s.canvas.line(at(30.0f + 5 * float(i), 92.0f + 12 * float(i)), at(86.0f - 5 * float(i), 92.0f + 12 * float(i)), 5 * k, 5 * k, kPaper);
    s.canvas.text(region, at(58, 178), 28 * k, kPaper);
    s.canvas.text(number, at(564, 166), 118 * k, kInk, 0.5f, 1.15f);
}

void drawBoard(Sheet& s, std::string_view digits, int stripes) {
    s.fill(kPaper);
    s.canvas.rect({0, 0}, {s.w(), 34}, kRed);
    s.canvas.text(digits, {s.w() / 2, 250}, 150, kInk, 0.5f, 1.35f);
    // The number of slanted bars repeats the distance: three, two, one.
    for (int k = 0; k < stripes; ++k) {
        const float y = 480 - 72 * float(k);
        const std::array p{Vec2{46, y}, Vec2{s.w() - 46, y - 52}, Vec2{s.w() - 46, y - 92}, Vec2{46, y - 40}};
        s.canvas.polygon(p, kRed);
    }
    s.weather(0.55f, 511 + std::uint32_t(stripes));
}

void drawChevron(Sheet& s, bool right) {
    s.fill(kInk);
    const auto x = [&](float v) { return right ? v : s.w() - v; };
    for (const float shift : {30.0f, 218.0f}) {
        const std::array p{Vec2{x(shift), 44}, Vec2{x(shift + 86), 44}, Vec2{x(shift + 198), 224}, Vec2{x(shift + 86), 404}, Vec2{x(shift), 404}, Vec2{x(shift + 112), 224}};
        s.canvas.polygon(p, kYellow);
    }
    s.weather(0.5f, 541);
}

void drawArch(Sheet& s, bool front) {
    s.fill(kNavy);
    // The coastline runs along the whole beam.
    for (int k = 0; k < 4; ++k) {
        Vec2 previous;
        for (int i = 0; i <= 96; ++i) {
            const float t = float(i) / 96, x = t * s.w();
            const float y = 118 + 17 * float(k) + (26 - 5 * float(k)) * std::sin(t * 9.0f + 0.7f * float(k)) * (0.4f + 0.6f * std::abs(t - 0.5f) * 2);
            const Vec2 p{x, y};
            if (i > 0) s.canvas.line(previous, p, 5, 5, {kCoral.x, kCoral.y, kCoral.z, 0.30f - 0.05f * float(k)});
            previous = p;
        }
    }
    if (front) {
        s.canvas.text("KROMKA", {s.w() / 2, 140}, 92, kPaper, 0.5f, 1.45f);
        for (const float side : {-1.0f, 1.0f}) {
            s.canvas.text(side < 0 ? "START" : "FINISH", {s.w() / 2 + side * 760, 126}, 50, kCoral, 0.5f, 1.2f);
            s.canvas.rect({s.w() / 2 + side * 480 - 5, 50}, {s.w() / 2 + side * 480 + 5, 150}, kCoral, 4);
        }
    } else {
        s.canvas.text("KROMKA COASTAL RING", {s.w() / 2, 132}, 62, kPaper, 0.5f, 1.25f);
    }
}

void drawBanner(Sheet& s, std::string_view title, std::string_view line, Vec4 back, Vec4 accent, int motif) {
    s.fill(back);
    if (motif == 0)
        for (int k = 0; k < 5; ++k)
            for (int i = 0; i < 24; ++i) {
                const float x = 28 + float(i) * 7.0f, y = 52 + float(k) * 24;
                s.canvas.line({x, y + 9 * std::sin(float(i) * 0.75f + float(k))}, {x + 7, y + 9 * std::sin(float(i + 1) * 0.75f + float(k))}, 6, 6, accent);
            }
    if (motif == 1)
        for (int k = 0; k < 3; ++k) {
            const float y = 52 + float(k) * 34, half = 34 + float(k) * 14;
            const std::array p{Vec2{110, y - 26}, Vec2{110 + half, y + 26}, Vec2{110 - half, y + 26}};
            s.canvas.polygon(p, accent);
        }
    if (motif == 2) {
        s.canvas.circle({110, 100}, 24, accent);
        for (int k = 0; k < 12; ++k) {
            const float a = float(k) / 12 * 2 * kPi<float>;
            s.canvas.line(Vec2{110, 100} + Vec2{std::cos(a), std::sin(a)} * 38, Vec2{110, 100} + Vec2{std::cos(a), std::sin(a)} * (k % 2 ? 56.0f : 72.0f), 7, 4, accent);
        }
    }
    s.canvas.text(title, {226, 104}, 54, kPaper, 0, 1.25f);
    s.canvas.text(line, {228, 154}, 24, {kPaper.x, kPaper.y, kPaper.z, 0.85f}, 0, 1.1f);
    s.weather(0.30f, 570 + std::uint32_t(motif));
}

void drawWarning(Sheet& s, int symbol) {
    // Triangular sheet: the artwork fills the middle, the mesh corners match its vertices.
    s.fill(kRed);
    const std::array inner{Vec2{128, 38}, Vec2{229, 228}, Vec2{27, 228}};
    s.canvas.polygon(inner, {0.95f, 0.93f, 0.86f, 1});
    const auto path = [&](std::initializer_list<Vec2> points, float width) {
        const Vec2* previous = nullptr;
        for (const Vec2& p : points) {
            if (previous) s.canvas.line(*previous, p, width, width, kInk);
            previous = &p;
        }
    };
    if (symbol == 0) path({{118, 210}, {118, 176}, {138, 156}, {138, 128}, {122, 108}}, 13);
    if (symbol == 1) path({{98, 212}, {98, 156}, {110, 140}, {128, 134}, {146, 140}, {156, 156}, {156, 184}}, 13);
    if (symbol == 0) s.canvas.polygon(std::array{Vec2{108, 118}, Vec2{136, 102}, Vec2{114, 90}}, kInk);
    if (symbol == 1) s.canvas.polygon(std::array{Vec2{138, 182}, Vec2{174, 182}, Vec2{156, 208}}, kInk);
    if (symbol == 2) {
        s.canvas.polygon(std::array{Vec2{76, 210}, Vec2{76, 160}, Vec2{94, 134}, Vec2{128, 122}, Vec2{162, 134}, Vec2{180, 160}, Vec2{180, 210}}, kInk);
        s.canvas.polygon(std::array{Vec2{96, 210}, Vec2{100, 168}, Vec2{128, 148}, Vec2{156, 168}, Vec2{160, 210}}, {0.95f, 0.93f, 0.86f, 1});
        s.canvas.line({128, 206}, {128, 176}, 6, 4, kInk);
    }
    if (symbol == 3) {
        s.canvas.polygon(std::array{Vec2{66, 206}, Vec2{190, 206}, Vec2{66, 138}}, kInk);
        s.canvas.text("9%", {140, 150}, 34, kInk, 0.5f, 1.3f);
    }
    if (symbol == 4) {
        s.canvas.rect({104, 112}, {152, 146}, kInk, 9);
        s.canvas.rect({94, 134}, {162, 160}, kInk, 8);
        for (const float x : {108.0f, 148.0f}) path({{x, 172}, {x + 8, 182}, {x - 8, 194}, {x + 6, 208}}, 7);
    }
    s.weather(0.35f, 600 + std::uint32_t(symbol));
}

void drawMesh(Sheet& s, bool chainLink) {
    for (int y = 0; y < int(s.h()); ++y)
        for (int x = 0; x < int(s.w()); ++x) s.canvas.at(x, y) = {0.50f, 0.51f, 0.52f, 0};
    if (chainLink) {
        for (int k = -14; k < 28; ++k) {
            const float x = float(k) * 37.0f;
            s.canvas.line({x, -4}, {x + s.h() + 8, s.h() + 4}, 5.2f, 5.2f, {0.60f, 0.61f, 0.62f, 1});
            s.canvas.line({x + s.h() + 8, -4}, {x, s.h() + 4}, 5.2f, 5.2f, {0.52f, 0.53f, 0.55f, 1});
        }
    } else {
        for (int k = 0; k <= 12; ++k) s.canvas.rect({float(k) * s.w() / 12 - 5, 0}, {float(k) * s.w() / 12 + 5, s.h()}, {0.10f, 0.12f, 0.13f, 1});
        for (const float y : {30.0f, s.h() - 40.0f}) s.canvas.rect({0, y - 9}, {s.w(), y + 9}, {0.12f, 0.14f, 0.15f, 1});
    }
    s.canvas.rect({0, 0}, {s.w(), 7}, {0.45f, 0.46f, 0.47f, 1});
}

void drawSheet(SignId id, Sheet& s) {
    switch (id) {
        case SignId::Plate: drawPlate(s, "M 265 KR", "KR"); break;
        case SignId::PlateBlue: drawPlate(s, "V 040 LN", "LN"); break;
        case SignId::PlateGreen: drawPlate(s, "S 280 GT", "GT"); break;
        case SignId::PlateYellow: drawPlate(s, "I 016 SK", "SK"); break;
        case SignId::Board150: drawBoard(s, "150", 3); break;
        case SignId::Board100: drawBoard(s, "100", 2); break;
        case SignId::Board50: drawBoard(s, "50", 1); break;
        case SignId::ChevronLeft: drawChevron(s, false); break;
        case SignId::ChevronRight: drawChevron(s, true); break;
        case SignId::ArchFront: drawArch(s, true); break;
        case SignId::ArchBack: drawArch(s, false); break;
        case SignId::BannerSea: drawBanner(s, "PRIBOY", "YACHT CLUB AND SHIPYARD", {0.06f, 0.24f, 0.34f, 1}, {0.62f, 0.84f, 0.88f, 1}, 0); break;
        case SignId::BannerPine: drawBanner(s, "SALT AND PINE", "HERBAL TEA FROM THE PASS", {0.07f, 0.22f, 0.15f, 1}, {0.72f, 0.80f, 0.45f, 1}, 1); break;
        case SignId::BannerLight: drawBanner(s, "LIGHTHOUSE 1897", "TYRES FOR MOUNTAIN ROADS", {0.72f, 0.22f, 0.09f, 1}, {0.98f, 0.82f, 0.42f, 1}, 2); break;
        case SignId::WarnBend: drawWarning(s, 0); break;
        case SignId::WarnHairpin: drawWarning(s, 1); break;
        case SignId::WarnGallery: drawWarning(s, 2); break;
        case SignId::WarnSlope: drawWarning(s, 3); break;
        case SignId::WarnWet: drawWarning(s, 4); break;
        case SignId::SpeedAdvice:
            s.fill(kPaper);
            s.canvas.circle({128, 128}, 124, kRed);
            s.canvas.circle({128, 128}, 92, {0.95f, 0.94f, 0.90f, 1});
            s.canvas.text("40", {128, 162}, 68, kInk, 0.5f, 1.4f);
            s.weather(0.3f, 640);
            break;
        case SignId::Viewpoint:
            s.fill(kBlue);
            s.canvas.frame({8, 8}, {s.w() - 8, s.h() - 8}, kPaper, 14, 6);
            s.canvas.text("SCENIC", {s.w() / 2 + 40, 96}, 40, kPaper, 0.5f, 1.2f);
            s.canvas.text("VIEWPOINT", {s.w() / 2 + 40, 162}, 40, kPaper, 0.5f, 1.2f);
            s.canvas.circle({70, 108}, 30, kPaper);
            s.canvas.circle({70, 108}, 15, kBlue);
            s.weather(0.35f, 650);
            break;
        case SignId::PlaceName:
            s.fill(kPaper);
            s.canvas.frame({8, 8}, {s.w() - 8, s.h() - 8}, kInk, 14, 6);
            s.canvas.text("SALT COVE", {s.w() / 2, 98}, 38, kInk, 0.5f, 1.2f);
            s.canvas.text("VILLAGE AND HARBOUR", {s.w() / 2, 160}, 24, kInk, 0.5f, 1.1f);
            s.weather(0.35f, 660);
            break;
        case SignId::Kilometre:
            s.fill(kGreen);
            s.canvas.text("KM", {64, 56}, 26, kPaper, 0.5f, 1.2f);
            s.canvas.text("12", {64, 128}, 48, kPaper, 0.5f, 1.3f);
            s.weather(0.35f, 670);
            break;
        case SignId::Shop:
            s.fill({0.20f, 0.09f, 0.06f, 1});
            s.canvas.text("CAFE SHTIL", {s.w() / 2, 98}, 38, {0.98f, 0.86f, 0.62f, 1}, 0.5f, 1.2f);
            s.canvas.line({60, 124}, {s.w() - 60, 124}, 4, 4, {0.98f, 0.86f, 0.62f, 1});
            break;
        case SignId::Mesh: drawMesh(s, true); break;
        case SignId::Fence: drawMesh(s, false); break;
        case SignId::Count: break;
    }
}

}  // namespace

AtlasRect signRect(SignId id) {
    const Cell& c = kCells[std::size_t(id)];
    constexpr float inset = 1.5f, scale = 1.0f / float(kAtlasSize);
    return {{(float(c.x) + inset) * scale, (float(c.y) + inset) * scale}, {(float(c.x + c.width) - inset) * scale, (float(c.y + c.height) - inset) * scale}};
}

void buildSigns(WorldData& out) {
    Canvas atlas(kAtlasSize, kAtlasSize, {0.5f, 0.5f, 0.5f, 1});
    parallelFor(std::size_t(SignId::Count), [&](std::size_t i) {
        Sheet sheet{SignId(i)};
        drawSheet(SignId(i), sheet);
        const Cell& c = kCells[i];
        for (int y = 0; y < c.height; ++y)
            for (int x = 0; x < c.width; ++x) atlas.at(c.x + x, c.y + y) = sheet.canvas.at(x, y);
    });
    out.signs = {std::uint32_t(kAtlasSize), std::uint32_t(kAtlasSize), 1, 6, {}};
    appendLayer(out.signs, 0, atlas, false, false);
}

}  // namespace kromka
