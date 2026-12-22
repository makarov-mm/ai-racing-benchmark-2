#include "world/materials.hpp"

namespace kromka {

std::vector<MaterialData> materialTable() {
    // Texture layers: 1 concrete, 6 metal, 7 plaster, 8 bark, 9 roof tiles, 10 masonry.
    constexpr float tri = float(kMaterialTriplanar);
    std::vector<MaterialData> t(static_cast<std::size_t>(Material::Count));
    const auto set = [&](Material m, MaterialData d) { t[std::size_t(m)] = d; };
    set(Material::Concrete, {{1, 1, 1, 1}, {1, 1 / 2.4f, 0, 1.0f}, {0, 0, 0, tri}});
    set(Material::ConcreteDark, {{0.55f, 0.55f, 0.56f, 1}, {1, 1 / 3.1f, 0, 1.0f}, {0, 0, 0, tri}});
    set(Material::Plaster, {{0.95f, 0.93f, 0.88f, 1}, {7, 1 / 2.0f, 0, 0.8f}, {0, 0, 0, tri}});
    set(Material::PlasterWarm, {{0.92f, 0.74f, 0.52f, 1}, {7, 1 / 2.0f, 0, 0.8f}, {0, 0, 0, tri}});
    set(Material::Masonry, {{1, 1, 1, 1}, {10, 1 / 2.2f, 0, 1.0f}, {0, 0, 0, tri}});
    set(Material::RoofTiles, {{1, 1, 1, 1}, {9, 1 / 1.3f, 0, 1.0f}, {0, 0, 0, 0}});
    set(Material::GalvanizedSteel, {{0.98f, 0.95f, 0.90f, 1.15f}, {6, 1, 0.60f, 0.6f}, {0, 0, 0, 0}});  // a weathered zinc coat is half matt
    set(Material::PaintedMetal, {{1, 1, 1, 0.62f}, {7, 1 / 1.5f, 0, 0.12f}, {0, 0, 0, 0}});
    set(Material::DarkMetal, {{0.16f, 0.165f, 0.175f, 1.1f}, {6, 1, 0.75f, 0.4f}, {0, 0, 0, 0}});
    set(Material::Wood, {{0.95f, 0.72f, 0.50f, 1}, {8, 1 / 1.1f, 0, 0.35f}, {0, 0, 0, 0}});
    set(Material::Plastic, {{1, 1, 1, 0.75f}, {7, 1 / 1.0f, 0, 0.10f}, {0, 0, 0, 0}});
    set(Material::Reflector, {{1, 1, 1, 0.25f}, {7, 1, 0, 0}, {0.35f, 0.35f, 0.35f, 0}});
    set(Material::LampWarm, {{1, 1, 1, 0.5f}, {7, 1, 0, 0}, {26, 17, 8.5f, 0}});
    set(Material::LampCold, {{1, 1, 1, 0.5f}, {7, 1, 0, 0}, {20, 23, 26, 0}});
    set(Material::SignalRed, {{1, 1, 1, 0.4f}, {7, 1, 0, 0}, {16, 0.5f, 0.2f, 0}});
    set(Material::SignalGreen, {{1, 1, 1, 0.4f}, {7, 1, 0, 0}, {0.6f, 11, 3.5f, 0}});
    set(Material::SignalAmber, {{1, 1, 1, 0.4f}, {7, 1, 0, 0}, {15, 6.0f, 0.4f, float(kMaterialBlink)}});
    set(Material::StartLight, {{0.10f, 0.03f, 0.03f, 0.4f}, {7, 1, 0, 0}, {5.5f, 0.10f, 0.04f, float(kMaterialStart)}});
    set(Material::Atlas, {{1, 1, 1, 0.55f}, {0, 1, 0, 0}, {0, 0, 0, float(kMaterialAtlas)}});
    set(Material::AtlasCutout, {{1, 1, 1, 0.55f}, {0, 1, 0.6f, 0}, {0, 0, 0, float(kMaterialAtlas | kMaterialCutout)}});
    set(Material::WindowGlass, {{0.035f, 0.045f, 0.055f, 0.10f}, {7, 1, 0.0f, 0}, {0, 0, 0, 0}});
    set(Material::Bark, {{1, 1, 1, 1}, {8, 1, 0, 1.0f}, {0, 0, 0, 0}});
    set(Material::Fabric, {{1, 1, 1, 1.15f}, {7, 1 / 0.6f, 0, 0.5f}, {0, 0, 0, 0}});
    set(Material::TyreWall, {{0.028f, 0.028f, 0.030f, 1.1f}, {7, 1, 0, 0.5f}, {0, 0, 0, 0}});
    return t;
}

}  // namespace kromka
