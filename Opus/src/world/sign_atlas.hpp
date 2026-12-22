// Atlas of boards, signs and number plates: one table defines the position of every sheet and inscription.
#pragma once

#include "core/math.hpp"

namespace kromka {

enum class SignId : std::uint8_t {
    Plate,        // number plate of the player
    Board150, Board100, Board50,
    ChevronLeft, ChevronRight,
    ArchFront, ArchBack,
    BannerSea, BannerPine, BannerLight,
    WarnBend, WarnHairpin, WarnGallery, WarnSlope, WarnWet,
    SpeedAdvice, Viewpoint, PlaceName, Kilometre, Shop,
    Mesh,         // chain-link mesh with alpha cut-outs
    Fence,        // fence grille with cut-outs
    PlateBlue, PlateGreen, PlateYellow,
    Count,
};

struct AtlasRect {
    Vec2 lo, hi;  // upper-left and lower-right corners as atlas fractions
};
AtlasRect signRect(SignId id);

}  // namespace kromka
