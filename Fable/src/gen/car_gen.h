// Procedural models of the four cars: the player's "Avocet 45" coupe and three rivals with their
// own bodies (mid-engine sports car, fastback GT, upright hatchback). Every body is a loft built
// from its own cross-section curves, with real wheel arch cut-outs, glazing, lights, interior,
// wheels and brakes. Model space: +X forward, +Y up, +Z right, origin on the ground under the
// middle of the wheelbase. Paint is white in the mesh; the renderer tints it per car.
#pragma once
#include "../core/tuning.h"
#include "mesh.h"

namespace hr {

// car shader material ids (Vertex::m0); m1 = roughness, m2 = metallic, m3 = light channel
enum CarMat : uint8_t {
    kCarPaint = 0, kCarRubber, kCarPlastic, kCarAluminium, kCarDisc, kCarChrome, kCarLamp, kCarInterior,
    kCarFlat, kCarCaliper, kCarGrille, kCarGlass, kCarLens, kCarCarbon, kCarMirror,
};
enum CarLight : uint8_t { kLightNone = 0, kLightHead = 1, kLightTail = 2, kLightBrake = 3, kLightReverse = 4 };

struct CarPart {
    uint32_t firstIndex = 0, indexCount = 0;
};

struct CarShape {   // dimensions shared with the physics set-up and the clearance check
    float wheelbase = 2.65f, trackFront = 1.60f, trackRear = 1.62f;
    float wheelRadius = 0.335f, tyreWidthFront = 0.255f, tyreWidthRear = 0.285f;
    float archRadius = 0.412f, wellInnerFront = 0.46f, wellInnerRear = 0.50f;
    float length = 4.475f, width = 1.91f, height = 1.296f;
};

struct CarModel {
    MeshData mesh;
    CarPart body, glass, wheel, caliper, steering;
    Vec3 steeringPivot, steeringAxis;      // model space
    Vec3 headlight[2], taillight[2];       // lamp centres (left, right), model space
    CarShape shape;
    Aabb bounds;
    int id = kCarPlayer;
    float wheelWidth = 0.27f;
};

void buildCar(CarModel& car, int carId = kCarPlayer);
const char* carModelName(int carId);
// Body colour (linear RGB) and the amount of metal flake in the base coat (w).
Vec4 carPaint(int carId);
// The same colour for flat drawing (HUD markers, table rows), sRGB 0..1.
Vec3 carMarkerColor(int carId);

// Smallest gap between a front tyre and its wheel house over the whole steering range at the
// given suspension compression (metres; negative = interference). Used by the tests.
struct ClearanceReport {
    float radial = 0.0f;   // to the arch / liner
    float inner = 0.0f;    // to the inner wall of the wheel house
};
ClearanceReport wheelClearance(const CarShape& s, float steerLock, float compression);

}  // namespace hr
