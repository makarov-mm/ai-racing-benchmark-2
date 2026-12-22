#pragma once
// ============================================================================
// Procedural Multi-Archetype Vehicle Geometry Builder — Costa Veloce
// Builds four distinct, grayscale-recognizable sports cars:
//   0. PlayerRedCoupe  — Aurelia V6RS (balanced front-mid coupe, pedestal wing)
//   1. BlueMidEngine   — Tempesta MR-X (low wide cab-forward wedge, louvered deck)
//   2. GreenFastbackGT — Maranello GT4 (long-hood tapered-roof GT, 4 round lamps)
//   3. YellowHotHatch  — Fulmine RS3 (compact upright hot hatch, roof spoiler)
// Each car produces 5 submeshes:
//   1. bodyOpaque    : Clearcoat panels, aero, grilles, mirrors, optics, cabin
//   2. steeringWheel : Local-pivot sport steering wheel rotated by steer angle
//   3. bodyGlass     : Translucent tinted glazing for Fresnel/RT reflections
//   4. wheelRotating : Profiled grooved tire + archetype rim/spokes + lugs + rotor
//   5. brakeCaliper  : Non-rotating multi-piston brake caliper & upright
// ============================================================================

#include "core/MeshData.h"
#include "core/VehicleConfig.h"

namespace cv {

struct CarModelMeshes {
    MeshData bodyOpaque;
    MeshData steeringWheel;
    MeshData bodyGlass;
    MeshData wheelRotating;
    MeshData brakeCaliper;

    Vec3 steeringWheelPivot{ -0.36f, 0.24f, -0.34f };
    Vec3 steeringWheelAxis {  0.0f,  0.34f,  0.94f };
};

class CarMeshBuilder {
public:
    static CarModelMeshes build(const VehicleConfig& cfg,
                                CarArchetype archetype = CarArchetype::PlayerRedCoupe);
};

} // namespace cv
