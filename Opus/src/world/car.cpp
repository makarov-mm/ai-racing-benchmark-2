// Assembles the four cars from their recipes and moves them into the shared world arrays.
#include "core/parallel.hpp"
#include "world/builders.hpp"
#include "world/car_parts.hpp"

namespace kromka {

void buildCars(const WorldContext& context) {
    struct Parts {
        CarMeshes fine, coarse;
    };
    std::array<Parts, kCarCount> parts;
    const std::array recipes{merrowRecipe(), volnaRecipe(), sosnaRecipe(), iskraRecipe()};
    parallelFor(kCarCount * 2, [&](std::size_t task) {
        const CarRecipe& recipe = recipes[task / 2];
        const MeshDetail detail = task % 2 == 0 ? MeshDetail::Fine : MeshDetail::Coarse;
        CarMeshes& out = task % 2 == 0 ? parts[task / 2].fine : parts[task / 2].coarse;
        const CarShape shape(recipe.design);
        buildCarBody(shape, out, detail);
        {
            CarToolkit kit(shape, out, recipe.plate, detail);
            recipe.parts(kit);
        }
        if (detail == MeshDetail::Fine) buildCarInterior(shape, recipe.cabin, out);
        buildCarWheels(recipe.wheels, out, detail);
    });
    for (std::size_t k = 0; k < kCarCount; ++k) {
        const auto& [fine, coarse] = parts[k];
        CarModel& car = context.out.cars[std::size_t(recipes[k].design.id)];
        car.body = context.add(fine.body);
        car.bounds = fine.body.bounds();
        car.glass = context.add(fine.glass);
        car.interior = context.add(fine.interior);
        car.farBody = context.add(coarse.body);
        for (std::size_t i = 0; i < 2; ++i) {
            car.wheel[i] = context.add(fine.wheel[i]);
            car.farWheel[i] = context.add(coarse.wheel[i]);
        }
        for (std::size_t i = 0; i < 4; ++i) car.hub[i] = context.add(fine.hub[i]);
        car.spokes = spokeCount(recipes[k].wheels.style);
        car.steeringWheel = context.add(fine.steeringWheel);
        car.steeringPivot = fine.steeringPivot;
        car.steeringAxis = fine.steeringAxis;
        car.headlights = fine.headlights;
        car.tailLights = fine.tailLights;
    }
}

}  // namespace kromka
