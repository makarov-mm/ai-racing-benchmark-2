// The four cars of the race. Geometry differs from car to car; power, brakes and grip per kilogram are the same.
#pragma once

#include <string_view>

#include "sim/vehicle_config.hpp"

namespace kromka {

enum class CarId : std::uint8_t { Merrow, Volna, Sosna, Iskra };
inline constexpr std::size_t kCarCount = 4;

struct CarInfo {
    std::string_view name;    // make and model
    std::string_view driver;  // name in the tables
    std::string_view plate;
    double wheelbase() const { return config.front.position - config.rear.position; }
    VehicleConfig config;
};

namespace detail {

// Low mid-engine sports car: wide track, short front overhang, a little more load on the rear axle.
constexpr VehicleConfig volna() {
    VehicleConfig c;
    c.length = 4.44, c.width = 2.00, c.height = 1.14;
    c.centerOfMassHeight = 0.44;
    c.front.position = 1.38, c.front.halfTrack = 0.850;
    c.rear.position = -1.27, c.rear.halfTrack = 0.840;
    c.scaleMass(1425);
    c.hull = BodyHull::make(-2.32, 2.12, 1.00, 0.70, 0.95, 0.42, 0.84, 0.985, 0.26, 0.70);
    return c;
}

// Long-hood fastback: the longest wheelbase and the calmest yaw.
constexpr VehicleConfig sosna() {
    VehicleConfig c;
    c.length = 4.70, c.width = 1.92, c.height = 1.29;
    c.wheelRadius = 0.345;
    c.gearbox.finalDrive *= 0.345 / 0.340;
    c.centerOfMassHeight = 0.48;
    c.front.position = 1.40, c.front.halfTrack = 0.812;
    c.rear.position = -1.40, c.rear.halfTrack = 0.808;
    c.inertia = {2230, 2480, 545};
    c.scaleMass(1495);
    c.hull = BodyHull::make(-2.27, 2.43, 0.965, 0.70, 0.93, 0.36, 0.74, 0.93, 0.36, 0.81);
    return c;
}

// Upright hatchback: short, narrow and tall.
constexpr VehicleConfig iskra() {
    VehicleConfig c;
    c.length = 4.02, c.width = 1.80, c.height = 1.46;
    c.wheelRadius = 0.325;
    c.gearbox.finalDrive *= 0.325 / 0.340;
    c.centerOfMassHeight = 0.49;
    c.front.position = 1.24, c.front.halfTrack = 0.765;
    c.rear.position = -1.30, c.rear.halfTrack = 0.760;
    c.inertia = {1830, 2060, 530};
    c.scaleMass(1345);
    c.hull = BodyHull::make(-2.06, 1.96, 0.905, 0.66, 0.875, 0.30, 0.78, 0.89, 0.20, 0.97);
    return c;
}

}  // namespace detail

inline constexpr std::array<CarInfo, kCarCount> kCars{{
    {"MERROW 265", "PLAYER", "M 265 KR", kVehicle},
    {"VOLNA R", "BLUE", "V 040 LN", detail::volna()},
    {"SOSNA GT", "GREEN", "S 280 GT", detail::sosna()},
    {"ISKRA 16", "YELLOW", "I 016 SK", detail::iskra()},
}};
constexpr const CarInfo& carInfo(CarId id) { return kCars[std::size_t(id)]; }

}  // namespace kromka
