// Dynamic cube maps for the raster mode: every visible car has its own view of the surroundings with the other cars in it.
#pragma once

#include <array>
#include <functional>
#include <span>
#include <vector>

#include "gfx/pipeline.hpp"
#include "gfx/scene_textures.hpp"
#include "gfx/shader_types.hpp"

namespace kromka::gfx {

class ReflectionProbes {
public:
    static constexpr std::uint32_t kLevels = 6;
    static constexpr float kNear = 0.25f;

    struct Subject {
        Vec3 center;                 // capture point
        float importance{};          // apparent size of the car, 0 when it cannot be seen
        std::uint32_t generation{};  // changes with a teleport
    };
    struct Face {
        std::uint32_t car{}, face{};
        ViewData view;
    };
    struct Target {
        VkImageView color{}, depth{};
        VkExtent2D extent{};
    };

    ReflectionProbes(Device& device, PipelineLibrary& pipelines, const Samplers& samplers, std::span<const std::uint32_t, kMaxCars> sizes);
    ~ReflectionProbes();
    ReflectionProbes(const ReflectionProbes&) = delete;
    ReflectionProbes& operator=(const ReflectionProbes&) = delete;

    void forget() { cars_ = {}; }  // everything is captured anew
    // Chooses the faces for this frame: a new car gets all six at once, the others share the budget by size and age.
    std::span<const Face> plan(std::span<const Subject> subjects, int budget);
    // Draws the planned faces with the callback and filters the rough levels.
    void record(VkCommandBuffer cmd, const std::function<void(std::size_t index, const Target& target)>& draw);

    VkImageView view(std::size_t car) const { return images_[car].view; }
    const std::array<Vec4, 6>& positions(std::size_t car) const { return cars_[car].positions; }

private:
    struct Car {
        bool ready{};
        std::uint32_t generation{};
        std::array<Vec4, 6> positions{};
        std::array<std::uint32_t, 6> age{};
    };

    Device& device_;
    PipelineLibrary& pipelines_;
    VkPipeline filter_{};
    std::array<Image, kMaxCars> images_, depths_;
    std::array<std::array<VkImageView, 6>, kMaxCars> faceViews_{};
    std::array<std::array<VkDescriptorSet, kLevels - 1>, kMaxCars> filterSets_{};
    std::array<Car, kMaxCars> cars_{};
    std::vector<Face> planned_;
};

}  // namespace kromka::gfx
