// Immutable scene images: procedural materials, sky, tables and atlases.
#pragma once

#include <array>

#include "gfx/device.hpp"
#include "gfx/pipeline.hpp"
#include "world/world.hpp"

namespace kromka::gfx {

struct Samplers {
    VkSampler repeat{};    // trilinear with anisotropy
    VkSampler clamp{};     // trilinear without repeat
    VkSampler track{};     // repeat along the track, clamp across
    VkSampler aniso{};     // clamp with anisotropy
    VkSampler nearest{};
    VkSampler shadow{};    // hardware comparison

    void create(Device& device);
};

class SceneTextures {
public:
    SceneTextures(Device& device, PipelineLibrary& pipelines, const Samplers& samplers, const WorldData& world, std::uint32_t materialSize, std::uint32_t skySize);
    ~SceneTextures();
    SceneTextures(const SceneTextures&) = delete;
    SceneTextures& operator=(const SceneTextures&) = delete;

    // The tree views are captured after the meshes are uploaded.
    void bakeImpostors(VkDescriptorSet sceneSet, std::span<const std::uint32_t> dynamicOffsets, const WorldData& world, VkBuffer vertices, VkBuffer indices);

    Image albedo, normals, noise, brdf, sky;
    Image foliage, foliageNormals, signs, font, road, water, profile, heights;
    Image impostors, impostorNormals;
    Buffer skyState;  // sky harmonics and exposure

private:
    Image fromTexture(const TextureData& data, VkFormat format, const char* name);
    void bakeMaterials(PipelineLibrary& pipelines, const Samplers& samplers, std::uint32_t size);
    void bakeSky(PipelineLibrary& pipelines, const Samplers& samplers, const Vec3& sun, std::uint32_t size);

    Device& device_;
    PipelineLibrary& pipelines_;
};

inline constexpr std::uint32_t kImpostorAngles = 8;
inline constexpr std::uint32_t kImpostorSize = 256;

}  // namespace kromka::gfx
