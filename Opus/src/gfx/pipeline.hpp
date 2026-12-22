// Pipelines and descriptors. Set 0 is shared by all scene shaders, set 1 holds the inputs of a separate pass.
#pragma once

#include <map>
#include <string>
#include <string_view>
#include <vector>

#include "gfx/device.hpp"

namespace kromka::gfx {

// Vertex data layout. Attribute numbers match the locations in the shaders.
enum class VertexLayout : std::uint8_t {
    None,       // the shader generates the vertices
    Mesh,       // static mesh
    Instanced,  // mesh and a stream of instances
    Billboard,  // the same without normals: the plane of a distant tree
    Skid,       // tyre mark strips
};

enum class BlendMode : std::uint8_t { Opaque, Premultiplied, Additive, Maximum };

struct GraphicsDesc {
    std::string_view vertex, fragment;  // file names without .spv; an empty fragment name means depth only
    VertexLayout layout{VertexLayout::Mesh};
    std::vector<VkFormat> colors;
    VkFormat depth{VK_FORMAT_UNDEFINED};
    VkSampleCountFlagBits samples{VK_SAMPLE_COUNT_1_BIT};
    VkCullModeFlags cull{VK_CULL_MODE_BACK_BIT};
    bool depthWrite{true};
    VkCompareOp compare{VK_COMPARE_OP_GREATER_OR_EQUAL};  // reversed depth
    BlendMode blend{BlendMode::Opaque};
    std::vector<BlendMode> blends{};  // one per attachment when they differ
    std::uint32_t sampleMask{~0u};  // samples of a pixel that may be written
    bool alphaToCoverage{};
    bool depthBias{};
    bool depthClamp{};
    std::uint32_t variant{};  // specialization constant 0
    VkPipelineLayout pipelineLayout{};  // empty means the shared layout of the raster passes
};

// A resource that a pass binds to its own set 1.
struct PassInput {
    std::uint32_t binding{};
    VkDescriptorType type{};
    VkImageView view{};
    VkSampler sampler{};
    VkImageLayout layout{VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    VkBuffer buffer{};

    static PassInput sampled(std::uint32_t binding, VkImageView view, VkSampler sampler, VkImageLayout layout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL) {
        return {binding, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, view, sampler, layout, {}};
    }
    static PassInput storage(std::uint32_t binding, VkImageView view) { return {binding, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, view, {}, VK_IMAGE_LAYOUT_GENERAL, {}}; }
    static PassInput storage(std::uint32_t binding, VkBuffer buffer) { return {binding, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, {}, {}, {}, buffer}; }
};

class PipelineLibrary {
public:
    static constexpr std::uint32_t kPassSampled = 6;       // bindings 0..5
    static constexpr std::uint32_t kPassStorageImages = 2; // 6..7
    static constexpr std::uint32_t kPassBuffers = 2;       // 8..9
    static constexpr std::uint32_t kPushBytes = 128;

    PipelineLibrary(Device& device, std::filesystem::path shaderDirectory, std::span<const VkDescriptorSetLayoutBinding> sceneBindings);
    ~PipelineLibrary();
    PipelineLibrary(const PipelineLibrary&) = delete;
    PipelineLibrary& operator=(const PipelineLibrary&) = delete;

    VkPipeline graphics(const GraphicsDesc& desc);
    VkPipeline compute(std::string_view shader, std::uint32_t variant = 0);
    void destroy(VkPipeline& pipeline);  // for pipelines of a mode that can be switched off

    VkPipelineLayout layout() const { return layout_; }
    static constexpr VkPushConstantRange pushRange() { return {VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT | VK_SHADER_STAGE_COMPUTE_BIT, 0, kPushBytes}; }
    VkDescriptorSet allocateSceneSet();
    VkDescriptorSet allocatePassSet();
    void freePassSet(VkDescriptorSet set) const;
    VkDescriptorSetLayout sceneSetLayout() const { return sceneLayout_; }
    VkDescriptorSetLayout passSetLayout() const { return passLayout_; }
    void writePass(VkDescriptorSet set, std::span<const PassInput> inputs) const;

private:
    VkShaderModule module(std::string_view name);

    Device& device_;
    std::filesystem::path directory_;
    std::map<std::string, VkShaderModule, std::less<>> modules_;
    std::vector<VkPipeline> pipelines_;
    VkDescriptorSetLayout sceneLayout_{}, passLayout_{};
    VkPipelineLayout layout_{};
    VkDescriptorPool pool_{};
    VkPipelineCache cache_{};
};

}  // namespace kromka::gfx
