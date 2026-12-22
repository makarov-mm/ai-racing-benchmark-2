#include "gfx/pipeline.hpp"

#include <array>
#include <cstddef>
#include <format>
#include <fstream>

#include "core/log.hpp"
#include "world/mesh.hpp"

namespace kromka::gfx {
namespace {

struct VertexInput {
    std::vector<VkVertexInputBindingDescription> bindings;
    std::vector<VkVertexInputAttributeDescription> attributes;
};

VertexInput describe(VertexLayout layout) {
    VertexInput in;
    const bool instanced = layout == VertexLayout::Instanced || layout == VertexLayout::Billboard;
    if (layout == VertexLayout::Mesh || instanced) {
        in.bindings.push_back({0, sizeof(Vertex), VK_VERTEX_INPUT_RATE_VERTEX});
        in.attributes = {{0, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(Vertex, position)},
                         {1, 0, VK_FORMAT_R16G16B16A16_SNORM, offsetof(Vertex, normal)},
                         {2, 0, VK_FORMAT_R32G32_SFLOAT, offsetof(Vertex, uv)},
                         {3, 0, VK_FORMAT_R8G8B8A8_UNORM, offsetof(Vertex, color)}};
    }
    if (layout == VertexLayout::Billboard) std::erase_if(in.attributes, [](const VkVertexInputAttributeDescription& a) { return a.location == 1; });
    if (instanced) {
        in.bindings.push_back({1, sizeof(Instance), VK_VERTEX_INPUT_RATE_INSTANCE});
        in.attributes.push_back({4, 1, VK_FORMAT_R32G32B32A32_SFLOAT, offsetof(Instance, position)});
        in.attributes.push_back({5, 1, VK_FORMAT_R32G32B32A32_SFLOAT, offsetof(Instance, rotation)});
    }
    if (layout == VertexLayout::Skid) {
        in.bindings.push_back({0, sizeof(SkidVertex), VK_VERTEX_INPUT_RATE_VERTEX});
        in.attributes = {{0, 0, VK_FORMAT_R32G32B32A32_SFLOAT, offsetof(SkidVertex, position)}, {1, 0, VK_FORMAT_R32G32B32A32_SFLOAT, offsetof(SkidVertex, data)}};
    }
    return in;
}

VkPipelineColorBlendAttachmentState blendState(BlendMode mode) {
    VkPipelineColorBlendAttachmentState b{};
    b.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT | VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
    if (mode == BlendMode::Opaque) return b;
    b.blendEnable = VK_TRUE;
    b.srcColorBlendFactor = b.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
    b.dstColorBlendFactor = b.dstAlphaBlendFactor = mode == BlendMode::Premultiplied ? VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA : VK_BLEND_FACTOR_ONE;
    b.colorBlendOp = b.alphaBlendOp = mode == BlendMode::Maximum ? VK_BLEND_OP_MAX : VK_BLEND_OP_ADD;
    return b;
}

}  // namespace

PipelineLibrary::PipelineLibrary(Device& device, std::filesystem::path shaderDirectory, std::span<const VkDescriptorSetLayoutBinding> sceneBindings)
    : device_(device), directory_(std::move(shaderDirectory)) {
    VkDescriptorSetLayoutCreateInfo info{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    // Unfilled bindings are allowed as long as the shader does not read them.
    std::vector<VkDescriptorBindingFlags> flags(sceneBindings.size(), VK_DESCRIPTOR_BINDING_PARTIALLY_BOUND_BIT);
    VkDescriptorSetLayoutBindingFlagsCreateInfo flagsInfo{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_BINDING_FLAGS_CREATE_INFO, nullptr, std::uint32_t(flags.size()), flags.data()};
    info.pNext = &flagsInfo;
    info.bindingCount = std::uint32_t(sceneBindings.size());
    info.pBindings = sceneBindings.data();
    check(vkCreateDescriptorSetLayout(device_.handle(), &info, nullptr, &sceneLayout_), "Shared set layout");

    constexpr VkShaderStageFlags stages = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT | VK_SHADER_STAGE_COMPUTE_BIT;
    std::vector<VkDescriptorSetLayoutBinding> pass;
    for (std::uint32_t i = 0; i < kPassSampled + kPassStorageImages + kPassBuffers; ++i) {
        const VkDescriptorType type = i < kPassSampled                       ? VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER
                                      : i < kPassSampled + kPassStorageImages ? VK_DESCRIPTOR_TYPE_STORAGE_IMAGE
                                                                              : VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        pass.push_back({i, type, 1, stages, nullptr});
    }
    flags.assign(pass.size(), VK_DESCRIPTOR_BINDING_PARTIALLY_BOUND_BIT);
    flagsInfo.bindingCount = std::uint32_t(flags.size());
    flagsInfo.pBindingFlags = flags.data();
    info.bindingCount = std::uint32_t(pass.size());
    info.pBindings = pass.data();
    check(vkCreateDescriptorSetLayout(device_.handle(), &info, nullptr, &passLayout_), "Pass set layout");

    const std::array layouts{sceneLayout_, passLayout_};
    const VkPushConstantRange push = pushRange();
    VkPipelineLayoutCreateInfo layoutInfo{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    layoutInfo.setLayoutCount = std::uint32_t(layouts.size());
    layoutInfo.pSetLayouts = layouts.data();
    layoutInfo.pushConstantRangeCount = 1;
    layoutInfo.pPushConstantRanges = &push;
    check(vkCreatePipelineLayout(device_.handle(), &layoutInfo, nullptr, &layout_), "Pipeline layout");

    constexpr std::uint32_t sets = 256;
    const std::array sizes{VkDescriptorPoolSize{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, sets * kPassSampled}, VkDescriptorPoolSize{VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, sets * kPassStorageImages},
                           VkDescriptorPoolSize{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, sets * kPassBuffers}, VkDescriptorPoolSize{VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC, 16}};
    VkDescriptorPoolCreateInfo poolInfo{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    poolInfo.flags = VK_DESCRIPTOR_POOL_CREATE_FREE_DESCRIPTOR_SET_BIT;  // the resources of a reflection mode go away with it
    poolInfo.maxSets = sets;
    poolInfo.poolSizeCount = std::uint32_t(sizes.size());
    poolInfo.pPoolSizes = sizes.data();
    check(vkCreateDescriptorPool(device_.handle(), &poolInfo, nullptr, &pool_), "Descriptor pool");
    const VkPipelineCacheCreateInfo cacheInfo{VK_STRUCTURE_TYPE_PIPELINE_CACHE_CREATE_INFO};
    check(vkCreatePipelineCache(device_.handle(), &cacheInfo, nullptr, &cache_), "Pipeline cache");
}

PipelineLibrary::~PipelineLibrary() {
    for (const VkPipeline p : pipelines_) vkDestroyPipeline(device_.handle(), p, nullptr);
    for (const auto& [name, m] : modules_) vkDestroyShaderModule(device_.handle(), m, nullptr);
    vkDestroyPipelineCache(device_.handle(), cache_, nullptr);
    vkDestroyDescriptorPool(device_.handle(), pool_, nullptr);
    vkDestroyPipelineLayout(device_.handle(), layout_, nullptr);
    vkDestroyDescriptorSetLayout(device_.handle(), passLayout_, nullptr);
    vkDestroyDescriptorSetLayout(device_.handle(), sceneLayout_, nullptr);
}

VkShaderModule PipelineLibrary::module(std::string_view name) {
    if (const auto it = modules_.find(name); it != modules_.end()) return it->second;
    const std::filesystem::path path = directory_ / (std::string(name) + ".spv");
    std::ifstream file(path, std::ios::binary | std::ios::ate);
    if (!file) {
        log::info("Not found: {}", path.string());
        throw GfxError(std::format("the shader file {} is missing", path.filename().string()));
    }
    std::vector<std::uint32_t> code(std::size_t(file.tellg()) / 4);
    file.seekg(0);
    file.read(reinterpret_cast<char*>(code.data()), std::streamsize(code.size() * 4));
    VkShaderModuleCreateInfo info{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    info.codeSize = code.size() * 4;
    info.pCode = code.data();
    VkShaderModule created{};
    check(vkCreateShaderModule(device_.handle(), &info, nullptr, &created), "Creating a shader");
    return modules_.emplace(std::string(name), created).first->second;
}

VkPipeline PipelineLibrary::graphics(const GraphicsDesc& desc) {
    const VkSpecializationMapEntry entry{0, 0, sizeof(std::uint32_t)};
    const VkSpecializationInfo specialization{1, &entry, sizeof(std::uint32_t), &desc.variant};
    std::vector<VkPipelineShaderStageCreateInfo> stages;
    const auto addStage = [&](VkShaderStageFlagBits stage, std::string_view name) {
        VkPipelineShaderStageCreateInfo s{VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
        s.stage = stage;
        s.module = module(name);
        s.pName = "main";
        s.pSpecializationInfo = &specialization;
        stages.push_back(s);
    };
    addStage(VK_SHADER_STAGE_VERTEX_BIT, desc.vertex);
    if (!desc.fragment.empty()) addStage(VK_SHADER_STAGE_FRAGMENT_BIT, desc.fragment);

    const VertexInput input = describe(desc.layout);
    VkPipelineVertexInputStateCreateInfo vertex{VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO};
    vertex.vertexBindingDescriptionCount = std::uint32_t(input.bindings.size());
    vertex.pVertexBindingDescriptions = input.bindings.data();
    vertex.vertexAttributeDescriptionCount = std::uint32_t(input.attributes.size());
    vertex.pVertexAttributeDescriptions = input.attributes.data();
    VkPipelineInputAssemblyStateCreateInfo assembly{VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO};
    assembly.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    VkPipelineViewportStateCreateInfo viewport{VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO};
    viewport.viewportCount = viewport.scissorCount = 1;
    VkPipelineRasterizationStateCreateInfo raster{VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO};
    raster.polygonMode = VK_POLYGON_MODE_FILL;
    raster.cullMode = desc.cull;
    raster.frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE;
    raster.depthBiasEnable = desc.depthBias;
    raster.depthClampEnable = desc.depthClamp;
    raster.lineWidth = 1;
    VkPipelineMultisampleStateCreateInfo multisample{VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO};
    multisample.rasterizationSamples = desc.samples;
    multisample.pSampleMask = &desc.sampleMask;
    multisample.alphaToCoverageEnable = desc.alphaToCoverage && desc.samples != VK_SAMPLE_COUNT_1_BIT;
    VkPipelineDepthStencilStateCreateInfo depth{VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO};
    depth.depthTestEnable = desc.depth != VK_FORMAT_UNDEFINED;
    depth.depthWriteEnable = desc.depthWrite && depth.depthTestEnable;
    depth.depthCompareOp = desc.compare;
    std::vector<VkPipelineColorBlendAttachmentState> blends(desc.colors.size(), blendState(desc.blend));
    for (std::size_t i = 0; i < desc.blends.size(); ++i) blends[i] = blendState(desc.blends[i]);
    VkPipelineColorBlendStateCreateInfo blend{VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO};
    blend.attachmentCount = std::uint32_t(blends.size());
    blend.pAttachments = blends.data();
    // The winding flips in mirrored passes, all other state is shared with the main pass.
    std::vector<VkDynamicState> dynamicStates{VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR, VK_DYNAMIC_STATE_FRONT_FACE};
    if (desc.depthBias) dynamicStates.push_back(VK_DYNAMIC_STATE_DEPTH_BIAS);
    VkPipelineDynamicStateCreateInfo dynamic{VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO};
    dynamic.dynamicStateCount = std::uint32_t(dynamicStates.size());
    dynamic.pDynamicStates = dynamicStates.data();
    VkPipelineRenderingCreateInfo rendering{VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO};
    rendering.colorAttachmentCount = std::uint32_t(desc.colors.size());
    rendering.pColorAttachmentFormats = desc.colors.data();
    rendering.depthAttachmentFormat = desc.depth;

    VkGraphicsPipelineCreateInfo info{VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO};
    info.pNext = &rendering;
    info.stageCount = std::uint32_t(stages.size());
    info.pStages = stages.data();
    info.pVertexInputState = &vertex;
    info.pInputAssemblyState = &assembly;
    info.pViewportState = &viewport;
    info.pRasterizationState = &raster;
    info.pMultisampleState = &multisample;
    info.pDepthStencilState = &depth;
    info.pColorBlendState = &blend;
    info.pDynamicState = &dynamic;
    info.layout = desc.pipelineLayout ? desc.pipelineLayout : layout_;
    VkPipeline created{};
    check(vkCreateGraphicsPipelines(device_.handle(), cache_, 1, &info, nullptr, &created), std::format("Pipeline {} / {}", desc.vertex, desc.fragment).c_str());
    pipelines_.push_back(created);
    return created;
}

VkPipeline PipelineLibrary::compute(std::string_view shader, std::uint32_t variant) {
    const VkSpecializationMapEntry entry{0, 0, sizeof(std::uint32_t)};
    const VkSpecializationInfo specialization{1, &entry, sizeof(std::uint32_t), &variant};
    VkComputePipelineCreateInfo info{VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
    info.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
    info.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    info.stage.module = module(shader);
    info.stage.pName = "main";
    info.stage.pSpecializationInfo = &specialization;
    info.layout = layout_;
    VkPipeline created{};
    check(vkCreateComputePipelines(device_.handle(), cache_, 1, &info, nullptr, &created), std::format("Compute pipeline {}", shader).c_str());
    pipelines_.push_back(created);
    return created;
}

void PipelineLibrary::destroy(VkPipeline& pipeline) {
    if (std::erase(pipelines_, pipeline) > 0) vkDestroyPipeline(device_.handle(), pipeline, nullptr);
    pipeline = {};
}

namespace {
VkDescriptorSet allocate(VkDevice device, VkDescriptorPool pool, VkDescriptorSetLayout layout) {
    VkDescriptorSetAllocateInfo info{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    info.descriptorPool = pool;
    info.descriptorSetCount = 1;
    info.pSetLayouts = &layout;
    VkDescriptorSet set{};
    check(vkAllocateDescriptorSets(device, &info, &set), "Allocating a descriptor set");
    return set;
}
}  // namespace

VkDescriptorSet PipelineLibrary::allocateSceneSet() { return allocate(device_.handle(), pool_, sceneLayout_); }
VkDescriptorSet PipelineLibrary::allocatePassSet() { return allocate(device_.handle(), pool_, passLayout_); }
void PipelineLibrary::freePassSet(VkDescriptorSet set) const {
    if (set) vkFreeDescriptorSets(device_.handle(), pool_, 1, &set);
}

void PipelineLibrary::writePass(VkDescriptorSet set, std::span<const PassInput> inputs) const {
    std::vector<VkDescriptorImageInfo> images(inputs.size());
    std::vector<VkDescriptorBufferInfo> buffers(inputs.size());
    std::vector<VkWriteDescriptorSet> writes;
    for (std::size_t i = 0; i < inputs.size(); ++i) {
        const PassInput& in = inputs[i];
        images[i] = {in.sampler, in.view, in.layout};
        buffers[i] = {in.buffer, 0, VK_WHOLE_SIZE};
        VkWriteDescriptorSet w{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
        w.dstSet = set;
        w.dstBinding = in.binding;
        w.descriptorCount = 1;
        w.descriptorType = in.type;
        w.pImageInfo = &images[i];
        w.pBufferInfo = &buffers[i];
        writes.push_back(w);
    }
    vkUpdateDescriptorSets(device_.handle(), std::uint32_t(writes.size()), writes.data(), 0, nullptr);
}

}  // namespace kromka::gfx
