#include "gfx/scene_textures.hpp"

#include <algorithm>
#include <cmath>

#include "core/log.hpp"

namespace kromka::gfx {

void Samplers::create(Device& device) {
    VkSamplerCreateInfo info{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
    info.magFilter = info.minFilter = VK_FILTER_LINEAR;
    info.mipmapMode = VK_SAMPLER_MIPMAP_MODE_LINEAR;
    info.maxLod = VK_LOD_CLAMP_NONE;
    info.anisotropyEnable = VK_TRUE;
    info.maxAnisotropy = std::min(12.0f, device.properties().limits.maxSamplerAnisotropy);
    repeat = device.createSampler(info);
    info.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    track = device.createSampler(info);
    info.addressModeU = info.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    aniso = device.createSampler(info);
    info.anisotropyEnable = VK_FALSE;
    clamp = device.createSampler(info);
    info.compareEnable = VK_TRUE;
    info.compareOp = VK_COMPARE_OP_GREATER_OR_EQUAL;
    shadow = device.createSampler(info);
    info.compareEnable = VK_FALSE;
    info.magFilter = info.minFilter = VK_FILTER_NEAREST;
    info.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
    nearest = device.createSampler(info);
}

namespace {

constexpr std::uint32_t kMaterialLayers = 14;

// Tile size and relief height of every material in metres; the layer order is defined in scene.glsl.
constexpr std::array<Vec2, kMaterialLayers> kMaterialRelief{{
    {1.6f, 0.0026f},  // asphalt
    {2.4f, 0.012f},   // concrete
    {4.6f, 0.30f},    // rock
    {1.3f, 0.022f},   // gravel
    {2.0f, 0.045f},   // grass
    {2.4f, 0.040f},   // litter
    {1.0f, 0.004f},   // metal
    {2.0f, 0.007f},   // plaster
    {1.0f, 0.045f},   // bark
    {1.3f, 0.070f},   // roof tiles
    {2.2f, 0.050f},   // masonry
    {2.6f, 0.050f},   // beach
    {1.0f, 0.075f},   // waves
    {8.0f, 0.001f},   // cracks
}};

struct ComputePush {
    Vec4 a, b;
};

void dispatch(VkCommandBuffer cmd, VkPipelineLayout layout, VkPipeline pipeline, VkDescriptorSet set, const ComputePush& push, std::uint32_t width, std::uint32_t height,
              std::uint32_t layers = 1) {
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pipeline);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, layout, 1, 1, &set, 0, nullptr);
    vkCmdPushConstants(cmd, layout, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT | VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(push), &push);
    vkCmdDispatch(cmd, (width + 7) / 8, (height + 7) / 8, layers);
}

}  // namespace

SceneTextures::SceneTextures(Device& device, PipelineLibrary& pipelines, const Samplers& samplers, const WorldData& world, std::uint32_t materialSize, std::uint32_t skySize)
    : device_(device), pipelines_(pipelines) {
    skyState = device_.createBuffer(sizeof(Vec4) * 10, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, false, "Sky state");
    bakeMaterials(pipelines, samplers, materialSize);
    bakeSky(pipelines, samplers, world.sunDirection, skySize);

    foliage = fromTexture(world.foliageColor, VK_FORMAT_R8G8B8A8_SRGB, "Foliage");
    foliageNormals = fromTexture(world.foliageNormal, VK_FORMAT_R8G8B8A8_UNORM, "Foliage normals");
    signs = fromTexture(world.signs, VK_FORMAT_R8G8B8A8_SRGB, "Signs");
    font = fromTexture(world.font, VK_FORMAT_R8_UNORM, "Font");
    road = fromTexture(world.roadMap, VK_FORMAT_R8G8B8A8_UNORM, "Road map");
    water = fromTexture(world.water, VK_FORMAT_R16G16_SFLOAT, "Water depth");

    profile = device_.createImage({VK_FORMAT_R32G32B32A32_SFLOAT, world.profileWidth, 3, 1, 1, VK_SAMPLE_COUNT_1_BIT, VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT, false, false,
                                   VK_FORMAT_UNDEFINED, "Track profile"});
    const std::array profileUpload{Device::ImageUpload{0, 0, bytesOf(world.profile)}};
    device_.upload(profile, profileUpload, false);
    heights = device_.createImage({VK_FORMAT_R32_SFLOAT, world.heightSize, world.heightSize, 1, 1, VK_SAMPLE_COUNT_1_BIT, VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT, false, false,
                                   VK_FORMAT_UNDEFINED, "Terrain heights"});
    const std::array heightUpload{Device::ImageUpload{0, 0, bytesOf(world.heights)}};
    device_.upload(heights, heightUpload, false);
}

SceneTextures::~SceneTextures() {
    for (Image* image : {&albedo, &normals, &noise, &brdf, &sky, &foliage, &foliageNormals, &signs, &font, &road, &water, &profile, &heights, &impostors, &impostorNormals}) device_.destroy(*image);
    device_.destroy(skyState);
}

Image SceneTextures::fromTexture(const TextureData& data, VkFormat format, const char* name) {
    Image image = device_.createImage({format, data.width, data.height, data.mips, data.layers, VK_SAMPLE_COUNT_1_BIT, VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT, false,
                                       data.layers > 1, VK_FORMAT_UNDEFINED, name});
    std::vector<Device::ImageUpload> parts;
    for (std::uint32_t mip = 0; mip < data.mips; ++mip)
        for (std::uint32_t layer = 0; layer < data.layers; ++layer) parts.push_back({mip, layer, bytesOf(data.levels[mip * data.layers + layer])});
    device_.upload(image, parts, false);
    return image;
}

void SceneTextures::bakeMaterials(PipelineLibrary& pipelines, const Samplers& samplers, std::uint32_t size) {
    constexpr VkImageUsageFlags usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    const std::uint32_t mips = mipCount(size, size);
    // Writing goes to the UNORM view, reading through sRGB: mip levels are averaged in linear space.
    albedo = device_.createImage({VK_FORMAT_R8G8B8A8_SRGB, size, size, mips, kMaterialLayers, VK_SAMPLE_COUNT_1_BIT, usage, false, true, VK_FORMAT_R8G8B8A8_UNORM, "Materials: colour"});
    normals = device_.createImage({VK_FORMAT_R8G8B8A8_UNORM, size, size, mips, kMaterialLayers, VK_SAMPLE_COUNT_1_BIT, usage, false, true, VK_FORMAT_UNDEFINED, "Materials: relief"});
    noise = device_.createImage({VK_FORMAT_R8G8B8A8_UNORM, 512, 512, mipCount(512, 512), 1, VK_SAMPLE_COUNT_1_BIT, usage, false, false, VK_FORMAT_UNDEFINED, "Noise"});
    brdf = device_.createImage({VK_FORMAT_R16G16B16A16_SFLOAT, 64, 64, 1, 1, VK_SAMPLE_COUNT_1_BIT, usage, false, false, VK_FORMAT_UNDEFINED, "BRDF table"});
    Image height = device_.createImage({VK_FORMAT_R16G16B16A16_SFLOAT, size, size, 1, 1, VK_SAMPLE_COUNT_1_BIT, usage, false, false, VK_FORMAT_UNDEFINED, "Material heights"});

    const VkImageView albedoTarget = device_.createView(albedo, VK_IMAGE_VIEW_TYPE_2D_ARRAY, {0, 1}, VK_FORMAT_R8G8B8A8_UNORM);
    const VkImageView normalTarget = device_.createView(normals, VK_IMAGE_VIEW_TYPE_2D_ARRAY, {0, 1});
    const VkImageView noiseTarget = device_.createView(noise, VK_IMAGE_VIEW_TYPE_2D, {0, 1});
    const VkPipeline heightPass = pipelines.compute("material_height.comp"), colorPass = pipelines.compute("material_color.comp");
    const VkPipeline noisePass = pipelines.compute("noise_map.comp"), brdfPass = pipelines.compute("brdf.comp");
    const VkDescriptorSet heightSet = pipelines.allocatePassSet(), colorSet = pipelines.allocatePassSet(), noiseSet = pipelines.allocatePassSet(), brdfSet = pipelines.allocatePassSet();
    pipelines.writePass(heightSet, std::array{PassInput::storage(6, height.view)});
    pipelines.writePass(colorSet, std::array{PassInput::sampled(0, height.view, samplers.nearest), PassInput::storage(6, albedoTarget), PassInput::storage(7, normalTarget)});
    pipelines.writePass(noiseSet, std::array{PassInput::storage(6, noiseTarget)});
    pipelines.writePass(brdfSet, std::array{PassInput::storage(6, brdf.view)});

    device_.immediate([&](VkCommandBuffer cmd) {
        barrier(cmd, albedo, use::kNone, use::kStorage, {0, 1});
        barrier(cmd, normals, use::kNone, use::kStorage, {0, 1});
        barrier(cmd, noise, use::kNone, use::kStorage, {0, 1});
        barrier(cmd, brdf, use::kNone, use::kStorage);
        dispatch(cmd, pipelines.layout(), noisePass, noiseSet, {}, 512, 512);
        dispatch(cmd, pipelines.layout(), brdfPass, brdfSet, {}, 64, 64);
        barrier(cmd, brdf, use::kStorage, use::kSampled);
        device_.generateMips(cmd, noise, use::kStorage);
    });
    for (std::uint32_t layer = 0; layer < kMaterialLayers; ++layer)
        device_.immediate([&](VkCommandBuffer cmd) {
            barrier(cmd, height, use::kNone, use::kStorage);
            dispatch(cmd, pipelines.layout(), heightPass, heightSet, {{float(size), float(layer), 0, 0}, {}}, size, size);
            barrier(cmd, height, use::kStorage, use::kSampled);
            dispatch(cmd, pipelines.layout(), colorPass, colorSet, {{float(size), float(layer), kMaterialRelief[layer].x, kMaterialRelief[layer].y}, {}}, size, size);
            memoryBarrier(cmd, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
        });
    device_.immediate([&](VkCommandBuffer cmd) {
        device_.generateMips(cmd, albedo, use::kStorage);
        device_.generateMips(cmd, normals, use::kStorage);
    });
    device_.destroy(height);
}

void SceneTextures::bakeSky(PipelineLibrary& pipelines, const Samplers& samplers, const Vec3& sun, std::uint32_t size) {
    constexpr VkImageUsageFlags usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    constexpr std::uint32_t levels = 7;
    Image raw = device_.createImage({VK_FORMAT_R16G16B16A16_SFLOAT, size, size, mipCount(size, size), 6, VK_SAMPLE_COUNT_1_BIT, usage, true, true, VK_FORMAT_UNDEFINED, "Unfiltered sky"});
    sky = device_.createImage({VK_FORMAT_R16G16B16A16_SFLOAT, size, size, levels, 6, VK_SAMPLE_COUNT_1_BIT, usage, true, true, VK_FORMAT_UNDEFINED, "Sky"});
    const VkImageView rawTarget = device_.createView(raw, VK_IMAGE_VIEW_TYPE_2D_ARRAY, {0, 1});
    const VkPipeline bake = pipelines.compute("sky_bake.comp"), filter = pipelines.compute("cube_filter.comp"), harmonics = pipelines.compute("sky_harmonics.comp");
    const VkDescriptorSet bakeSet = pipelines.allocatePassSet();
    pipelines.writePass(bakeSet, std::array{PassInput::storage(6, rawTarget)});
    device_.immediate([&](VkCommandBuffer cmd) {
        barrier(cmd, raw, use::kNone, use::kStorage, {0, 1});
        for (int face = 0; face < 6; ++face) dispatch(cmd, pipelines.layout(), bake, bakeSet, {{sun, 0}, {float(size), float(face), 0, 0}}, size, size);
        device_.generateMips(cmd, raw, use::kStorage);
        // Level zero is copied unchanged.
        barrier(cmd, raw, use::kSampled, use::kCopySource, {0, 1});
        barrier(cmd, sky, use::kNone, use::kCopyTarget, {0, 1});
        VkImageCopy region{};
        region.srcSubresource = region.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 6};
        region.extent = {size, size, 1};
        vkCmdCopyImage(cmd, raw.handle, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, sky.handle, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &region);
        barrier(cmd, raw, use::kCopySource, use::kSampled, {0, 1});
        barrier(cmd, sky, use::kCopyTarget, use::kSampled, {0, 1});
    });
    for (std::uint32_t mip = 1; mip < levels; ++mip) {
        const VkImageView target = device_.createView(sky, VK_IMAGE_VIEW_TYPE_2D_ARRAY, {mip, 1});
        const VkDescriptorSet set = pipelines.allocatePassSet();
        pipelines.writePass(set, std::array{PassInput::sampled(0, raw.view, samplers.clamp), PassInput::storage(6, target)});
        const std::uint32_t side = std::max(size >> mip, 1u);
        const float roughness = sq(float(mip) / float(levels - 1));
        device_.immediate([&](VkCommandBuffer cmd) {
            barrier(cmd, sky, use::kNone, use::kStorage, {mip, 1});
            constexpr std::uint32_t allFaces = 0 | 1 << 3 | 2 << 6 | 3 << 9 | 4 << 12 | 5 << 15;
            dispatch(cmd, pipelines.layout(), filter, set, {{float(side), float(allFaces), std::max(roughness, 0.02f), 48}, {200, 0, 0, 0}}, side, side, 6);
            barrier(cmd, sky, use::kStorage, use::kSampled, {mip, 1});
        });
    }
    const VkDescriptorSet harmonicSet = pipelines.allocatePassSet();
    pipelines.writePass(harmonicSet, std::array{PassInput::sampled(0, raw.view, samplers.clamp), PassInput::storage(8, skyState.handle)});
    device_.immediate([&](VkCommandBuffer cmd) {
        dispatch(cmd, pipelines.layout(), harmonics, harmonicSet, {{0.25f, 0, 0, 0}, {}}, 1, 1);
        memoryBarrier(cmd, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_SHADER_STORAGE_READ_BIT);
    });
    device_.destroy(raw);
}

void SceneTextures::bakeImpostors(VkDescriptorSet sceneSet, std::span<const std::uint32_t> dynamicOffsets, const WorldData& world, VkBuffer vertices, VkBuffer indices) {
    std::uint32_t slots = 1;
    for (const PlantSpecies& s : world.species)
        if (!s.grass) slots = std::max(slots, s.impostorSlot + 1);
    const std::uint32_t layers = slots * kImpostorAngles, mips = mipCount(kImpostorSize, kImpostorSize) - 2;
    constexpr VkImageUsageFlags usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    impostors = device_.createImage({VK_FORMAT_R8G8B8A8_SRGB, kImpostorSize, kImpostorSize, mips, layers, VK_SAMPLE_COUNT_1_BIT, usage, false, true, VK_FORMAT_UNDEFINED, "Tree views"});
    impostorNormals = device_.createImage({VK_FORMAT_R8G8B8A8_UNORM, kImpostorSize, kImpostorSize, mips, layers, VK_SAMPLE_COUNT_1_BIT, usage, false, true, VK_FORMAT_UNDEFINED, "Tree view normals"});
    Image depth = device_.createImage({VK_FORMAT_D32_SFLOAT, kImpostorSize, kImpostorSize, 1, 1, VK_SAMPLE_COUNT_1_BIT, VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT, false, false, VK_FORMAT_UNDEFINED,
                                       "Tree view depth"});
    GraphicsDesc desc;
    desc.vertex = "impostor_bake.vert";
    desc.fragment = "impostor_bake.frag";
    desc.colors = {VK_FORMAT_R8G8B8A8_SRGB, VK_FORMAT_R8G8B8A8_UNORM};
    desc.depth = VK_FORMAT_D32_SFLOAT;
    desc.cull = VK_CULL_MODE_NONE;
    const VkPipeline pipeline = pipelines_.graphics(desc);

    device_.immediate([&](VkCommandBuffer cmd) {
        barrier(cmd, impostors, use::kNone, use::kColorWrite, {0, 1});
        barrier(cmd, impostorNormals, use::kNone, use::kColorWrite, {0, 1});
        barrier(cmd, depth, use::kNone, use::kDepthWrite);
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipelines_.layout(), 0, 1, &sceneSet, std::uint32_t(dynamicOffsets.size()), dynamicOffsets.data());
        const VkDeviceSize zero = 0;
        vkCmdBindVertexBuffers(cmd, 0, 1, &vertices, &zero);
        vkCmdBindIndexBuffer(cmd, indices, 0, VK_INDEX_TYPE_UINT32);
        const VkViewport viewport{0, 0, float(kImpostorSize), float(kImpostorSize), 0, 1};
        const VkRect2D area{{0, 0}, {kImpostorSize, kImpostorSize}};
        vkCmdSetViewport(cmd, 0, 1, &viewport);
        vkCmdSetScissor(cmd, 0, 1, &area);
        vkCmdSetFrontFace(cmd, VK_FRONT_FACE_COUNTER_CLOCKWISE);
        for (const PlantSpecies& s : world.species) {
            if (s.grass) continue;
            for (std::uint32_t angle = 0; angle < kImpostorAngles; ++angle) {
                const std::uint32_t layer = s.impostorSlot * kImpostorAngles + angle;
                std::array<VkRenderingAttachmentInfo, 2> colors{};
                Image* images[2] = {&impostors, &impostorNormals};
                for (std::size_t i = 0; i < 2; ++i) {
                    colors[i].sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
                    colors[i].imageView = device_.createView(*images[i], VK_IMAGE_VIEW_TYPE_2D, {0, 1, layer, 1});
                    colors[i].imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
                    colors[i].loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
                    colors[i].storeOp = VK_ATTACHMENT_STORE_OP_STORE;
                }
                colors[0].clearValue.color = {{0.05f, 0.06f, 0.03f, 0.0f}};
                colors[1].clearValue.color = {{0.5f, 0.5f, 1.0f, 0.6f}};
                VkRenderingAttachmentInfo depthInfo{VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
                depthInfo.imageView = depth.view;
                depthInfo.imageLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
                depthInfo.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
                depthInfo.storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
                VkRenderingInfo rendering{VK_STRUCTURE_TYPE_RENDERING_INFO};
                rendering.renderArea = area;
                rendering.layerCount = 1;
                rendering.colorAttachmentCount = 2;
                rendering.pColorAttachments = colors.data();
                rendering.pDepthAttachment = &depthInfo;
                vkCmdBeginRendering(cmd, &rendering);
                vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline);
                const float a = 2 * kPi<float> * float(angle) / float(kImpostorAngles);
                const ComputePush push{{std::cos(a), std::sin(a), s.radius, s.height}, {s.radius * 1.2f, 0, 0, 0}};
                vkCmdPushConstants(cmd, pipelines_.layout(), VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT | VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(push), &push);
                vkCmdDrawIndexed(cmd, s.near.indexCount, 1, s.near.firstIndex, 0, 0);
                vkCmdEndRendering(cmd);
            }
        }
        device_.generateMips(cmd, impostors, use::kColorWrite);
        device_.generateMips(cmd, impostorNormals, use::kColorWrite);
    });
    device_.destroy(depth);
}

}  // namespace kromka::gfx
