// Renderer: creation of GPU resources, pipelines and descriptor sets.
#include "renderer.h"

#include <cstddef>
#include <cstring>

#include "../core/font.h"
#include "../core/log.h"

namespace hr {
namespace {

enum Sh {
    S_MeshV, S_TreeV, S_SkyV, S_SkidV, S_ParticleV, S_FullV, S_HudV,
    S_WorldF, S_RoadF, S_TerrainF, S_SeaF, S_TreeF, S_CarF, S_GlassF, S_SkyF, S_SkidF, S_ParticleF,
    S_BloomDownF, S_BloomUpF, S_AdaptF, S_TonemapF, S_FinalF, S_CubeFilterF, S_HudF, S_TreeShadowF, S_Count
};
const char* kShaderFiles[S_Count] = {
    "mesh.vert", "tree.vert", "sky.vert", "skid.vert", "particle.vert", "fullscreen.vert", "hud.vert",
    "world.frag", "road.frag", "terrain.frag", "sea.frag", "tree.frag", "car.frag", "glass.frag", "sky.frag", "skid.frag", "particle.frag",
    "bloom_down.frag", "bloom_up.frag", "adapt.frag", "tonemap.frag", "final.frag", "cubefilter.frag", "hud.frag", "tree_shadow.frag"};

uint32_t mipCount(uint32_t w, uint32_t h) {
    uint32_t n = 1;
    while ((w | h) >> n) ++n;
    return n;
}

}  // namespace

bool Renderer::loadShaders(std::string& error) {
    for (int i = 0; i < S_Count; ++i) {
        sh_[i] = gpu_->loadShader(shaderDir_ + "/" + kShaderFiles[i] + ".spv", error);
        if (!sh_[i]) return false;
    }
    return true;
}

VkDescriptorSet Renderer::allocSet(VkDescriptorSetLayout layout) {
    VkDescriptorSetAllocateInfo ai{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    ai.descriptorPool = descPool_;
    ai.descriptorSetCount = 1;
    ai.pSetLayouts = &layout;
    VkDescriptorSet s = VK_NULL_HANDLE;
    vkAllocateDescriptorSets(gpu_->dev, &ai, &s);
    return s;
}

void Renderer::writeImage(VkDescriptorSet set, uint32_t binding, VkImageView view, VkSampler sampler, VkImageLayout layout) {
    VkDescriptorImageInfo ii{sampler, view, layout};
    VkWriteDescriptorSet w{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    w.dstSet = set;
    w.dstBinding = binding;
    w.descriptorCount = 1;
    w.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    w.pImageInfo = &ii;
    vkUpdateDescriptorSets(gpu_->dev, 1, &w, 0, nullptr);
}

// ------------------------------------------------------------------------------------------
bool Renderer::init(Gpu& gpu, const std::string& shaderDir, const RenderInit& scene, uint32_t width, uint32_t height, const RenderSettings& s, std::string& error) {
    gpu_ = &gpu;
    shaderDir_ = shaderDir;
    world_ = scene.world;
    settings = s;
    trackLength_ = scene.trackLength;
    waterDMin_ = scene.waterDMin;
    waterDMax_ = scene.waterDMax;
    carModels_ = scene.carCount;
    const World& world = *scene.world;
    (void)world;
    if (!loadShaders(error)) return false;
    if (!gpu.formatSupports(VK_FORMAT_D32_SFLOAT, VK_FORMAT_FEATURE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT)) {
        error = "The GPU does not support 32-bit float depth buffers.";
        return false;
    }
    VkDevice dev = gpu.dev;
    sampRepeat_ = gpu.createSampler(VK_FILTER_LINEAR, VK_SAMPLER_MIPMAP_MODE_LINEAR, VK_SAMPLER_ADDRESS_MODE_REPEAT, 16.0f);
    sampClamp_ = gpu.createSampler(VK_FILTER_LINEAR, VK_SAMPLER_MIPMAP_MODE_LINEAR, VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE, 1.0f);
    sampNearest_ = gpu.createSampler(VK_FILTER_NEAREST, VK_SAMPLER_MIPMAP_MODE_NEAREST, VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE, 1.0f);
    bool linearDepth = gpu.formatSupports(VK_FORMAT_D32_SFLOAT, VK_FORMAT_FEATURE_SAMPLED_IMAGE_FILTER_LINEAR_BIT);
    sampShadow_ = gpu.createSampler(linearDepth ? VK_FILTER_LINEAR : VK_FILTER_NEAREST, VK_SAMPLER_MIPMAP_MODE_NEAREST, VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_BORDER, 1.0f, true, 0.0f);
    {   // water field: repeats along the track, clamps across it
        VkSamplerCreateInfo si{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
        si.magFilter = si.minFilter = VK_FILTER_LINEAR;
        si.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
        si.addressModeU = VK_SAMPLER_ADDRESS_MODE_REPEAT;
        si.addressModeV = si.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        si.maxLod = 0.0f;
        vkCreateSampler(dev, &si, nullptr, &sampWater_);
    }

    // ---- descriptor layouts
    {
        std::vector<VkDescriptorSetLayoutBinding> b;
        const VkShaderStageFlags both = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
        b.push_back({0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, both, nullptr});
        b.push_back({1, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC, 1, both, nullptr});
        for (uint32_t i = 2; i <= 10; ++i) b.push_back({i, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, i == 3 ? static_cast<uint32_t>(kMaxCars) : 1u, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr});
        sceneSetLayout_ = gpu.createSetLayout(b);
        std::vector<VkDescriptorSetLayoutBinding> p;
        for (uint32_t i = 0; i < 3; ++i) p.push_back({i, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr});
        postSetLayout_ = gpu.createSetLayout(p);
        VkPushConstantRange pr{VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(ScenePush)};
        VkPipelineLayoutCreateInfo pl{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
        pl.setLayoutCount = 1;
        pl.pSetLayouts = &sceneSetLayout_;
        pl.pushConstantRangeCount = 1;
        pl.pPushConstantRanges = &pr;
        vkCreatePipelineLayout(dev, &pl, nullptr, &scenePL_);
        VkPushConstantRange pr2{VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(PostPush)};
        pl.pSetLayouts = &postSetLayout_;
        pl.pPushConstantRanges = &pr2;
        vkCreatePipelineLayout(dev, &pl, nullptr, &postPL_);
        VkDescriptorPoolSize sizes[3] = {{VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 8}, {VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC, 8}, {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 256}};
        VkDescriptorPoolCreateInfo dp{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
        dp.maxSets = 96;
        dp.poolSizeCount = 3;
        dp.pPoolSizes = sizes;
        vkCreateDescriptorPool(dev, &dp, nullptr, &descPool_);
    }

    createStaticResources(scene);
    createShadowResources();
    createEnvResources();

    // ---- reflection path: ray tracing when requested and possible, otherwise the raster fallback
    {
        RtCaps caps = gpu.rtCaps;
        rtDecision = gpu.rtDecision;
        rtActive_ = false;
        if (gpu.rtDevice && rtDecision.effective == RtPath::RayQuery) {
            std::string why;
            if (createRayTracing(scene, why)) {
                rtActive_ = true;
                rtDecision.reason = "hardware ray tracing active (VK_KHR_ray_query)";
            } else {
                destroyRayTracing();
                rtDecision.effective = RtPath::Raster;
                rtDecision.warn = settings.rtRequest == RtRequest::On;
                rtDecision.reason = std::string(settings.rtRequest == RtRequest::On ? "ray tracing was requested but is not possible: " : "raster fallback: ") + why;
            }
        }
        (void)caps;
        logf("Reflections: requested %s, effective %s (%s).", rtRequestName(settings.rtRequest), rtPathName(rtDecision.effective), rtDecision.reason.c_str());
        if (rtDecision.warn) logf("WARNING: %s. The game runs with raster reflections.", rtDecision.reason.c_str());
    }
    if (gpu.timestampPeriod > 0.0f) {
        VkQueryPoolCreateInfo qi{VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO};
        qi.queryType = VK_QUERY_TYPE_TIMESTAMP;
        qi.queryCount = kQueries * kFrames;
        vkCreateQueryPool(dev, &qi, nullptr, &queryPool_);
    }

    // ---- per-frame resources
    viewStride_ = static_cast<uint32_t>(sizeof(ViewUbo));
    uint32_t align = static_cast<uint32_t>(gpu.props.limits.minUniformBufferOffsetAlignment);
    if (align > 1) viewStride_ = (viewStride_ + align - 1) / align * align;
    for (FrameRes& f : frames_) {
        VkCommandBufferAllocateInfo ai{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
        ai.commandPool = gpu.pool;
        ai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
        ai.commandBufferCount = 1;
        vkAllocateCommandBuffers(dev, &ai, &f.cmd);
        VkFenceCreateInfo fi{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
        fi.flags = VK_FENCE_CREATE_SIGNALED_BIT;
        vkCreateFence(dev, &fi, nullptr, &f.fence);
        VkSemaphoreCreateInfo si{VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
        vkCreateSemaphore(dev, &si, nullptr, &f.acquired);
        f.frameUbo = gpu.createBuffer(sizeof(FrameUbo), VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT, true);
        f.viewUbo = gpu.createBuffer(static_cast<VkDeviceSize>(viewStride_) * kViews, VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT, true);
        f.hudVb = gpu.createBuffer(static_cast<VkDeviceSize>(kMaxHudVerts) * sizeof(HudVertex), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, true);
        f.particleVb = gpu.createBuffer(static_cast<VkDeviceSize>(kMaxParticles) * sizeof(ParticleInstance), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, true);
        f.sceneAux = allocSet(sceneSetLayout_);
        f.sceneMain = allocSet(sceneSetLayout_);
    }
    for (VkSemaphore& s2 : renderDone_) {
        VkSemaphoreCreateInfo si{VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
        vkCreateSemaphore(dev, &si, nullptr, &s2);
    }
    for (int i = 0; i < kBloomLevels; ++i) { bloomDownSet_[i] = allocSet(postSetLayout_); bloomUpSet_[i] = allocSet(postSetLayout_); }
    for (int i = 0; i < 2; ++i) { adaptSet_[i] = allocSet(postSetLayout_); tonemapSet_[i] = allocSet(postSetLayout_); }
    finalSet_ = allocSet(postSetLayout_);
    hudSet_ = allocSet(postSetLayout_);
    for (int p = 0; p < kMaxCars; ++p) {
        cubeFilterSet_[p].resize(envMips_);
        for (uint32_t k = 1; k < envMips_; ++k) {
            cubeFilterSet_[p][k] = allocSet(postSetLayout_);
            writeImage(cubeFilterSet_[p][k], 0, envFilteredSrc_[p][k - 1], sampClamp_, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
        }
    }
    writeImage(hudSet_, 0, fontTex_.view, sampClamp_, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);

    if (!createTargets(width, height, error)) {
        if (!error.empty()) return false;   // an empty error means "minimised": try again on the next resize
    }
    createPipelines();
    writeSceneSets();
    if (width_ > 0) writePostSets();
    logf("Renderer ready: %ux%u, target %s, shadows %d px x4, %d reflection probes of %d px", width_, height_, offscreen() ? "off-screen" : "swap chain", settings.shadowRes,
         kMaxCars, settings.cubeSize);
    return true;
}

uint32_t Renderer::reflectionWidth() const { return rtActive_ ? width_ : std::max(1u, width_ / 2); }
uint32_t Renderer::reflectionHeight() const { return rtActive_ ? height_ : std::max(1u, height_ / 2); }

void Renderer::createStaticResources(const RenderInit& scene) {
    Gpu& g = *gpu_;
    const World& world = *scene.world;
    const TextureSet& tex = *scene.tex;
    worldVb_ = g.uploadBuffer(world.mesh.v.data(), world.mesh.v.size() * sizeof(Vertex), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT);
    worldIb_ = g.uploadBuffer(world.mesh.i.data(), world.mesh.i.size() * sizeof(uint32_t), VK_BUFFER_USAGE_INDEX_BUFFER_BIT);
    treeVb_ = g.uploadBuffer(world.treeMesh.v.data(), world.treeMesh.v.size() * sizeof(Vertex), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT);
    treeIb_ = g.uploadBuffer(world.treeMesh.i.data(), world.treeMesh.i.size() * sizeof(uint32_t), VK_BUFFER_USAGE_INDEX_BUFFER_BIT);
    if (!world.trees.empty()) treeInst_ = g.uploadBuffer(world.trees.data(), world.trees.size() * sizeof(TreeInstance), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT);
    {   // all car models share one vertex and one index buffer
        std::vector<Vertex> v;
        std::vector<uint32_t> idx;
        for (int c = 0; c < scene.carCount; ++c) {
            const CarModel& m = scene.cars[c];
            CarParts& parts = carParts_[c];
            const uint32_t vb = static_cast<uint32_t>(v.size()), ib = static_cast<uint32_t>(idx.size());
            parts.vertexBase = vb;
            v.insert(v.end(), m.mesh.v.begin(), m.mesh.v.end());
            for (uint32_t k : m.mesh.i) idx.push_back(k + vb);
            auto shift = [&](CarPart p) { p.firstIndex += ib; return p; };
            parts.body = shift(m.body); parts.glass = shift(m.glass); parts.wheel = shift(m.wheel); parts.caliper = shift(m.caliper); parts.steering = shift(m.steering);
        }
        carVb_ = g.uploadBuffer(v.data(), v.size() * sizeof(Vertex), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT);
        carIb_ = g.uploadBuffer(idx.data(), idx.size() * sizeof(uint32_t), VK_BUFFER_USAGE_INDEX_BUFFER_BIT);
    }
    {   // the shared water-depth field (the texels the physics samples), halved along the track on GPUs with small textures
        int w = scene.waterW, h = scene.waterH;
        std::vector<uint8_t> px(scene.water, scene.water + static_cast<size_t>(w) * static_cast<size_t>(h));
        while (static_cast<uint32_t>(w) > g.props.limits.maxImageDimension2D && w > 2) {
            std::vector<uint8_t> half(static_cast<size_t>(w / 2) * static_cast<size_t>(h));
            for (int y = 0; y < h; ++y)
                for (int x = 0; x < w / 2; ++x)
                    half[static_cast<size_t>(y) * static_cast<size_t>(w / 2) + static_cast<size_t>(x)] = static_cast<uint8_t>(
                        (px[static_cast<size_t>(y) * static_cast<size_t>(w) + static_cast<size_t>(2 * x)] + px[static_cast<size_t>(y) * static_cast<size_t>(w) + static_cast<size_t>(2 * x + 1)] + 1) / 2);
            px.swap(half);
            w /= 2;
        }
        ImageDesc wd;
        wd.width = static_cast<uint32_t>(w);
        wd.height = static_cast<uint32_t>(h);
        wd.format = VK_FORMAT_R8_UNORM;
        wd.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
        waterTex_ = g.createImage(wd);
        g.uploadImage(waterTex_, {px}, 1);
    }
    skidVb_ = g.createBuffer(static_cast<VkDeviceSize>(SkidMarks::kCapacity) * 4 * sizeof(SkidVertex), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, true);
    std::memset(skidVb_.mapped, 0, static_cast<size_t>(skidVb_.size));
    {
        std::vector<uint32_t> idx(static_cast<size_t>(SkidMarks::kCapacity) * 6);
        for (uint32_t q = 0; q < SkidMarks::kCapacity; ++q) {
            uint32_t b = q * 4;
            uint32_t* o = &idx[static_cast<size_t>(q) * 6];
            o[0] = b; o[1] = b + 1; o[2] = b + 2; o[3] = b + 2; o[4] = b + 1; o[5] = b + 3;
        }
        skidIb_ = g.uploadBuffer(idx.data(), idx.size() * sizeof(uint32_t), VK_BUFFER_USAGE_INDEX_BUFFER_BIT);
    }
    // material texture arrays (albedo is sRGB, the rest linear)
    ImageDesc d;
    d.width = d.height = static_cast<uint32_t>(tex.size);
    d.mips = static_cast<uint32_t>(tex.mips);
    d.layers = static_cast<uint32_t>(tex.layers);
    d.arrayView = true;
    d.usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    d.format = VK_FORMAT_R8G8B8A8_SRGB;
    albedoTex_ = g.createImage(d);
    g.uploadImage(albedoTex_, tex.albedo, 4);
    d.format = VK_FORMAT_R8G8B8A8_UNORM;
    normalTex_ = g.createImage(d);
    g.uploadImage(normalTex_, tex.normal, 4);
    ImageDesc n;
    n.width = n.height = static_cast<uint32_t>(tex.noiseSize);
    n.mips = static_cast<uint32_t>(tex.noiseMips);
    n.format = VK_FORMAT_R8G8B8A8_UNORM;
    n.usage = d.usage;
    noiseTex_ = g.createImage(n);
    g.uploadImage(noiseTex_, tex.noise, 4);
    {   // distance-field atlas of the built-in font
        std::vector<uint8_t> px;
        int w = 0, h = 0;
        font::buildAtlas(px, w, h);
        ImageDesc f;
        f.width = static_cast<uint32_t>(w);
        f.height = static_cast<uint32_t>(h);
        f.format = VK_FORMAT_R8_UNORM;
        f.usage = d.usage;
        fontTex_ = g.createImage(f);
        g.uploadImage(fontTex_, {px}, 1);
    }
    {   // terrain heights for the sea shader: 16 bit, (h + 64) / 512
        std::vector<uint8_t> px(static_cast<size_t>(world.hW) * world.hH * 2);
        for (size_t i = 0; i < world.heights.size(); ++i) {
            uint16_t q = static_cast<uint16_t>(clampf((world.heights[i] + 64.0f) / 512.0f, 0.0f, 1.0f) * 65535.0f);
            std::memcpy(&px[i * 2], &q, 2);
        }
        ImageDesc hd;
        hd.width = static_cast<uint32_t>(world.hW);
        hd.height = static_cast<uint32_t>(world.hH);
        hd.format = VK_FORMAT_R16_UNORM;
        hd.usage = d.usage;
        heightTex_ = g.createImage(hd);
        g.uploadImage(heightTex_, {px}, 2);
    }
    {
        ImageDesc dd;
        dd.format = VK_FORMAT_R8G8B8A8_UNORM;
        dd.usage = d.usage;
        dummyTex_ = g.createImage(dd);
        g.uploadImage(dummyTex_, {std::vector<uint8_t>{0, 0, 0, 255}}, 4);
    }
}

void Renderer::createShadowResources() {
    ImageDesc d;
    d.width = d.height = static_cast<uint32_t>(settings.shadowRes);
    d.format = depthFormat_;
    d.layers = 4;
    d.arrayView = true;
    d.dedicated = true;
    d.usage = VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
    shadow_ = gpu_->createImage(d);
    for (uint32_t i = 0; i < 4; ++i) shadowLayer_[i] = gpu_->createView(shadow_, VK_IMAGE_VIEW_TYPE_2D, 0, 1, i, 1);
}

void Renderer::destroyShadowResources() {
    for (VkImageView& v : shadowLayer_) { if (v) vkDestroyImageView(gpu_->dev, v, nullptr); v = VK_NULL_HANDLE; }
    gpu_->destroyImage(shadow_);
}

void Renderer::setShadowResolution(int res) {
    vkDeviceWaitIdle(gpu_->dev);   // quality change requested by the player, not a per-frame path
    settings.shadowRes = res;
    destroyShadowResources();
    createShadowResources();
    writeSceneSets();
}

void Renderer::createEnvResources() {
    Gpu& g = *gpu_;
    uint32_t size = static_cast<uint32_t>(settings.cubeSize);
    ImageDesc c;
    c.width = c.height = size;
    c.format = hdrFormat_;
    c.cube = true;
    c.usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
    envCapture_ = g.createImage(c);
    for (uint32_t f = 0; f < 6; ++f) envCaptureFace_[f] = g.createView(envCapture_, VK_IMAGE_VIEW_TYPE_2D, 0, 1, f, 1);
    ImageDesc dz;
    dz.width = dz.height = size;
    dz.format = depthFormat_;
    dz.usage = VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT;
    envDepth_ = g.createImage(dz);
    envMips_ = mipCount(size, size);
    c.mips = envMips_;
    c.usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    VkCommandBuffer cmd = g.beginOneTime();
    for (int p = 0; p < kMaxCars; ++p) {
        envFiltered_[p] = g.createImage(c);
        envFilteredFace_[p].resize(static_cast<size_t>(envMips_) * 6);
        envFilteredSrc_[p].resize(envMips_);
        for (uint32_t m = 0; m < envMips_; ++m) {
            for (uint32_t f = 0; f < 6; ++f) envFilteredFace_[p][static_cast<size_t>(m) * 6 + f] = g.createView(envFiltered_[p], VK_IMAGE_VIEW_TYPE_2D, m, 1, f, 1);
            envFilteredSrc_[p][m] = g.createView(envFiltered_[p], VK_IMAGE_VIEW_TYPE_CUBE, m, 1, 0, 6);
        }
        g.transition(cmd, envFiltered_[p], VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL);
        VkClearColorValue grey{{0.3f, 0.35f, 0.45f, 1.0f}};
        VkImageSubresourceRange all{VK_IMAGE_ASPECT_COLOR_BIT, 0, VK_REMAINING_MIP_LEVELS, 0, VK_REMAINING_ARRAY_LAYERS};
        vkCmdClearColorImage(cmd, envFiltered_[p].image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, &grey, 1, &all);
        g.transition(cmd, envFiltered_[p], VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
    }
    g.endOneTime(cmd);
}

// ------------------------------------------------------------------------------------------
bool Renderer::createTargets(uint32_t w, uint32_t h, std::string& error) {
    Gpu& g = *gpu_;
    if (!offscreen()) {
        if (!g.createSwapchain(w, h, settings.vsync, error)) { width_ = height_ = 0; return false; }
        width_ = g.swap.extent.width;
        height_ = g.swap.extent.height;
        targetFormat_ = g.swap.format;
        targetSrgb_ = g.swap.srgbFormat;
        logf("Swap chain: %ux%u, %s, %u images, format %d", width_, height_, Gpu::presentModeName(g.swap.presentMode), static_cast<unsigned>(g.swap.images.size()),
             static_cast<int>(g.swap.format));
    } else {
        width_ = w;
        height_ = h;
        targetFormat_ = VK_FORMAT_R8G8B8A8_UNORM;
        targetSrgb_ = false;
        ImageDesc o;
        o.width = w; o.height = h; o.format = targetFormat_; o.dedicated = true;
        o.usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
        offscreen_ = g.createImage(o);
        readback_ = g.createBuffer(static_cast<VkDeviceSize>(w) * h * 4, VK_BUFFER_USAGE_TRANSFER_DST_BIT, true, true);
    }
    auto target = [&](uint32_t tw, uint32_t th, VkFormat f, VkImageUsageFlags usage, uint32_t mips = 1) {
        ImageDesc d;
        d.width = std::max(1u, tw); d.height = std::max(1u, th); d.format = f; d.usage = usage; d.mips = mips; d.dedicated = true;
        return g.createImage(d);
    };
    const VkImageUsageFlags colorSampled = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
    hdr_ = target(width_, height_, hdrFormat_, colorSampled);
    depth_ = target(width_, height_, depthFormat_, VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT);
    ldr_ = target(width_, height_, ldrFormat_, colorSampled);
    for (int i = 0; i < kBloomLevels; ++i) bloom_[i] = target(width_ >> (i + 1), height_ >> (i + 1), hdrFormat_, colorSampled);
    for (int i = 0; i < 2; ++i) adapt_[i] = target(1, 1, hdrFormat_, colorSampled | VK_IMAGE_USAGE_TRANSFER_DST_BIT);
    uint32_t pw = std::max(1u, width_ / 2), ph = std::max(1u, height_ / 2);
    planarMips_ = std::min(5u, mipCount(pw, ph));
    planar_ = target(pw, ph, hdrFormat_, colorSampled | VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT, planarMips_);
    planarMip0_ = g.createView(planar_, VK_IMAGE_VIEW_TYPE_2D, 0, 1, 0, 1);
    planarDepth_ = target(pw, ph, depthFormat_, VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT);
    VkCommandBuffer cmd = g.beginOneTime();
    g.transition(cmd, planar_, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL);
    VkClearColorValue black{{0.0f, 0.0f, 0.0f, 1.0f}};
    VkImageSubresourceRange all{VK_IMAGE_ASPECT_COLOR_BIT, 0, VK_REMAINING_MIP_LEVELS, 0, VK_REMAINING_ARRAY_LAYERS};
    vkCmdClearColorImage(cmd, planar_.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, &black, 1, &all);
    g.transition(cmd, planar_, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
    for (int i = 0; i < 2; ++i) {
        g.transition(cmd, adapt_[i], VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL);
        VkClearColorValue one{{0.5f, 0.0f, 0.0f, 1.0f}};
        vkCmdClearColorImage(cmd, adapt_[i].image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, &one, 1, &all);
        g.transition(cmd, adapt_[i], VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
    }
    g.endOneTime(cmd);
    adaptValid_ = false;
    readbackValid_ = false;
    return true;
}

void Renderer::destroyTargets() {
    Gpu& g = *gpu_;
    if (planarMip0_) vkDestroyImageView(g.dev, planarMip0_, nullptr);
    planarMip0_ = VK_NULL_HANDLE;
    g.destroyImage(hdr_); g.destroyImage(depth_); g.destroyImage(ldr_);
    for (GpuImage& b : bloom_) g.destroyImage(b);
    for (GpuImage& a : adapt_) g.destroyImage(a);
    g.destroyImage(planar_); g.destroyImage(planarDepth_);
    g.destroyImage(offscreen_);
    g.destroyBuffer(readback_);
}

bool Renderer::resize(uint32_t w, uint32_t h, std::string& error) {
    vkDeviceWaitIdle(gpu_->dev);   // only on resize / swap-chain loss
    VkFormat oldFormat = targetFormat_;
    destroyTargets();
    if (!createTargets(w, h, error)) return false;
    if (targetFormat_ != oldFormat) {
        destroyPipelines(true);
        createPipelines();
    }
    writeSceneSets();
    writePostSets();
    return true;
}

// ------------------------------------------------------------------------------------------
void Renderer::createPipelines() {
    Gpu& g = *gpu_;
    const std::vector<VkVertexInputBindingDescription> meshB = {{0, sizeof(Vertex), VK_VERTEX_INPUT_RATE_VERTEX}};
    const std::vector<VkVertexInputAttributeDescription> meshA = {
        {0, 0, VK_FORMAT_R32G32B32_SFLOAT, 0}, {1, 0, VK_FORMAT_R8G8B8A8_SNORM, 12}, {2, 0, VK_FORMAT_R32G32_SFLOAT, 16},
        {3, 0, VK_FORMAT_R8G8B8A8_UNORM, 24}, {4, 0, VK_FORMAT_R8G8B8A8_UINT, 28}};
    std::vector<VkVertexInputBindingDescription> treeB = meshB;
    treeB.push_back({1, sizeof(TreeInstance), VK_VERTEX_INPUT_RATE_INSTANCE});
    std::vector<VkVertexInputAttributeDescription> treeA = meshA;
    treeA.push_back({5, 1, VK_FORMAT_R32G32B32A32_SFLOAT, 0});
    treeA.push_back({6, 1, VK_FORMAT_R32G32B32A32_SFLOAT, 16});
    const std::vector<VkVertexInputBindingDescription> skidB = {{0, sizeof(SkidVertex), VK_VERTEX_INPUT_RATE_VERTEX}};
    const std::vector<VkVertexInputAttributeDescription> skidA = {{0, 0, VK_FORMAT_R32G32B32A32_SFLOAT, 0}, {1, 0, VK_FORMAT_R32G32B32A32_SFLOAT, 16}, {2, 0, VK_FORMAT_R8G8B8A8_SNORM, 32}};
    const std::vector<VkVertexInputBindingDescription> partB = {{0, sizeof(ParticleInstance), VK_VERTEX_INPUT_RATE_INSTANCE}};
    const std::vector<VkVertexInputAttributeDescription> partA = {
        {0, 0, VK_FORMAT_R32G32B32A32_SFLOAT, 0}, {1, 0, VK_FORMAT_R32G32B32A32_SFLOAT, 16}, {2, 0, VK_FORMAT_R8G8B8A8_UNORM, 32}, {3, 0, VK_FORMAT_R8G8B8A8_UNORM, 36}};
    const std::vector<VkVertexInputBindingDescription> hudB = {{0, sizeof(HudVertex), VK_VERTEX_INPUT_RATE_VERTEX}};
    const std::vector<VkVertexInputAttributeDescription> hudA = {
        {0, 0, VK_FORMAT_R32G32_SFLOAT, 0}, {1, 0, VK_FORMAT_R32G32_SFLOAT, 8}, {2, 0, VK_FORMAT_R8G8B8A8_UNORM, 16}, {3, 0, VK_FORMAT_R8G8B8A8_UNORM, 20}};

    auto scene = [&](Pipe p, int vs, int fs, bool tree, bool depthWrite, BlendMode blend) {
        if (pipes_[p]) return;
        PipelineDesc d;
        d.vs = sh_[vs]; d.fs = sh_[fs]; d.layout = scenePL_;
        d.bindings = tree ? treeB : meshB;
        d.attributes = tree ? treeA : meshA;
        d.colorFormat = hdrFormat_; d.depthFormat = depthFormat_;
        d.depthTest = true; d.depthWrite = depthWrite; d.depthCompare = VK_COMPARE_OP_GREATER_OR_EQUAL;
        d.blend = blend;
        pipes_[p] = g.createPipeline(d);
    };
    scene(P_World, S_MeshV, S_WorldF, false, true, BlendMode::None);
    scene(P_Road, S_MeshV, S_RoadF, false, true, BlendMode::None);
    scene(P_Terrain, S_MeshV, S_TerrainF, false, true, BlendMode::None);
    scene(P_Sea, S_MeshV, S_SeaF, false, true, BlendMode::None);
    scene(P_Tree, S_TreeV, S_TreeF, true, true, BlendMode::None);
    scene(P_Car, S_MeshV, S_CarF, false, true, BlendMode::None);
    scene(P_Glass, S_MeshV, S_GlassF, false, false, BlendMode::Premultiplied);
    if (rtActive_) {   // same state, ray-query fragment shaders, layout with the acceleration-structure set
        auto sceneRt = [&](Pipe p, VkShaderModule fs, bool depthWrite, BlendMode blend) {
            if (pipes_[p]) return;
            PipelineDesc d;
            d.vs = sh_[S_MeshV]; d.fs = fs; d.layout = sceneRtPL_;
            d.bindings = meshB;
            d.attributes = meshA;
            d.colorFormat = hdrFormat_; d.depthFormat = depthFormat_;
            d.depthTest = true; d.depthWrite = depthWrite; d.depthCompare = VK_COMPARE_OP_GREATER_OR_EQUAL;
            d.blend = blend;
            pipes_[p] = g.createPipeline(d);
        };
        sceneRt(P_RoadRt, shRt_[0], true, BlendMode::None);
        sceneRt(P_CarRt, shRt_[1], true, BlendMode::None);
        sceneRt(P_GlassRt, shRt_[2], false, BlendMode::Premultiplied);
    }
    if (!pipes_[P_Sky]) {
        PipelineDesc d;
        d.vs = sh_[S_SkyV]; d.fs = sh_[S_SkyF]; d.layout = scenePL_;
        d.colorFormat = hdrFormat_; d.depthFormat = depthFormat_;
        d.depthTest = true; d.depthWrite = false; d.depthCompare = VK_COMPARE_OP_GREATER_OR_EQUAL;   // only where nothing was drawn (depth 0)
        pipes_[P_Sky] = g.createPipeline(d);
    }
    if (!pipes_[P_Skid]) {
        PipelineDesc d;
        d.vs = sh_[S_SkidV]; d.fs = sh_[S_SkidF]; d.layout = scenePL_;
        d.bindings = skidB; d.attributes = skidA;
        d.colorFormat = hdrFormat_; d.depthFormat = depthFormat_;
        d.depthTest = true; d.depthWrite = false; d.depthBias = true;
        d.blend = BlendMode::Alpha;
        pipes_[P_Skid] = g.createPipeline(d);
    }
    if (!pipes_[P_Particle]) {
        PipelineDesc d;
        d.vs = sh_[S_ParticleV]; d.fs = sh_[S_ParticleF]; d.layout = scenePL_;
        d.bindings = partB; d.attributes = partA;
        d.colorFormat = hdrFormat_; d.depthFormat = depthFormat_;
        d.depthTest = true; d.depthWrite = false;
        d.blend = BlendMode::Premultiplied;
        pipes_[P_Particle] = g.createPipeline(d);
    }
    auto shadowPipe = [&](Pipe p, int vs, bool tree) {
        if (pipes_[p]) return;
        PipelineDesc d;
        d.vs = sh_[vs]; d.layout = scenePL_;
        if (tree) d.fs = sh_[S_TreeShadowF];        // cuts leaf gaps into the crowns (dappled shade)
        d.bindings = tree ? treeB : meshB;
        d.attributes = tree ? treeA : meshA;
        d.depthFormat = depthFormat_;
        d.depthTest = true; d.depthWrite = true; d.depthCompare = VK_COMPARE_OP_LESS_OR_EQUAL;
        d.depthBias = true;
        pipes_[p] = g.createPipeline(d);
    };
    shadowPipe(P_ShadowMesh, S_MeshV, false);
    shadowPipe(P_ShadowTree, S_TreeV, true);
    auto post = [&](Pipe p, int fs, VkFormat fmt, BlendMode blend) {
        if (pipes_[p]) return;
        PipelineDesc d;
        d.vs = sh_[S_FullV]; d.fs = sh_[fs]; d.layout = postPL_;
        d.colorFormat = fmt;
        d.blend = blend;
        pipes_[p] = g.createPipeline(d);
    };
    post(P_BloomDown, S_BloomDownF, hdrFormat_, BlendMode::None);
    post(P_BloomUp, S_BloomUpF, hdrFormat_, BlendMode::Additive);
    post(P_Adapt, S_AdaptF, hdrFormat_, BlendMode::None);
    post(P_Tonemap, S_TonemapF, ldrFormat_, BlendMode::None);
    post(P_CubeFilter, S_CubeFilterF, hdrFormat_, BlendMode::None);
    post(P_Final, S_FinalF, targetFormat_, BlendMode::None);
    if (!pipes_[P_Hud]) {
        PipelineDesc d;
        d.vs = sh_[S_HudV]; d.fs = sh_[S_HudF]; d.layout = postPL_;
        d.bindings = hudB; d.attributes = hudA;
        d.colorFormat = targetFormat_;
        d.blend = BlendMode::Alpha;
        pipes_[P_Hud] = g.createPipeline(d);
    }
}

void Renderer::destroyPipelines(bool onlyTargetDependent) {
    for (int i = 0; i < P_Count; ++i) {
        if (onlyTargetDependent && i != P_Final && i != P_Hud) continue;
        if (pipes_[i]) vkDestroyPipeline(gpu_->dev, pipes_[i], nullptr);
        pipes_[i] = VK_NULL_HANDLE;
    }
}

void Renderer::writeSceneSets() {
    for (FrameRes& f : frames_)
        for (int variant = 0; variant < 2; ++variant) {
            VkDescriptorSet set = variant == 0 ? f.sceneAux : f.sceneMain;
            VkDescriptorBufferInfo b0{f.frameUbo.buffer, 0, sizeof(FrameUbo)};
            VkDescriptorBufferInfo b1{f.viewUbo.buffer, 0, sizeof(ViewUbo)};
            VkWriteDescriptorSet w[2]{};
            w[0].sType = w[1].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            w[0].dstSet = w[1].dstSet = set;
            w[0].dstBinding = 0; w[0].descriptorCount = 1; w[0].descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER; w[0].pBufferInfo = &b0;
            w[1].dstBinding = 1; w[1].descriptorCount = 1; w[1].descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC; w[1].pBufferInfo = &b1;
            vkUpdateDescriptorSets(gpu_->dev, 2, w, 0, nullptr);
            const VkImageLayout ro = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
            writeImage(set, 2, shadow_.view, sampShadow_, ro);
            {
                VkDescriptorImageInfo env[kMaxCars];
                for (int p = 0; p < kMaxCars; ++p) env[p] = {sampClamp_, envFiltered_[p].view, ro};
                VkWriteDescriptorSet we{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
                we.dstSet = set;
                we.dstBinding = 3;
                we.descriptorCount = kMaxCars;
                we.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
                we.pImageInfo = env;
                vkUpdateDescriptorSets(gpu_->dev, 1, &we, 0, nullptr);
            }
            writeImage(set, 4, albedoTex_.view, sampRepeat_, ro);
            writeImage(set, 5, normalTex_.view, sampRepeat_, ro);
            writeImage(set, 6, noiseTex_.view, sampRepeat_, ro);
            bool real = variant == 1 && width_ > 0;
            writeImage(set, 7, real ? planar_.view : dummyTex_.view, sampClamp_, ro);
            writeImage(set, 8, real ? depth_.view : dummyTex_.view, sampNearest_, real ? VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL : ro);
            writeImage(set, 9, heightTex_.view, sampClamp_, ro);
            writeImage(set, 10, waterTex_.view, sampWater_, ro);
        }
}

void Renderer::writePostSets() {
    const VkImageLayout ro = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    for (int i = 0; i < kBloomLevels; ++i) writeImage(bloomDownSet_[i], 0, i == 0 ? hdr_.view : bloom_[i - 1].view, sampClamp_, ro);
    for (int i = 0; i + 1 < kBloomLevels; ++i) writeImage(bloomUpSet_[i], 0, bloom_[i + 1].view, sampClamp_, ro);
    for (int i = 0; i < 2; ++i) {
        // adaptSet_[i] writes adapt_[i] and reads the other one
        writeImage(adaptSet_[i], 0, bloom_[kBloomLevels - 1].view, sampClamp_, ro);
        writeImage(adaptSet_[i], 1, depth_.view, sampNearest_, VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL);
        writeImage(adaptSet_[i], 2, adapt_[1 - i].view, sampNearest_, ro);
        writeImage(tonemapSet_[i], 0, hdr_.view, sampClamp_, ro);
        writeImage(tonemapSet_[i], 1, bloom_[0].view, sampClamp_, ro);
        writeImage(tonemapSet_[i], 2, adapt_[i].view, sampNearest_, ro);
    }
    writeImage(finalSet_, 0, ldr_.view, sampClamp_, ro);
}

void Renderer::shutdown() {
    if (!gpu_ || !gpu_->dev) return;
    Gpu& g = *gpu_;
    VkDevice dev = g.dev;
    vkDeviceWaitIdle(dev);
    destroyTargets();
    destroyPipelines(false);
    destroyRayTracing();
    if (queryPool_) vkDestroyQueryPool(dev, queryPool_, nullptr);
    queryPool_ = VK_NULL_HANDLE;
    destroyShadowResources();
    for (VkImageView& v : envCaptureFace_) { if (v) vkDestroyImageView(dev, v, nullptr); v = VK_NULL_HANDLE; }
    for (int p = 0; p < kMaxCars; ++p) {
        for (VkImageView v : envFilteredFace_[p]) if (v) vkDestroyImageView(dev, v, nullptr);
        for (VkImageView v : envFilteredSrc_[p]) if (v) vkDestroyImageView(dev, v, nullptr);
        envFilteredFace_[p].clear();
        envFilteredSrc_[p].clear();
        cubeFilterSet_[p].clear();
        g.destroyImage(envFiltered_[p]);
        probeValid_[p] = false;
    }
    g.destroyImage(envCapture_); g.destroyImage(envDepth_);
    g.destroyImage(albedoTex_); g.destroyImage(normalTex_); g.destroyImage(noiseTex_); g.destroyImage(fontTex_); g.destroyImage(heightTex_); g.destroyImage(dummyTex_);
    g.destroyImage(waterTex_);
    vkDestroySampler(dev, sampWater_, nullptr);
    for (GpuBuffer* b : {&worldVb_, &worldIb_, &treeVb_, &treeIb_, &treeInst_, &carVb_, &carIb_, &skidVb_, &skidIb_}) g.destroyBuffer(*b);
    for (FrameRes& f : frames_) {
        vkDestroyFence(dev, f.fence, nullptr);
        vkDestroySemaphore(dev, f.acquired, nullptr);
        g.destroyBuffer(f.frameUbo); g.destroyBuffer(f.viewUbo); g.destroyBuffer(f.hudVb); g.destroyBuffer(f.particleVb);
        f = FrameRes{};
    }
    for (VkSemaphore s : renderDone_) vkDestroySemaphore(dev, s, nullptr);
    for (VkSampler s : {sampRepeat_, sampClamp_, sampNearest_, sampShadow_}) vkDestroySampler(dev, s, nullptr);
    vkDestroyDescriptorPool(dev, descPool_, nullptr);
    vkDestroyPipelineLayout(dev, scenePL_, nullptr);
    vkDestroyPipelineLayout(dev, postPL_, nullptr);
    vkDestroyDescriptorSetLayout(dev, sceneSetLayout_, nullptr);
    vkDestroyDescriptorSetLayout(dev, postSetLayout_, nullptr);
    for (VkShaderModule& m : sh_) { if (m) vkDestroyShaderModule(dev, m, nullptr); m = VK_NULL_HANDLE; }
    for (VkSemaphore& sm : renderDone_) sm = VK_NULL_HANDLE;
    worldVb_ = worldIb_ = treeVb_ = treeIb_ = treeInst_ = carVb_ = carIb_ = skidVb_ = skidIb_ = GpuBuffer{};
    frameIndex_ = frameCounter_ = 0;
    adaptValid_ = readbackValid_ = false;
    probeCur_ = probeNextFace_ = 0;
    width_ = height_ = 0;
    gpu_ = nullptr;
}

}  // namespace hr
