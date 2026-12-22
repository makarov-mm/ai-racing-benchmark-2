#include "render/Renderer.h"
#include "core/PathUtil.h"
#include <iostream>
#include <fstream>
#include <cstring>
#include <cmath>
#include <algorithm>

namespace sc {

namespace {

int materialToTexGroup(MaterialId id) {
    switch (id) {
        case MaterialId::Asphalt:       return 0;
        case MaterialId::Curb:          return 1;
        case MaterialId::Terrain:       return 2;
        case MaterialId::CliffRock:     return 3;
        case MaterialId::Guardrail:     return 4;
        case MaterialId::Concrete:      return 5;
        case MaterialId::WoodBark:      return 6;
        case MaterialId::PineFoliage:   return 7;
        case MaterialId::SignAtlas:
        case MaterialId::CarPlate:      return 8;
        case MaterialId::CarTire:       return 9;
        case MaterialId::CarBrakeDisc:  return 10;
        case MaterialId::VillaWall:
        case MaterialId::VillaRoof:     return 5;
        default:                        return 5;
    }
}

Mat4 makePlanarReflectionMatrix(const Vec3& planeOrig, const Vec3& planeNorm) {
    Vec3 n = normalize(planeNorm);
    float d = -dot(n, planeOrig);
    Mat4 r;
    r.col[0] = {1.0f - 2.0f * n.x * n.x, -2.0f * n.y * n.x, -2.0f * n.z * n.x, 0.0f};
    r.col[1] = {-2.0f * n.x * n.y, 1.0f - 2.0f * n.y * n.y, -2.0f * n.z * n.y, 0.0f};
    r.col[2] = {-2.0f * n.x * n.z, -2.0f * n.y * n.z, 1.0f - 2.0f * n.z * n.z, 0.0f};
    r.col[3] = {-2.0f * n.x * d,   -2.0f * n.y * d,   -2.0f * n.z * d,   1.0f};
    return r;
}

} // namespace

Renderer::~Renderer() {
    shutdown();
}

bool Renderer::init(HWND hwnd, HINSTANCE hInstance, const Track& track, bool benchmarkMode,
                    RtModeRequest rtRequested, bool simulateNoRt) {
    if (!vk_.init(hwnd, hInstance, benchmarkMode, rtRequested, simulateNoRt)) {
        std::cerr << "[ERROR] VulkanContext initialization failed.\n";
        return false;
    }

    settings_.rtRequested    = rtRequested;
    settings_.rtEffective    = vk_.rtResolution().effective;
    settings_.rtStatusReason = vk_.rtResolution().reason;

    if (!createSamplers()) return false;
    if (!createDescriptorLayoutsAndPool()) return false;
    if (!createRenderPasses()) return false;
    if (!createShadowResources(shadowSize_)) return false;
    if (!createDummyReflectionImages()) return false;

    // Raster cubemap & planar reflection buffers are ONLY needed in Raster Fallback mode!
    if (!vk_.rtEnabled()) {
        if (!createCubemapResources()) return false;
        if (!createPlanarResources()) return false;
    }

    std::vector<RtMeshInput> rtStatic;
    std::vector<std::pair<RtMeshInput, std::vector<InstanceTransform>>> rtInst;
    std::array<RtCarBuildInput, MAX_CARS> rtCars{};
    if (!uploadAssets(track, rtStatic, rtInst, rtCars)) return false;
    if (!createFrameSyncAndBuffers()) return false;
    if (!createSwapchainDependentResources()) return false;

    // Hardware RT BLAS/TLAS & compute pipelines are ONLY initialized when vk_.rtEnabled()!
    if (vk_.rtEnabled()) {
        std::vector<VkImageView> albedoViews(11);
        for (size_t i = 0; i < 11; ++i) albedoViews[i] = materials_[i].albedo.view;
        if (!rtRefl_.init(vk_, descPool_, samplerAnisoRepeat_, samplerLinearClamp_,
                          albedoViews, rtStatic, rtInst, rtCars)) {
            std::cerr << "[ERROR] Hardware RT reflection initialization failed.\n";
            return false;
        }
        std::array<VkBuffer, FRAMES> uboBufs{};
        for (uint32_t f = 0; f < FRAMES; ++f) uboBufs[f] = mainUbo_[f].buffer;
        if (!rtRefl_.createSwapchainTargets(vk_.swapchainExtent().width, vk_.swapchainExtent().height,
                                            hdrColor_.view, hdrDepth_.view,
                                            rtNormalRough_.view, rtReflParams_.view, uboBufs)) {
            std::cerr << "[ERROR] Hardware RT swapchain targets creation failed.\n";
            return false;
        }
    }

    if (!createPipelines()) return false;
    updateStaticDescriptorSets();

    hudBuilder_.init(fontAtlas_, track);
    forceAllCubeFaces_ = true;
    resetExposure_ = true;
    return true;
}

void Renderer::shutdown() {
    VkDevice dev = vk_.device();
    if (dev == VK_NULL_HANDLE) return;
    vkDeviceWaitIdle(dev);

    rtRefl_.shutdown();

    if (timestampPool_) {
        vkDestroyQueryPool(dev, timestampPool_, nullptr);
        timestampPool_ = VK_NULL_HANDLE;
    }

    for (uint32_t i = 0; i < FRAMES; ++i) {
        if (imgAvailableSem_[i]) { vkDestroySemaphore(dev, imgAvailableSem_[i], nullptr); imgAvailableSem_[i] = VK_NULL_HANDLE; }
        if (inFlightFences_[i]) { vkDestroyFence(dev, inFlightFences_[i], nullptr); inFlightFences_[i] = VK_NULL_HANDLE; }
        vk_.destroyBuffer(particleVB_[i]);
        vk_.destroyBuffer(hudVB_[i]);
        vk_.destroyBuffer(mainUbo_[i]);
        vk_.destroyBuffer(planarUbo_[i]);
        for (int f = 0; f < 6; ++f) vk_.destroyBuffer(cubeUbo_[i][static_cast<size_t>(f)]);
    }
    for (auto s : renderFinishedSem_) if (s) vkDestroySemaphore(dev, s, nullptr);
    renderFinishedSem_.clear();
    vk_.destroyBuffer(skidVB_);
    vk_.destroyBuffer(adaptStateBuf_);

    for (auto& m : worldStaticMeshes_) destroyMesh(m);
    worldStaticMeshes_.clear();
    destroyMesh(seaMesh_);
    destroyMesh(distantMountainsMesh_);
    for (auto& b : worldInstancedBatches_) {
        destroyMesh(b.mesh);
        vk_.destroyBuffer(b.instanceBuffer);
    }
    worldInstancedBatches_.clear();

    for (auto& cg : carGpu_) {
        for (auto& m : cg.chassisOpaque) destroyMesh(m);
        for (auto& m : cg.chassisTransparent) destroyMesh(m);
        for (auto& m : cg.steeringWheel) destroyMesh(m);
        for (auto& m : cg.wheelRotating) destroyMesh(m);
        for (auto& m : cg.wheelCaliper) destroyMesh(m);
        destroyMesh(cg.contactShadow);
        cg.chassisOpaque.clear();
        cg.chassisTransparent.clear();
        cg.steeringWheel.clear();
        cg.wheelRotating.clear();
        cg.wheelCaliper.clear();
    }

    for (auto& mat : materials_) {
        vk_.destroyImage(mat.albedo);
        vk_.destroyImage(mat.normal);
        vk_.destroyImage(mat.orm);
    }
    materials_.clear();
    vk_.destroyImage(waterDepthTex_);
    vk_.destroyImage(particleTex_);
    vk_.destroyImage(contactShadowTex_);
    vk_.destroyImage(fontTex_);

    destroySwapchainDependentResources();
    destroyShadowResources();

    for (auto& fb : cubeFaceFBs_) if (fb) { vkDestroyFramebuffer(dev, fb, nullptr); fb = VK_NULL_HANDLE; }
    for (auto& iv : cubeFaceColorViews_) if (iv) { vkDestroyImageView(dev, iv, nullptr); iv = VK_NULL_HANDLE; }
    for (auto& iv : cubeMipReadViews_) if (iv) { vkDestroyImageView(dev, iv, nullptr); iv = VK_NULL_HANDLE; }
    for (auto& iv : cubeMipStorageViews_) if (iv) { vkDestroyImageView(dev, iv, nullptr); iv = VK_NULL_HANDLE; }
    vk_.destroyImage(envCube_);
    vk_.destroyImage(envCubeDepth_);
    vk_.destroyImage(dummyCube_);

    if (planarFB_) { vkDestroyFramebuffer(dev, planarFB_, nullptr); planarFB_ = VK_NULL_HANDLE; }
    vk_.destroyImage(planarColor_);
    vk_.destroyImage(planarDepth_);
    vk_.destroyImage(dummyPlanar_);

    auto destroyPipe = [&](VkPipeline& p) { if (p) { vkDestroyPipeline(dev, p, nullptr); p = VK_NULL_HANDLE; } };
    auto destroyPL   = [&](VkPipelineLayout& l) { if (l) { vkDestroyPipelineLayout(dev, l, nullptr); l = VK_NULL_HANDLE; } };
    destroyPipe(shadowStaticPipe_); destroyPipe(shadowInstPipe_); destroyPL(shadowPipeLayout_);
    destroyPipe(skyPipe_); destroyPipe(pbrStaticPipe_); destroyPipe(pbrInstPipe_);
    destroyPipe(pbrGlassPipe_); destroyPipe(contactShadowPipe_); destroyPipe(skidPipe_);
    destroyPipe(skyRtPipe_); destroyPipe(pbrRtStaticPipe_); destroyPipe(pbrRtInstPipe_);
    destroyPipe(pbrRtGlassPipe_); destroyPipe(contactShadowRtPipe_); destroyPipe(skidRtPipe_);
    destroyPL(pbrPipeLayout_);
    destroyPipe(particlePipe_); destroyPipe(particleOverlayPipe_); destroyPL(particlePipeLayout_);
    destroyPipe(prefilterPipe_); destroyPL(prefilterPipeLayout_);
    destroyPipe(adaptPipe_); destroyPL(adaptPipeLayout_);
    destroyPipe(bloomDownPipe_); destroyPipe(bloomUpPipe_); destroyPL(bloomPipeLayout_);
    destroyPipe(postPipe_); destroyPL(postPipeLayout_);
    destroyPipe(hudPipe_); destroyPL(hudPipeLayout_);

    if (shadowRenderPass_) { vkDestroyRenderPass(dev, shadowRenderPass_, nullptr); shadowRenderPass_ = VK_NULL_HANDLE; }
    if (hdrRenderPass_) { vkDestroyRenderPass(dev, hdrRenderPass_, nullptr); hdrRenderPass_ = VK_NULL_HANDLE; }
    if (hdrRtRenderPass_) { vkDestroyRenderPass(dev, hdrRtRenderPass_, nullptr); hdrRtRenderPass_ = VK_NULL_HANDLE; }
    if (particleOverlayRenderPass_) { vkDestroyRenderPass(dev, particleOverlayRenderPass_, nullptr); particleOverlayRenderPass_ = VK_NULL_HANDLE; }
    if (finalRenderPass_) { vkDestroyRenderPass(dev, finalRenderPass_, nullptr); finalRenderPass_ = VK_NULL_HANDLE; }

    auto destroyDSL = [&](VkDescriptorSetLayout& l) { if (l) { vkDestroyDescriptorSetLayout(dev, l, nullptr); l = VK_NULL_HANDLE; } };
    destroyDSL(sceneSetLayout_); destroyDSL(materialSetLayout_); destroyDSL(particleSetLayout_);
    destroyDSL(prefilterSetLayout_); destroyDSL(adaptSetLayout_); destroyDSL(bloomSetLayout_);
    destroyDSL(postSetLayout_); destroyDSL(hudSetLayout_);
    if (descPool_) { vkDestroyDescriptorPool(dev, descPool_, nullptr); descPool_ = VK_NULL_HANDLE; }

    if (samplerAnisoRepeat_) { vkDestroySampler(dev, samplerAnisoRepeat_, nullptr); samplerAnisoRepeat_ = VK_NULL_HANDLE; }
    if (samplerLinearClamp_) { vkDestroySampler(dev, samplerLinearClamp_, nullptr); samplerLinearClamp_ = VK_NULL_HANDLE; }
    if (samplerWater_) { vkDestroySampler(dev, samplerWater_, nullptr); samplerWater_ = VK_NULL_HANDLE; }
    if (samplerShadow_) { vkDestroySampler(dev, samplerShadow_, nullptr); samplerShadow_ = VK_NULL_HANDLE; }

    vk_.shutdown();
}

void Renderer::handleResize(uint32_t width, uint32_t height) {
    pendingWidth_ = width;
    pendingHeight_ = height;
    framebufferResized_ = true;
}

void Renderer::cycleShadowQuality() {
    if (settings_.shadowQuality == ShadowQuality::High) {
        settings_.shadowQuality = ShadowQuality::Medium;
        shadowSize_ = 1536;
    } else if (settings_.shadowQuality == ShadowQuality::Medium) {
        settings_.shadowQuality = ShadowQuality::Low;
        shadowSize_ = 1024;
    } else {
        settings_.shadowQuality = ShadowQuality::High;
        shadowSize_ = 2048;
    }
    vkDeviceWaitIdle(vk_.device());
    destroyShadowResources();
    createShadowResources(shadowSize_);
    updateStaticDescriptorSets();
}

void Renderer::cycleReflectionRate() {
    if (settings_.reflectionFacesPerFrame == 2) settings_.reflectionFacesPerFrame = 1;
    else if (settings_.reflectionFacesPerFrame == 1) settings_.reflectionFacesPerFrame = 6;
    else settings_.reflectionFacesPerFrame = 2;
}

bool Renderer::captureNextFrameToBMP(const std::string& bmpPath) {
    pendingScreenshotPath_ = bmpPath;
    return true;
}

bool Renderer::createSamplers() {
    VkDevice dev = vk_.device();
    VkSamplerCreateInfo s{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
    s.magFilter = VK_FILTER_LINEAR;
    s.minFilter = VK_FILTER_LINEAR;
    s.mipmapMode = VK_SAMPLER_MIPMAP_MODE_LINEAR;
    s.addressModeU = VK_SAMPLER_ADDRESS_MODE_REPEAT;
    s.addressModeV = VK_SAMPLER_ADDRESS_MODE_REPEAT;
    s.addressModeW = VK_SAMPLER_ADDRESS_MODE_REPEAT;
    s.anisotropyEnable = (vk_.maxAnisotropy() > 1.0f) ? VK_TRUE : VK_FALSE;
    s.maxAnisotropy = vk_.maxAnisotropy();
    s.maxLod = 12.0f;
    if (vkCreateSampler(dev, &s, nullptr, &samplerAnisoRepeat_) != VK_SUCCESS) return false;

    s.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    s.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    s.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    s.anisotropyEnable = VK_FALSE;
    if (vkCreateSampler(dev, &s, nullptr, &samplerLinearClamp_) != VK_SUCCESS) return false;

    // Shared water depth LUT: wraps along closed track s (U), clamps laterally (V)
    s.addressModeU = VK_SAMPLER_ADDRESS_MODE_REPEAT;
    s.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    s.maxLod = 1.0f;
    if (vkCreateSampler(dev, &s, nullptr, &samplerWater_) != VK_SUCCESS) return false;

    s.magFilter = VK_FILTER_NEAREST;
    s.minFilter = VK_FILTER_NEAREST;
    s.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
    s.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_BORDER;
    s.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_BORDER;
    s.borderColor = VK_BORDER_COLOR_FLOAT_OPAQUE_WHITE;
    s.maxLod = 1.0f;
    if (vkCreateSampler(dev, &s, nullptr, &samplerShadow_) != VK_SUCCESS) return false;
    return true;
}

bool Renderer::createDescriptorLayoutsAndPool() {
    VkDevice dev = vk_.device();
    auto makeLayout = [&](const std::vector<VkDescriptorSetLayoutBinding>& b, VkDescriptorSetLayout& out) {
        VkDescriptorSetLayoutCreateInfo ci{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
        ci.bindingCount = static_cast<uint32_t>(b.size());
        ci.pBindings = b.data();
        return vkCreateDescriptorSetLayout(dev, &ci, nullptr, &out) == VK_SUCCESS;
    };

    // Set 0 (Scene): UBO + shadowMap + envCube + planarRefl + rockAlbedo + rockNormal + waterDepthTex
    if (!makeLayout({
        {0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, nullptr},
        {1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr},
        {2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr},
        {3, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr},
        {4, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr},
        {5, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr},
        {6, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr},
    }, sceneSetLayout_)) return false;

    if (!makeLayout({
        {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr},
        {1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr},
        {2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr},
    }, materialSetLayout_)) return false;

    if (!makeLayout({{0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr}}, particleSetLayout_)) return false;
    if (!makeLayout({{0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr}}, hudSetLayout_)) return false;

    if (!makeLayout({
        {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
        {1, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
    }, prefilterSetLayout_)) return false;

    if (!makeLayout({
        {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
        {1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
        {2, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
    }, adaptSetLayout_)) return false;

    if (!makeLayout({
        {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
        {1, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
    }, bloomSetLayout_)) return false;

    if (!makeLayout({
        {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr},
        {1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr},
        {2, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr},
    }, postSetLayout_)) return false;

    std::vector<VkDescriptorPoolSize> sizes = {
        {VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 64},
        {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 360},
        {VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 48},
        {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 32},
    };
    // STRICT SEPARATION: Only include AS descriptor type when RT extension is actually enabled!
    if (vk_.rtEnabled()) {
        sizes.push_back({VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR, 4});
    }
    VkDescriptorPoolCreateInfo pci{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pci.maxSets = 192;
    pci.poolSizeCount = static_cast<uint32_t>(sizes.size());
    pci.pPoolSizes = sizes.data();
    return vkCreateDescriptorPool(dev, &pci, nullptr, &descPool_) == VK_SUCCESS;
}

bool Renderer::createRenderPasses() {
    VkDevice dev = vk_.device();

    // 1. Shadow Depth-Only Render Pass
    {
        VkAttachmentDescription depthAtt{};
        depthAtt.format = VK_FORMAT_D32_SFLOAT;
        depthAtt.samples = VK_SAMPLE_COUNT_1_BIT;
        depthAtt.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
        depthAtt.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        depthAtt.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        depthAtt.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        depthAtt.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        depthAtt.finalLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;

        VkAttachmentReference depthRef{0, VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL};
        VkSubpassDescription sub{};
        sub.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
        sub.pDepthStencilAttachment = &depthRef;

        VkSubpassDependency deps[2]{};
        deps[0].srcSubpass = VK_SUBPASS_EXTERNAL; deps[0].dstSubpass = 0;
        deps[0].srcStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
        deps[0].dstStageMask = VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT;
        deps[0].srcAccessMask = VK_ACCESS_SHADER_READ_BIT;
        deps[0].dstAccessMask = VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
        deps[1].srcSubpass = 0; deps[1].dstSubpass = VK_SUBPASS_EXTERNAL;
        deps[1].srcStageMask = VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT;
        deps[1].dstStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
        deps[1].srcAccessMask = VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
        deps[1].dstAccessMask = VK_ACCESS_SHADER_READ_BIT;

        VkRenderPassCreateInfo rpci{VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO};
        rpci.attachmentCount = 1; rpci.pAttachments = &depthAtt;
        rpci.subpassCount = 1; rpci.pSubpasses = &sub;
        rpci.dependencyCount = 2; rpci.pDependencies = deps;
        if (vkCreateRenderPass(dev, &rpci, nullptr, &shadowRenderPass_) != VK_SUCCESS) return false;
    }

    // 2. Standard HDR Render Pass (Raster Main, Cubemap, Planar)
    {
        VkAttachmentDescription atts[2]{};
        atts[0].format = VK_FORMAT_R16G16B16A16_SFLOAT;
        atts[0].samples = VK_SAMPLE_COUNT_1_BIT;
        atts[0].loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
        atts[0].storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        atts[0].stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        atts[0].stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        atts[0].initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        atts[0].finalLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;

        atts[1].format = VK_FORMAT_D32_SFLOAT;
        atts[1].samples = VK_SAMPLE_COUNT_1_BIT;
        atts[1].loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
        atts[1].storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        atts[1].stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        atts[1].stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        atts[1].initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        atts[1].finalLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL;

        VkAttachmentReference cRef{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
        VkAttachmentReference dRef{1, VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL};
        VkSubpassDescription sub{};
        sub.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
        sub.colorAttachmentCount = 1; sub.pColorAttachments = &cRef;
        sub.pDepthStencilAttachment = &dRef;

        VkSubpassDependency deps[2]{};
        deps[0].srcSubpass = VK_SUBPASS_EXTERNAL; deps[0].dstSubpass = 0;
        deps[0].srcStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT;
        deps[0].dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT;
        deps[0].srcAccessMask = VK_ACCESS_SHADER_READ_BIT;
        deps[0].dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
        deps[1].srcSubpass = 0; deps[1].dstSubpass = VK_SUBPASS_EXTERNAL;
        deps[1].srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT;
        deps[1].dstStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT;
        deps[1].srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
        deps[1].dstAccessMask = VK_ACCESS_SHADER_READ_BIT;

        VkRenderPassCreateInfo rpci{VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO};
        rpci.attachmentCount = 2; rpci.pAttachments = atts;
        rpci.subpassCount = 1; rpci.pSubpasses = &sub;
        rpci.dependencyCount = 2; rpci.pDependencies = deps;
        if (vkCreateRenderPass(dev, &rpci, nullptr, &hdrRenderPass_) != VK_SUCCESS) return false;
    }

    // 3. Hardware RT MRT Render Pass + Post-RT Particle Overlay Pass (ONLY when vk_.rtEnabled()!)
    if (vk_.rtEnabled()) {
        VkAttachmentDescription atts[4]{};
        for (int i = 0; i < 3; ++i) {
            atts[i].format = VK_FORMAT_R16G16B16A16_SFLOAT;
            atts[i].samples = VK_SAMPLE_COUNT_1_BIT;
            atts[i].loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
            atts[i].storeOp = VK_ATTACHMENT_STORE_OP_STORE;
            atts[i].stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
            atts[i].stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
            atts[i].initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
            atts[i].finalLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        }
        atts[3].format = VK_FORMAT_D32_SFLOAT;
        atts[3].samples = VK_SAMPLE_COUNT_1_BIT;
        atts[3].loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
        atts[3].storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        atts[3].stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        atts[3].stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        atts[3].initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        atts[3].finalLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL;

        VkAttachmentReference cRefs[3] = {
            {0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL},
            {1, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL},
            {2, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL},
        };
        VkAttachmentReference dRef{3, VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL};
        VkSubpassDescription sub{};
        sub.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
        sub.colorAttachmentCount = 3; sub.pColorAttachments = cRefs;
        sub.pDepthStencilAttachment = &dRef;

        VkSubpassDependency deps[2]{};
        deps[0].srcSubpass = VK_SUBPASS_EXTERNAL; deps[0].dstSubpass = 0;
        deps[0].srcStageMask = VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT;
        deps[0].dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT;
        deps[0].srcAccessMask = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT;
        deps[0].dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
        deps[1].srcSubpass = 0; deps[1].dstSubpass = VK_SUBPASS_EXTERNAL;
        deps[1].srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT;
        deps[1].dstStageMask = VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT;
        deps[1].srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
        deps[1].dstAccessMask = VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT;

        VkRenderPassCreateInfo rpci{VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO};
        rpci.attachmentCount = 4; rpci.pAttachments = atts;
        rpci.subpassCount = 1; rpci.pSubpasses = &sub;
        rpci.dependencyCount = 2; rpci.pDependencies = deps;
        if (vkCreateRenderPass(dev, &rpci, nullptr, &hdrRtRenderPass_) != VK_SUCCESS) return false;

        // Post-RT Particle Overlay Pass (LOAD_OP_LOAD hdrColor + read-only depth test!)
        VkAttachmentDescription patts[2]{};
        patts[0].format = VK_FORMAT_R16G16B16A16_SFLOAT;
        patts[0].samples = VK_SAMPLE_COUNT_1_BIT;
        patts[0].loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
        patts[0].storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        patts[0].stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        patts[0].stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        patts[0].initialLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        patts[0].finalLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;

        patts[1].format = VK_FORMAT_D32_SFLOAT;
        patts[1].samples = VK_SAMPLE_COUNT_1_BIT;
        patts[1].loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
        patts[1].storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        patts[1].stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        patts[1].stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        patts[1].initialLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL;
        patts[1].finalLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL;

        VkAttachmentReference pcRef{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
        VkAttachmentReference pdRef{1, VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL};
        VkSubpassDescription psub{};
        psub.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
        psub.colorAttachmentCount = 1; psub.pColorAttachments = &pcRef;
        psub.pDepthStencilAttachment = &pdRef;

        VkSubpassDependency pdeps[2]{};
        pdeps[0].srcSubpass = VK_SUBPASS_EXTERNAL; pdeps[0].dstSubpass = 0;
        pdeps[0].srcStageMask = VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT;
        pdeps[0].dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT;
        pdeps[0].srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
        pdeps[0].dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_READ_BIT | VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_READ_BIT;
        pdeps[1].srcSubpass = 0; pdeps[1].dstSubpass = VK_SUBPASS_EXTERNAL;
        pdeps[1].srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
        pdeps[1].dstStageMask = VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
        pdeps[1].srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
        pdeps[1].dstAccessMask = VK_ACCESS_SHADER_READ_BIT;

        VkRenderPassCreateInfo prpci{VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO};
        prpci.attachmentCount = 2; prpci.pAttachments = patts;
        prpci.subpassCount = 1; prpci.pSubpasses = &psub;
        prpci.dependencyCount = 2; prpci.pDependencies = pdeps;
        if (vkCreateRenderPass(dev, &prpci, nullptr, &particleOverlayRenderPass_) != VK_SUCCESS) return false;
    }

    // 4. Final Swapchain Render Pass (Tonemap + FXAA + Post-Tonemap Crisp HUD)
    {
        VkAttachmentDescription colAtt{};
        colAtt.format = vk_.swapchainFormat();
        colAtt.samples = VK_SAMPLE_COUNT_1_BIT;
        colAtt.loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        colAtt.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        colAtt.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        colAtt.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        colAtt.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        colAtt.finalLayout = VK_IMAGE_LAYOUT_PRESENT_SRC_KHR;

        VkAttachmentReference cRef{0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
        VkSubpassDescription sub{};
        sub.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
        sub.colorAttachmentCount = 1; sub.pColorAttachments = &cRef;

        VkSubpassDependency dep{};
        dep.srcSubpass = VK_SUBPASS_EXTERNAL; dep.dstSubpass = 0;
        dep.srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT;
        dep.dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT;
        dep.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
        dep.dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_SHADER_READ_BIT;

        VkRenderPassCreateInfo rpci{VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO};
        rpci.attachmentCount = 1; rpci.pAttachments = &colAtt;
        rpci.subpassCount = 1; rpci.pSubpasses = &sub;
        rpci.dependencyCount = 1; rpci.pDependencies = &dep;
        if (vkCreateRenderPass(dev, &rpci, nullptr, &finalRenderPass_) != VK_SUCCESS) return false;
    }

    return true;
}

bool Renderer::createShadowResources(uint32_t size) {
    VkDevice dev = vk_.device();
    shadowSize_ = size;
    shadowMap_ = vk_.createImage(size, size, VK_FORMAT_D32_SFLOAT,
                                 VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                                 VK_IMAGE_ASPECT_DEPTH_BIT, 1, 3, 0, VK_IMAGE_VIEW_TYPE_2D_ARRAY);
    for (uint32_t c = 0; c < 3; ++c) {
        VkImageViewCreateInfo iv{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
        iv.image = shadowMap_.image;
        iv.viewType = VK_IMAGE_VIEW_TYPE_2D;
        iv.format = VK_FORMAT_D32_SFLOAT;
        iv.subresourceRange = {VK_IMAGE_ASPECT_DEPTH_BIT, 0, 1, c, 1};
        if (vkCreateImageView(dev, &iv, nullptr, &shadowLayerViews_[c]) != VK_SUCCESS) return false;

        VkFramebufferCreateInfo fb{VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO};
        fb.renderPass = shadowRenderPass_;
        fb.attachmentCount = 1;
        fb.pAttachments = &shadowLayerViews_[c];
        fb.width = size; fb.height = size; fb.layers = 1;
        if (vkCreateFramebuffer(dev, &fb, nullptr, &shadowFBs_[c]) != VK_SUCCESS) return false;
    }
    return true;
}

void Renderer::destroyShadowResources() {
    VkDevice dev = vk_.device();
    for (uint32_t c = 0; c < 3; ++c) {
        if (shadowFBs_[c]) { vkDestroyFramebuffer(dev, shadowFBs_[c], nullptr); shadowFBs_[c] = VK_NULL_HANDLE; }
        if (shadowLayerViews_[c]) { vkDestroyImageView(dev, shadowLayerViews_[c], nullptr); shadowLayerViews_[c] = VK_NULL_HANDLE; }
    }
    vk_.destroyImage(shadowMap_);
}

bool Renderer::createDummyReflectionImages() {
    dummyCube_ = vk_.createImage(1, 1, VK_FORMAT_R16G16B16A16_SFLOAT,
                                 VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT,
                                 VK_IMAGE_ASPECT_COLOR_BIT, 1, 6,
                                 VK_IMAGE_CREATE_CUBE_COMPATIBLE_BIT, VK_IMAGE_VIEW_TYPE_CUBE);
    dummyPlanar_ = vk_.createImage(1, 1, VK_FORMAT_R16G16B16A16_SFLOAT,
                                   VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT,
                                   VK_IMAGE_ASPECT_COLOR_BIT, 1, 1);
    vk_.immediateSubmit([&](VkCommandBuffer cmd) {
        VulkanContext::transitionImageLayout(cmd, dummyCube_.image, VK_IMAGE_LAYOUT_UNDEFINED,
                                             VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 6);
        VkClearColorValue cv{{0.35f, 0.52f, 0.78f, 1.0f}};
        VkImageSubresourceRange rng{VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 6};
        vkCmdClearColorImage(cmd, dummyCube_.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, &cv, 1, &rng);
        VulkanContext::transitionImageLayout(cmd, dummyCube_.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                                             VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 6);

        VulkanContext::transitionImageLayout(cmd, dummyPlanar_.image, VK_IMAGE_LAYOUT_UNDEFINED,
                                             VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL);
        VkImageSubresourceRange rng1{VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        vkCmdClearColorImage(cmd, dummyPlanar_.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, &cv, 1, &rng1);
        VulkanContext::transitionImageLayout(cmd, dummyPlanar_.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                                             VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
    });
    return true;
}

bool Renderer::createCubemapResources() {
    VkDevice dev = vk_.device();
    envCube_ = vk_.createImage(CUBE_SIZE, CUBE_SIZE, VK_FORMAT_R16G16B16A16_SFLOAT,
                               VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_STORAGE_BIT,
                               VK_IMAGE_ASPECT_COLOR_BIT, CUBE_MIPS, 6,
                               VK_IMAGE_CREATE_CUBE_COMPATIBLE_BIT, VK_IMAGE_VIEW_TYPE_CUBE);
    envCubeDepth_ = vk_.createImage(CUBE_SIZE, CUBE_SIZE, VK_FORMAT_D32_SFLOAT,
                                    VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                                    VK_IMAGE_ASPECT_DEPTH_BIT, 1, 1);

    vk_.immediateSubmit([&](VkCommandBuffer cmd) {
        VulkanContext::transitionImageLayout(cmd, envCube_.image, VK_IMAGE_LAYOUT_UNDEFINED,
                                             VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_IMAGE_ASPECT_COLOR_BIT, 0, CUBE_MIPS, 0, 6);
    });

    for (uint32_t f = 0; f < 6; ++f) {
        VkImageViewCreateInfo iv{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
        iv.image = envCube_.image;
        iv.viewType = VK_IMAGE_VIEW_TYPE_2D;
        iv.format = VK_FORMAT_R16G16B16A16_SFLOAT;
        iv.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, f, 1};
        if (vkCreateImageView(dev, &iv, nullptr, &cubeFaceColorViews_[f]) != VK_SUCCESS) return false;

        VkImageView atts[2] = {cubeFaceColorViews_[f], envCubeDepth_.view};
        VkFramebufferCreateInfo fb{VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO};
        fb.renderPass = hdrRenderPass_;
        fb.attachmentCount = 2; fb.pAttachments = atts;
        fb.width = CUBE_SIZE; fb.height = CUBE_SIZE; fb.layers = 1;
        if (vkCreateFramebuffer(dev, &fb, nullptr, &cubeFaceFBs_[f]) != VK_SUCCESS) return false;
    }

    for (uint32_t m = 0; m < CUBE_MIPS; ++m) {
        VkImageViewCreateInfo rv{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
        rv.image = envCube_.image;
        rv.viewType = VK_IMAGE_VIEW_TYPE_CUBE;
        rv.format = VK_FORMAT_R16G16B16A16_SFLOAT;
        rv.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, m, 1, 0, 6};
        if (vkCreateImageView(dev, &rv, nullptr, &cubeMipReadViews_[m]) != VK_SUCCESS) return false;

        VkImageViewCreateInfo sv{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
        sv.image = envCube_.image;
        sv.viewType = VK_IMAGE_VIEW_TYPE_2D_ARRAY;
        sv.format = VK_FORMAT_R16G16B16A16_SFLOAT;
        sv.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, m, 1, 0, 6};
        if (vkCreateImageView(dev, &sv, nullptr, &cubeMipStorageViews_[m]) != VK_SUCCESS) return false;
    }

    std::array<VkDescriptorSetLayout, CUBE_MIPS - 1> layouts;
    layouts.fill(prefilterSetLayout_);
    VkDescriptorSetAllocateInfo ai{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    ai.descriptorPool = descPool_;
    ai.descriptorSetCount = CUBE_MIPS - 1;
    ai.pSetLayouts = layouts.data();
    if (vkAllocateDescriptorSets(dev, &ai, prefilterDescSets_.data()) != VK_SUCCESS) return false;

    for (uint32_t m = 1; m < CUBE_MIPS; ++m) {
        VkDescriptorImageInfo srcInfo{samplerLinearClamp_, cubeMipReadViews_[m - 1], VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        VkDescriptorImageInfo dstInfo{VK_NULL_HANDLE, cubeMipStorageViews_[m], VK_IMAGE_LAYOUT_GENERAL};
        VkWriteDescriptorSet w[2]{};
        w[0] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, prefilterDescSets_[m - 1], 0, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &srcInfo, nullptr, nullptr};
        w[1] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, prefilterDescSets_[m - 1], 1, 0, 1, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, &dstInfo, nullptr, nullptr};
        vkUpdateDescriptorSets(dev, 2, w, 0, nullptr);
    }
    return true;
}

bool Renderer::createPlanarResources() {
    VkDevice dev = vk_.device();
    planarColor_ = vk_.createImage(PLANAR_W, PLANAR_H, VK_FORMAT_R16G16B16A16_SFLOAT,
                                   VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT,
                                   VK_IMAGE_ASPECT_COLOR_BIT, 1, 1);
    planarDepth_ = vk_.createImage(PLANAR_W, PLANAR_H, VK_FORMAT_D32_SFLOAT,
                                   VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                                   VK_IMAGE_ASPECT_DEPTH_BIT, 1, 1);

    vk_.immediateSubmit([&](VkCommandBuffer cmd) {
        VulkanContext::transitionImageLayout(cmd, planarColor_.image, VK_IMAGE_LAYOUT_UNDEFINED,
                                             VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
    });

    VkImageView atts[2] = {planarColor_.view, planarDepth_.view};
    VkFramebufferCreateInfo fb{VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO};
    fb.renderPass = hdrRenderPass_;
    fb.attachmentCount = 2; fb.pAttachments = atts;
    fb.width = PLANAR_W; fb.height = PLANAR_H; fb.layers = 1;
    return vkCreateFramebuffer(dev, &fb, nullptr, &planarFB_) == VK_SUCCESS;
}

bool Renderer::createSwapchainDependentResources() {
    VkDevice dev = vk_.device();
    VkExtent2D ext = vk_.swapchainExtent();
    uint32_t w = std::max(1u, ext.width);
    uint32_t h = std::max(1u, ext.height);

    VkImageUsageFlags hdrUsage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
    if (vk_.rtEnabled()) hdrUsage |= VK_IMAGE_USAGE_STORAGE_BIT;

    hdrColor_ = vk_.createImage(w, h, VK_FORMAT_R16G16B16A16_SFLOAT, hdrUsage, VK_IMAGE_ASPECT_COLOR_BIT, 1, 1);
    hdrDepth_ = vk_.createImage(w, h, VK_FORMAT_D32_SFLOAT,
                                VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                                VK_IMAGE_ASPECT_DEPTH_BIT, 1, 1);

    if (vk_.rtEnabled()) {
        rtNormalRough_ = vk_.createImage(w, h, VK_FORMAT_R16G16B16A16_SFLOAT,
                                         VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                                         VK_IMAGE_ASPECT_COLOR_BIT, 1, 1);
        rtReflParams_  = vk_.createImage(w, h, VK_FORMAT_R16G16B16A16_SFLOAT,
                                         VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                                         VK_IMAGE_ASPECT_COLOR_BIT, 1, 1);

        VkImageView rtAtts[4] = {hdrColor_.view, rtNormalRough_.view, rtReflParams_.view, hdrDepth_.view};
        VkFramebufferCreateInfo rfb{VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO};
        rfb.renderPass = hdrRtRenderPass_;
        rfb.attachmentCount = 4; rfb.pAttachments = rtAtts;
        rfb.width = w; rfb.height = h; rfb.layers = 1;
        if (vkCreateFramebuffer(dev, &rfb, nullptr, &hdrRtFB_) != VK_SUCCESS) return false;

        VkImageView poAtts[2] = {hdrColor_.view, hdrDepth_.view};
        VkFramebufferCreateInfo pfb{VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO};
        pfb.renderPass = particleOverlayRenderPass_;
        pfb.attachmentCount = 2; pfb.pAttachments = poAtts;
        pfb.width = w; pfb.height = h; pfb.layers = 1;
        if (vkCreateFramebuffer(dev, &pfb, nullptr, &particleOverlayFB_) != VK_SUCCESS) return false;
    } else {
        VkImageView hdrAtts[2] = {hdrColor_.view, hdrDepth_.view};
        VkFramebufferCreateInfo fbCI{VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO};
        fbCI.renderPass = hdrRenderPass_;
        fbCI.attachmentCount = 2; fbCI.pAttachments = hdrAtts;
        fbCI.width = w; fbCI.height = h; fbCI.layers = 1;
        if (vkCreateFramebuffer(dev, &fbCI, nullptr, &hdrFB_) != VK_SUCCESS) return false;
    }

    uint32_t bw = std::max(1u, w / 2);
    uint32_t bh = std::max(1u, h / 2);
    for (uint32_t i = 0; i < BLOOM_MIPS; ++i) {
        bloomImgs_[i] = vk_.createImage(bw, bh, VK_FORMAT_R16G16B16A16_SFLOAT,
                                        VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                                        VK_IMAGE_ASPECT_COLOR_BIT, 1, 1);
        bw = std::max(1u, bw / 2);
        bh = std::max(1u, bh / 2);
    }

    vk_.immediateSubmit([&](VkCommandBuffer cmd) {
        for (uint32_t i = 0; i < BLOOM_MIPS; ++i) {
            VulkanContext::transitionImageLayout(cmd, bloomImgs_[i].image, VK_IMAGE_LAYOUT_UNDEFINED,
                                                 VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
        }
    });

    swapchainFBs_.resize(vk_.swapchainImageViews().size());
    renderFinishedSem_.resize(vk_.swapchainImageViews().size(), VK_NULL_HANDLE);
    VkSemaphoreCreateInfo semCI{VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
    for (size_t i = 0; i < swapchainFBs_.size(); ++i) {
        VkImageView att = vk_.swapchainImageViews()[i];
        VkFramebufferCreateInfo scFB{VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO};
        scFB.renderPass = finalRenderPass_;
        scFB.attachmentCount = 1; scFB.pAttachments = &att;
        scFB.width = w; scFB.height = h; scFB.layers = 1;
        if (vkCreateFramebuffer(dev, &scFB, nullptr, &swapchainFBs_[i]) != VK_SUCCESS) return false;
        if (vkCreateSemaphore(dev, &semCI, nullptr, &renderFinishedSem_[i]) != VK_SUCCESS) return false;
    }

    if (adaptDescSet_ == VK_NULL_HANDLE) {
        auto allocOne = [&](VkDescriptorSetLayout l, VkDescriptorSet& dst) {
            VkDescriptorSetAllocateInfo ai{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
            ai.descriptorPool = descPool_; ai.descriptorSetCount = 1; ai.pSetLayouts = &l;
            return vkAllocateDescriptorSets(dev, &ai, &dst) == VK_SUCCESS;
        };
        if (!allocOne(adaptSetLayout_, adaptDescSet_)) return false;
        if (!allocOne(postSetLayout_, postDescSet_)) return false;
        for (uint32_t i = 0; i < BLOOM_MIPS; ++i) if (!allocOne(bloomSetLayout_, bloomDownDescSets_[i])) return false;
        for (uint32_t i = 0; i < BLOOM_MIPS - 1; ++i) if (!allocOne(bloomSetLayout_, bloomUpDescSets_[i])) return false;
    }

    for (uint32_t i = 0; i < BLOOM_MIPS; ++i) {
        VkImageView srcV = (i == 0) ? hdrColor_.view : bloomImgs_[i - 1].view;
        VkDescriptorImageInfo sI{samplerLinearClamp_, srcV, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        VkDescriptorImageInfo dI{VK_NULL_HANDLE, bloomImgs_[i].view, VK_IMAGE_LAYOUT_GENERAL};
        VkWriteDescriptorSet wr[2]{};
        wr[0] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, bloomDownDescSets_[i], 0, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &sI, nullptr, nullptr};
        wr[1] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, bloomDownDescSets_[i], 1, 0, 1, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, &dI, nullptr, nullptr};
        vkUpdateDescriptorSets(dev, 2, wr, 0, nullptr);
    }
    for (uint32_t i = 0; i < BLOOM_MIPS - 1; ++i) {
        VkDescriptorImageInfo lI{samplerLinearClamp_, bloomImgs_[i + 1].view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        VkDescriptorImageInfo hI{VK_NULL_HANDLE, bloomImgs_[i].view, VK_IMAGE_LAYOUT_GENERAL};
        VkWriteDescriptorSet wr[2]{};
        wr[0] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, bloomUpDescSets_[i], 0, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &lI, nullptr, nullptr};
        wr[1] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, bloomUpDescSets_[i], 1, 0, 1, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, &hI, nullptr, nullptr};
        vkUpdateDescriptorSets(dev, 2, wr, 0, nullptr);
    }

    return true;
}

void Renderer::destroySwapchainDependentResources() {
    VkDevice dev = vk_.device();
    for (auto fb : swapchainFBs_) if (fb) vkDestroyFramebuffer(dev, fb, nullptr);
    swapchainFBs_.clear();
    for (auto s : renderFinishedSem_) if (s) vkDestroySemaphore(dev, s, nullptr);
    renderFinishedSem_.clear();
    if (hdrFB_) { vkDestroyFramebuffer(dev, hdrFB_, nullptr); hdrFB_ = VK_NULL_HANDLE; }
    if (hdrRtFB_) { vkDestroyFramebuffer(dev, hdrRtFB_, nullptr); hdrRtFB_ = VK_NULL_HANDLE; }
    if (particleOverlayFB_) { vkDestroyFramebuffer(dev, particleOverlayFB_, nullptr); particleOverlayFB_ = VK_NULL_HANDLE; }
    vk_.destroyImage(rtNormalRough_);
    vk_.destroyImage(rtReflParams_);
    vk_.destroyImage(hdrColor_);
    vk_.destroyImage(hdrDepth_);
    for (auto& b : bloomImgs_) vk_.destroyImage(b);
}

GpuMesh Renderer::uploadMesh(const MeshData& m) const {
    GpuMesh out;
    out.material = m.material;
    out.bounds = m.bounds;
    out.transparent = m.transparent;
    out.doubleSided = m.doubleSided;
    out.vertexCount = static_cast<uint32_t>(m.vertices.size());
    out.indexCount = static_cast<uint32_t>(m.indices.size());
    if (!m.vertices.empty() && !m.indices.empty()) {
        VkBufferUsageFlags extra = vk_.rtEnabled()
            ? (VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT |
               VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_BIT_KHR |
               VK_BUFFER_USAGE_STORAGE_BUFFER_BIT)
            : 0u;
        out.vertexBuffer = vk_.createDeviceLocalBuffer(m.vertices.data(), m.vertices.size() * sizeof(Vertex),
                                                       VK_BUFFER_USAGE_VERTEX_BUFFER_BIT | extra);
        out.indexBuffer  = vk_.createDeviceLocalBuffer(m.indices.data(), m.indices.size() * sizeof(uint32_t),
                                                       VK_BUFFER_USAGE_INDEX_BUFFER_BIT | extra);
    }
    return out;
}

void Renderer::destroyMesh(GpuMesh& m) const {
    vk_.destroyBuffer(m.vertexBuffer);
    vk_.destroyBuffer(m.indexBuffer);
    m.vertexCount = 0;
    m.indexCount = 0;
}

RtMeshInput Renderer::makeRtMeshInput(const GpuMesh& gm, const CarPaintPalette* palette) const {
    RtMeshInput ri{};
    ri.vertexAddr = gm.vertexBuffer.deviceAddress;
    ri.indexAddr  = gm.indexBuffer.deviceAddress;
    ri.vertexCount = gm.vertexCount;
    ri.indexCount  = gm.indexCount;
    ri.material    = gm.material;
    ri.texGroup    = materialToTexGroup(gm.material);
    ri.alphaTest   = (gm.material == MaterialId::PineFoliage);

    VehicleRenderPose dummyPose{};
    ObjectPushConstant pc{};
    fillMaterialPushConstant(gm.material, Mat4::identity(), dummyPose, palette, pc);
    ri.baseColor = pc.baseColor;
    ri.emissive  = {pc.emissive.x, pc.emissive.y, pc.emissive.z, 0.0f};
    ri.roughness = pc.matParams.y;
    ri.metallic  = pc.matParams.z;
    return ri;
}

bool Renderer::uploadAssets(const Track& track,
                            std::vector<RtMeshInput>& outRtStatic,
                            std::vector<std::pair<RtMeshInput, std::vector<InstanceTransform>>>& outRtInst,
                            std::array<RtCarBuildInput, MAX_CARS>& outRtCars) {
    VkDevice dev = vk_.device();

    ProceduralAssetTextures tex = generateAllProceduralTextures();
    fontAtlas_ = tex.font;

    const MaterialTextureSet* sets[11] = {
        &tex.asphalt, &tex.curb, &tex.terrainGrass, &tex.cliffRock, &tex.guardrail,
        &tex.concrete, &tex.bark, &tex.pineFoliage, &tex.signAtlas, &tex.tireTread, &tex.brakeRotor
    };

    materials_.resize(11);
    for (int i = 0; i < 11; ++i) {
        materials_[static_cast<size_t>(i)].albedo = vk_.uploadTexture2D(sets[i]->albedo, true);
        materials_[static_cast<size_t>(i)].normal = vk_.uploadTexture2D(sets[i]->normal, true);
        materials_[static_cast<size_t>(i)].orm    = vk_.uploadTexture2D(sets[i]->orm, true);

        VkDescriptorSetAllocateInfo ai{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
        ai.descriptorPool = descPool_; ai.descriptorSetCount = 1; ai.pSetLayouts = &materialSetLayout_;
        if (vkAllocateDescriptorSets(dev, &ai, &materials_[static_cast<size_t>(i)].descSet) != VK_SUCCESS) return false;

        VkDescriptorImageInfo i0{samplerAnisoRepeat_, materials_[static_cast<size_t>(i)].albedo.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        VkDescriptorImageInfo i1{samplerAnisoRepeat_, materials_[static_cast<size_t>(i)].normal.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        VkDescriptorImageInfo i2{samplerAnisoRepeat_, materials_[static_cast<size_t>(i)].orm.view,    VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        VkWriteDescriptorSet w[3]{};
        w[0] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, materials_[static_cast<size_t>(i)].descSet, 0, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &i0, nullptr, nullptr};
        w[1] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, materials_[static_cast<size_t>(i)].descSet, 1, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &i1, nullptr, nullptr};
        w[2] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, materials_[static_cast<size_t>(i)].descSet, 2, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &i2, nullptr, nullptr};
        vkUpdateDescriptorSets(dev, 3, w, 0, nullptr);
    }

    // Shared continuous water-depth field LUT (identical to physics & AI!)
    {
        ImageData waterImg;
        waterImg.width = 1024;
        waterImg.height = 64;
        waterImg.channels = 4;
        waterImg.srgb = false;
        track.buildWaterLookupRGBA8(1024, 64, waterImg.pixels);
        waterDepthTex_ = vk_.uploadTexture2D(waterImg, false);
    }

    particleTex_      = vk_.uploadTexture2D(tex.particleAtlas, true);
    contactShadowTex_ = vk_.uploadTexture2D(tex.contactShadow, false);
    fontTex_          = vk_.uploadTexture2D(tex.font.sdfImage, false);

    auto allocSet = [&](VkDescriptorSetLayout l, VkDescriptorSet& dst) {
        VkDescriptorSetAllocateInfo ai{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
        ai.descriptorPool = descPool_; ai.descriptorSetCount = 1; ai.pSetLayouts = &l;
        return vkAllocateDescriptorSets(dev, &ai, &dst) == VK_SUCCESS;
    };
    if (!allocSet(particleSetLayout_, particleDescSet_)) return false;
    if (!allocSet(hudSetLayout_, hudDescSet_)) return false;
    if (!allocSet(materialSetLayout_, contactShadowMatDescSet_)) return false;

    {
        VkDescriptorImageInfo pi{samplerLinearClamp_, particleTex_.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        VkDescriptorImageInfo fi{samplerLinearClamp_, fontTex_.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        VkDescriptorImageInfo ci{samplerLinearClamp_, contactShadowTex_.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        VkDescriptorImageInfo ni{samplerAnisoRepeat_, materials_[5].normal.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        VkDescriptorImageInfo oi{samplerAnisoRepeat_, materials_[5].orm.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        VkWriteDescriptorSet w[5]{};
        w[0] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, particleDescSet_, 0, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &pi, nullptr, nullptr};
        w[1] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, hudDescSet_, 0, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &fi, nullptr, nullptr};
        w[2] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, contactShadowMatDescSet_, 0, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &ci, nullptr, nullptr};
        w[3] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, contactShadowMatDescSet_, 1, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &ni, nullptr, nullptr};
        w[4] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, contactShadowMatDescSet_, 2, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &oi, nullptr, nullptr};
        vkUpdateDescriptorSets(dev, 5, w, 0, nullptr);
    }

    // 2. World Meshes
    WorldMeshes wm = generateWorldMeshes(track);
    galleryLights_ = wm.galleryLights;

    worldStaticMeshes_.reserve(wm.staticMeshes.size());
    for (const auto& m : wm.staticMeshes) {
        if (m.indices.empty()) continue;
        worldStaticMeshes_.push_back(uploadMesh(m));
        if (vk_.rtEnabled()) outRtStatic.push_back(makeRtMeshInput(worldStaticMeshes_.back()));
    }
    seaMesh_ = uploadMesh(wm.seaMesh);
    distantMountainsMesh_ = uploadMesh(wm.distantMountains);
    if (vk_.rtEnabled() && seaMesh_.indexCount > 0) outRtStatic.push_back(makeRtMeshInput(seaMesh_));

    for (const auto& batch : wm.instancedBatches) {
        if (batch.instances.empty() || batch.mesh.indices.empty()) continue;
        GpuInstancedBatch gb;
        gb.mesh = uploadMesh(batch.mesh);
        gb.instanceCount = static_cast<uint32_t>(batch.instances.size());
        gb.totalBounds = batch.totalBounds;
        gb.instanceBuffer = vk_.createDeviceLocalBuffer(
            batch.instances.data(),
            batch.instances.size() * sizeof(InstanceTransform),
            VK_BUFFER_USAGE_VERTEX_BUFFER_BIT);
        if (vk_.rtEnabled()) {
            outRtInst.push_back({makeRtMeshInput(gb.mesh), batch.instances});
        }
        worldInstancedBatches_.push_back(std::move(gb));
    }

    // 3. All 4 Distinct Race Car Archetypes (Player Red + Blue Expert + Green Interm + Yellow Rookie)
    for (int c = 0; c < MAX_CARS; ++c) {
        CarArchetype arch = static_cast<CarArchetype>(c);
        CarMeshes cm = generateCarMeshes(arch);
        CarGpuSet& cg = carGpu_[static_cast<size_t>(c)];
        cg.archetype = arch;
        cg.palette = cm.palette;
        cg.steeringWheelLocalPos = cm.steeringWheelLocalPos;

        for (const auto& m : cm.chassisOpaque)      cg.chassisOpaque.push_back(uploadMesh(m));
        for (const auto& m : cm.chassisTransparent) cg.chassisTransparent.push_back(uploadMesh(m));
        for (const auto& m : cm.steeringWheel)      cg.steeringWheel.push_back(uploadMesh(m));
        for (const auto& m : cm.wheelRotating)      cg.wheelRotating.push_back(uploadMesh(m));
        for (const auto& m : cm.wheelCaliper)       cg.wheelCaliper.push_back(uploadMesh(m));
        cg.contactShadow = uploadMesh(cm.contactShadow);

        if (vk_.rtEnabled()) {
            RtCarBuildInput& ri = outRtCars[static_cast<size_t>(c)];
            ri.archetype = arch;
            for (const auto& gm : cg.chassisOpaque)      ri.chassisParts.push_back(makeRtMeshInput(gm, &cg.palette));
            for (const auto& gm : cg.chassisTransparent) ri.chassisParts.push_back(makeRtMeshInput(gm, &cg.palette));
            for (const auto& gm : cg.wheelRotating)      ri.wheelParts.push_back(makeRtMeshInput(gm, &cg.palette));
            for (const auto& gm : cg.wheelCaliper)       ri.wheelParts.push_back(makeRtMeshInput(gm, &cg.palette));
        }
    }

    return true;
}

bool Renderer::createFrameSyncAndBuffers() {
    VkDevice dev = vk_.device();

    if (vk_.timestampsSupported()) {
        VkQueryPoolCreateInfo qpci{VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO};
        qpci.queryType = VK_QUERY_TYPE_TIMESTAMP;
        qpci.queryCount = FRAMES * 6;
        vkCreateQueryPool(dev, &qpci, nullptr, &timestampPool_);
    }

    float initAdapt[4] = {0.82f, 0.0f, 0.36f, 0.0f};
    adaptStateBuf_ = vk_.createDeviceLocalBuffer(initAdapt, sizeof(initAdapt), VK_BUFFER_USAGE_STORAGE_BUFFER_BIT);

    skidVB_ = vk_.createBuffer(static_cast<VkDeviceSize>(EffectsSystem::MAX_SKID_QUADS) * 6 * sizeof(SkidVertex),
                               VK_BUFFER_USAGE_VERTEX_BUFFER_BIT,
                               VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, true);

    VkCommandBufferAllocateInfo cbAI{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
    cbAI.commandPool = vk_.commandPool();
    cbAI.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    cbAI.commandBufferCount = FRAMES;
    if (vkAllocateCommandBuffers(dev, &cbAI, cmdBufs_.data()) != VK_SUCCESS) return false;

    for (uint32_t i = 0; i < FRAMES; ++i) {
        VkSemaphoreCreateInfo sci{VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
        VkFenceCreateInfo fci{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
        fci.flags = VK_FENCE_CREATE_SIGNALED_BIT;
        if (vkCreateSemaphore(dev, &sci, nullptr, &imgAvailableSem_[i]) != VK_SUCCESS) return false;
        if (vkCreateFence(dev, &fci, nullptr, &inFlightFences_[i]) != VK_SUCCESS) return false;

        particleVB_[i] = vk_.createBuffer(static_cast<VkDeviceSize>(EffectsSystem::MAX_PARTICLES) * 6 * sizeof(ParticleVertex),
                                          VK_BUFFER_USAGE_VERTEX_BUFFER_BIT,
                                          VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, true);
        hudVB_[i] = vk_.createBuffer(static_cast<VkDeviceSize>(MAX_HUD_VERTS) * sizeof(HudVertex),
                                     VK_BUFFER_USAGE_VERTEX_BUFFER_BIT,
                                     VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, true);

        mainUbo_[i] = vk_.createBuffer(sizeof(SceneUBOData), VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT,
                                       VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, true);

        auto allocScene = [&](VkDescriptorSet& dst) {
            VkDescriptorSetAllocateInfo ai{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
            ai.descriptorPool = descPool_; ai.descriptorSetCount = 1; ai.pSetLayouts = &sceneSetLayout_;
            return vkAllocateDescriptorSets(dev, &ai, &dst) == VK_SUCCESS;
        };
        if (!allocScene(mainSceneDesc_[i])) return false;

        if (!vk_.rtEnabled()) {
            planarUbo_[i] = vk_.createBuffer(sizeof(SceneUBOData), VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT,
                                             VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, true);
            if (!allocScene(planarSceneDesc_[i])) return false;
            for (int f = 0; f < 6; ++f) {
                cubeUbo_[i][static_cast<size_t>(f)] = vk_.createBuffer(
                    sizeof(SceneUBOData), VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT,
                    VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, true);
                if (!allocScene(cubeSceneDesc_[i][static_cast<size_t>(f)])) return false;
            }
        }
    }

    return true;
}

void Renderer::updateStaticDescriptorSets() {
    VkDevice dev = vk_.device();

    auto writeSceneSet = [&](VkDescriptorSet ds, VkBuffer uboBuf, VkImageView cubeView, VkImageView planarView) {
        VkDescriptorBufferInfo bi{uboBuf, 0, sizeof(SceneUBOData)};
        VkDescriptorImageInfo shI{samplerShadow_, shadowMap_.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        VkDescriptorImageInfo cbI{samplerLinearClamp_, cubeView, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        VkDescriptorImageInfo plI{samplerLinearClamp_, planarView, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        VkDescriptorImageInfo raI{samplerAnisoRepeat_, materials_[3].albedo.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        VkDescriptorImageInfo rnI{samplerAnisoRepeat_, materials_[3].normal.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        VkDescriptorImageInfo wtI{samplerWater_, waterDepthTex_.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};

        VkWriteDescriptorSet w[7]{};
        w[0] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, ds, 0, 0, 1, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, nullptr, &bi, nullptr};
        w[1] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, ds, 1, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &shI, nullptr, nullptr};
        w[2] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, ds, 2, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &cbI, nullptr, nullptr};
        w[3] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, ds, 3, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &plI, nullptr, nullptr};
        w[4] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, ds, 4, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &raI, nullptr, nullptr};
        w[5] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, ds, 5, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &rnI, nullptr, nullptr};
        w[6] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, ds, 6, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &wtI, nullptr, nullptr};
        vkUpdateDescriptorSets(dev, 7, w, 0, nullptr);
    };

    for (uint32_t i = 0; i < FRAMES; ++i) {
        if (vk_.rtEnabled()) {
            writeSceneSet(mainSceneDesc_[i], mainUbo_[i].buffer, dummyCube_.view, dummyPlanar_.view);
        } else {
            writeSceneSet(mainSceneDesc_[i],   mainUbo_[i].buffer,   envCube_.view,   planarColor_.view);
            writeSceneSet(planarSceneDesc_[i], planarUbo_[i].buffer, envCube_.view,   dummyPlanar_.view);
            for (int f = 0; f < 6; ++f) {
                writeSceneSet(cubeSceneDesc_[i][static_cast<size_t>(f)],
                              cubeUbo_[i][static_cast<size_t>(f)].buffer,
                              dummyCube_.view, dummyPlanar_.view);
            }
        }
    }

    VkDescriptorImageInfo hdrI{samplerLinearClamp_, hdrColor_.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    VkDescriptorImageInfo depI{samplerLinearClamp_, hdrDepth_.view, VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL};
    VkDescriptorImageInfo blmI{samplerLinearClamp_, bloomImgs_[0].view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    VkDescriptorBufferInfo bufI{adaptStateBuf_.buffer, 0, 16};
    VkWriteDescriptorSet w[6]{};
    w[0] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, adaptDescSet_, 0, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &hdrI, nullptr, nullptr};
    w[1] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, adaptDescSet_, 1, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &depI, nullptr, nullptr};
    w[2] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, adaptDescSet_, 2, 0, 1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, nullptr, &bufI, nullptr};
    w[3] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, postDescSet_,  0, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &hdrI, nullptr, nullptr};
    w[4] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, postDescSet_,  1, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &blmI, nullptr, nullptr};
    w[5] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, postDescSet_,  2, 0, 1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, nullptr, &bufI, nullptr};
    vkUpdateDescriptorSets(dev, 6, w, 0, nullptr);
}

bool Renderer::createPipelines() {
    VkDevice dev = vk_.device();

    auto stage = [](VkShaderStageFlagBits st, VkShaderModule mod) {
        VkPipelineShaderStageCreateInfo ci{VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
        ci.stage = st; ci.module = mod; ci.pName = "main";
        return ci;
    };

    VkVertexInputBindingDescription vtxBind0{0, sizeof(Vertex), VK_VERTEX_INPUT_RATE_VERTEX};
    VkVertexInputBindingDescription instBind1{1, sizeof(InstanceTransform), VK_VERTEX_INPUT_RATE_INSTANCE};
    std::vector<VkVertexInputAttributeDescription> vtxAttrs = {
        {0, 0, VK_FORMAT_R32G32B32_SFLOAT,    offsetof(Vertex, px)},
        {1, 0, VK_FORMAT_R32G32B32_SFLOAT,    offsetof(Vertex, nx)},
        {2, 0, VK_FORMAT_R32G32B32A32_SFLOAT, offsetof(Vertex, tx)},
        {3, 0, VK_FORMAT_R32G32_SFLOAT,       offsetof(Vertex, u)},
        {4, 0, VK_FORMAT_R32G32B32A32_SFLOAT, offsetof(Vertex, cr)},
    };
    std::vector<VkVertexInputAttributeDescription> instAttrs = vtxAttrs;
    instAttrs.push_back({5, 1, VK_FORMAT_R32G32B32A32_SFLOAT, 0});
    instAttrs.push_back({6, 1, VK_FORMAT_R32G32B32A32_SFLOAT, 16});
    instAttrs.push_back({7, 1, VK_FORMAT_R32G32B32A32_SFLOAT, 32});
    instAttrs.push_back({8, 1, VK_FORMAT_R32G32B32A32_SFLOAT, 48});
    instAttrs.push_back({9, 1, VK_FORMAT_R32G32B32A32_SFLOAT, 64});

    auto buildGfxPipe = [&](VkRenderPass rp, VkPipelineLayout layout, VkShaderModule vs, VkShaderModule fs,
                            const std::vector<VkVertexInputBindingDescription>& binds,
                            const std::vector<VkVertexInputAttributeDescription>& attrs,
                            bool depthTest, bool depthWrite, VkCompareOp depthOp,
                            bool blendEnable, VkCullModeFlags cullMode, bool dynamicFrontFace,
                            bool depthBias, uint32_t colorAttachCount, uint32_t mrtMaskOther,
                            VkPipeline& outPipe) -> bool {
        VkPipelineShaderStageCreateInfo stgs[2] = {stage(VK_SHADER_STAGE_VERTEX_BIT, vs), stage(VK_SHADER_STAGE_FRAGMENT_BIT, fs)};
        VkPipelineVertexInputStateCreateInfo vi{VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO};
        vi.vertexBindingDescriptionCount = static_cast<uint32_t>(binds.size());
        vi.pVertexBindingDescriptions = binds.data();
        vi.vertexAttributeDescriptionCount = static_cast<uint32_t>(attrs.size());
        vi.pVertexAttributeDescriptions = attrs.data();

        VkPipelineInputAssemblyStateCreateInfo ia{VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO};
        ia.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;

        VkPipelineViewportStateCreateInfo vp{VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO};
        vp.viewportCount = 1; vp.scissorCount = 1;

        VkPipelineRasterizationStateCreateInfo rs{VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO};
        rs.polygonMode = VK_POLYGON_MODE_FILL;
        rs.cullMode = cullMode;
        rs.frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE;
        rs.lineWidth = 1.0f;
        rs.depthBiasEnable = depthBias ? VK_TRUE : VK_FALSE;
        rs.depthBiasConstantFactor = depthBias ? 1.5f : 0.0f;
        rs.depthBiasSlopeFactor = depthBias ? 2.2f : 0.0f;

        VkPipelineMultisampleStateCreateInfo ms{VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO};
        ms.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;

        VkPipelineDepthStencilStateCreateInfo ds{VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO};
        ds.depthTestEnable = depthTest ? VK_TRUE : VK_FALSE;
        ds.depthWriteEnable = depthWrite ? VK_TRUE : VK_FALSE;
        ds.depthCompareOp = depthOp;

        std::array<VkPipelineColorBlendAttachmentState, 3> cbas{};
        for (uint32_t i = 0; i < colorAttachCount && i < 3; ++i) {
            cbas[i].colorWriteMask = (i == 0)
                ? (VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT | VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT)
                : mrtMaskOther;
            cbas[i].blendEnable = (i == 0 && blendEnable) ? VK_TRUE : VK_FALSE;
            cbas[i].srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
            cbas[i].dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
            cbas[i].colorBlendOp = VK_BLEND_OP_ADD;
            cbas[i].srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
            cbas[i].dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
            cbas[i].alphaBlendOp = VK_BLEND_OP_ADD;
        }

        VkPipelineColorBlendStateCreateInfo cb{VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO};
        cb.attachmentCount = colorAttachCount;
        cb.pAttachments = colorAttachCount ? cbas.data() : nullptr;

        std::vector<VkDynamicState> dynStates = {VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
        if (dynamicFrontFace) dynStates.push_back(VK_DYNAMIC_STATE_FRONT_FACE);
        VkPipelineDynamicStateCreateInfo dyn{VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO};
        dyn.dynamicStateCount = static_cast<uint32_t>(dynStates.size());
        dyn.pDynamicStates = dynStates.data();

        VkGraphicsPipelineCreateInfo pci{VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO};
        pci.stageCount = 2; pci.pStages = stgs;
        pci.pVertexInputState = &vi;
        pci.pInputAssemblyState = &ia;
        pci.pViewportState = &vp;
        pci.pRasterizationState = &rs;
        pci.pMultisampleState = &ms;
        pci.pDepthStencilState = &ds;
        pci.pColorBlendState = &cb;
        pci.pDynamicState = &dyn;
        pci.layout = layout;
        pci.renderPass = rp;
        return vkCreateGraphicsPipelines(dev, VK_NULL_HANDLE, 1, &pci, nullptr, &outPipe) == VK_SUCCESS;
    };

    constexpr uint32_t RGBA_MASK = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT | VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;

    // 1. Shadow Pipelines
    {
        VkPushConstantRange pcr{VK_SHADER_STAGE_VERTEX_BIT, 0, 128};
        VkPipelineLayoutCreateInfo lci{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
        lci.setLayoutCount = 1; lci.pSetLayouts = &materialSetLayout_;
        lci.pushConstantRangeCount = 1; lci.pPushConstantRanges = &pcr;
        if (vkCreatePipelineLayout(dev, &lci, nullptr, &shadowPipeLayout_) != VK_SUCCESS) return false;

        VkShaderModule vs = vk_.loadShaderModule("shaders/shadow.vert.spv");
        VkShaderModule vi = vk_.loadShaderModule("shaders/shadow_inst.vert.spv");
        VkShaderModule fs = vk_.loadShaderModule("shaders/shadow.frag.spv");
        if (!vs || !vi || !fs) return false;

        bool ok = buildGfxPipe(shadowRenderPass_, shadowPipeLayout_, vs, fs, {vtxBind0}, vtxAttrs,
                               true, true, VK_COMPARE_OP_LESS_OR_EQUAL, false, VK_CULL_MODE_NONE, false, true, 0, 0, shadowStaticPipe_)
               && buildGfxPipe(shadowRenderPass_, shadowPipeLayout_, vi, fs, {vtxBind0, instBind1}, instAttrs,
                               true, true, VK_COMPARE_OP_LESS_OR_EQUAL, false, VK_CULL_MODE_NONE, false, true, 0, 0, shadowInstPipe_);
        vkDestroyShaderModule(dev, vs, nullptr);
        vkDestroyShaderModule(dev, vi, nullptr);
        vkDestroyShaderModule(dev, fs, nullptr);
        if (!ok) return false;
    }

    // 2. Scene PBR / Sky / Glass / Skid Pipelines
    {
        VkDescriptorSetLayout dsls[2] = {sceneSetLayout_, materialSetLayout_};
        VkPushConstantRange pcr{VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(ObjectPushConstant)};
        VkPipelineLayoutCreateInfo lci{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
        lci.setLayoutCount = 2; lci.pSetLayouts = dsls;
        lci.pushConstantRangeCount = 1; lci.pPushConstantRanges = &pcr;
        if (vkCreatePipelineLayout(dev, &lci, nullptr, &pbrPipeLayout_) != VK_SUCCESS) return false;

        VkShaderModule skyVS = vk_.loadShaderModule("shaders/sky.vert.spv");
        VkShaderModule skyFS = vk_.loadShaderModule("shaders/sky.frag.spv");
        VkShaderModule pbrVS = vk_.loadShaderModule("shaders/pbr.vert.spv");
        VkShaderModule pbrIVS = vk_.loadShaderModule("shaders/pbr_inst.vert.spv");
        VkShaderModule skidVS = vk_.loadShaderModule("shaders/skid.vert.spv");
        VkShaderModule skidFS = vk_.loadShaderModule("shaders/skid.frag.spv");
        if (!skyVS || !skyFS || !pbrVS || !pbrIVS || !skidVS || !skidFS) return false;

        VkVertexInputBindingDescription skidBind{0, sizeof(SkidVertex), VK_VERTEX_INPUT_RATE_VERTEX};
        std::vector<VkVertexInputAttributeDescription> skidAttrs = {
            {0, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(SkidVertex, px)},
            {1, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(SkidVertex, nx)},
            {2, 0, VK_FORMAT_R32G32_SFLOAT,    offsetof(SkidVertex, u)},
            {3, 0, VK_FORMAT_R32_SFLOAT,       offsetof(SkidVertex, intensity)},
            {4, 0, VK_FORMAT_R32_SFLOAT,       offsetof(SkidVertex, surfaceKind)},
        };

        bool ok = true;
        if (!vk_.rtEnabled()) {
            // Raster Fallback pipelines (ZERO RT shaders loaded!)
            VkShaderModule pbrFS = vk_.loadShaderModule("shaders/pbr.frag.spv");
            if (!pbrFS) return false;
            ok =
                buildGfxPipe(hdrRenderPass_, pbrPipeLayout_, skyVS, skyFS, {}, {},
                             false, false, VK_COMPARE_OP_ALWAYS, false, VK_CULL_MODE_NONE, false, false, 1, 0, skyPipe_) &&
                buildGfxPipe(hdrRenderPass_, pbrPipeLayout_, pbrVS, pbrFS, {vtxBind0}, vtxAttrs,
                             true, true, VK_COMPARE_OP_GREATER_OR_EQUAL, false, VK_CULL_MODE_NONE, true, false, 1, 0, pbrStaticPipe_) &&
                buildGfxPipe(hdrRenderPass_, pbrPipeLayout_, pbrIVS, pbrFS, {vtxBind0, instBind1}, instAttrs,
                             true, true, VK_COMPARE_OP_GREATER_OR_EQUAL, false, VK_CULL_MODE_NONE, true, false, 1, 0, pbrInstPipe_) &&
                buildGfxPipe(hdrRenderPass_, pbrPipeLayout_, pbrVS, pbrFS, {vtxBind0}, vtxAttrs,
                             true, false, VK_COMPARE_OP_GREATER_OR_EQUAL, true, VK_CULL_MODE_NONE, true, false, 1, 0, pbrGlassPipe_) &&
                buildGfxPipe(hdrRenderPass_, pbrPipeLayout_, pbrVS, pbrFS, {vtxBind0}, vtxAttrs,
                             true, false, VK_COMPARE_OP_GREATER_OR_EQUAL, true, VK_CULL_MODE_NONE, true, false, 1, 0, contactShadowPipe_) &&
                buildGfxPipe(hdrRenderPass_, pbrPipeLayout_, skidVS, skidFS, {skidBind}, skidAttrs,
                             true, false, VK_COMPARE_OP_GREATER_OR_EQUAL, true, VK_CULL_MODE_NONE, false, false, 1, 0, skidPipe_);
            vkDestroyShaderModule(dev, pbrFS, nullptr);
        } else {
            // Hardware RT MRT pipelines (loads pbr_rt.frag.spv ONLY when vk_.rtEnabled()!)
            VkShaderModule pbrRtFS = vk_.loadShaderModule("shaders/pbr_rt.frag.spv");
            if (!pbrRtFS) return false;
            ok =
                buildGfxPipe(hdrRtRenderPass_, pbrPipeLayout_, skyVS, skyFS, {}, {},
                             false, false, VK_COMPARE_OP_ALWAYS, false, VK_CULL_MODE_NONE, false, false, 3, 0, skyRtPipe_) &&
                buildGfxPipe(hdrRtRenderPass_, pbrPipeLayout_, pbrVS, pbrRtFS, {vtxBind0}, vtxAttrs,
                             true, true, VK_COMPARE_OP_GREATER_OR_EQUAL, false, VK_CULL_MODE_NONE, true, false, 3, RGBA_MASK, pbrRtStaticPipe_) &&
                buildGfxPipe(hdrRtRenderPass_, pbrPipeLayout_, pbrIVS, pbrRtFS, {vtxBind0, instBind1}, instAttrs,
                             true, true, VK_COMPARE_OP_GREATER_OR_EQUAL, false, VK_CULL_MODE_NONE, true, false, 3, RGBA_MASK, pbrRtInstPipe_) &&
                // Glass writes outer depth + G-buffer normal/refl while alpha-blending over interior cabin!
                buildGfxPipe(hdrRtRenderPass_, pbrPipeLayout_, pbrVS, pbrRtFS, {vtxBind0}, vtxAttrs,
                             true, true, VK_COMPARE_OP_GREATER_OR_EQUAL, true, VK_CULL_MODE_NONE, true, false, 3, RGBA_MASK, pbrRtGlassPipe_) &&
                // Contact shadow & skids preserve underlying wet-road G-buffer (mrtMaskOther = 0)
                buildGfxPipe(hdrRtRenderPass_, pbrPipeLayout_, pbrVS, pbrRtFS, {vtxBind0}, vtxAttrs,
                             true, false, VK_COMPARE_OP_GREATER_OR_EQUAL, true, VK_CULL_MODE_NONE, true, false, 3, 0, contactShadowRtPipe_) &&
                buildGfxPipe(hdrRtRenderPass_, pbrPipeLayout_, skidVS, skidFS, {skidBind}, skidAttrs,
                             true, false, VK_COMPARE_OP_GREATER_OR_EQUAL, true, VK_CULL_MODE_NONE, false, false, 3, 0, skidRtPipe_);
            vkDestroyShaderModule(dev, pbrRtFS, nullptr);
        }

        vkDestroyShaderModule(dev, skyVS, nullptr); vkDestroyShaderModule(dev, skyFS, nullptr);
        vkDestroyShaderModule(dev, pbrVS, nullptr); vkDestroyShaderModule(dev, pbrIVS, nullptr);
        vkDestroyShaderModule(dev, skidVS, nullptr); vkDestroyShaderModule(dev, skidFS, nullptr);
        if (!ok) return false;
    }

    // 3. Depth-Tested Particles Pipeline
    {
        VkDescriptorSetLayout dsls[2] = {sceneSetLayout_, particleSetLayout_};
        VkPipelineLayoutCreateInfo lci{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
        lci.setLayoutCount = 2; lci.pSetLayouts = dsls;
        if (vkCreatePipelineLayout(dev, &lci, nullptr, &particlePipeLayout_) != VK_SUCCESS) return false;

        VkShaderModule vs = vk_.loadShaderModule("shaders/particle.vert.spv");
        VkShaderModule fs = vk_.loadShaderModule("shaders/particle.frag.spv");
        if (!vs || !fs) return false;

        VkVertexInputBindingDescription pBind{0, sizeof(ParticleVertex), VK_VERTEX_INPUT_RATE_VERTEX};
        std::vector<VkVertexInputAttributeDescription> pAttrs = {
            {0, 0, VK_FORMAT_R32G32B32_SFLOAT,    offsetof(ParticleVertex, px)},
            {1, 0, VK_FORMAT_R32G32_SFLOAT,       offsetof(ParticleVertex, u)},
            {2, 0, VK_FORMAT_R32G32B32A32_SFLOAT, offsetof(ParticleVertex, r)},
            {3, 0, VK_FORMAT_R32_SFLOAT,          offsetof(ParticleVertex, emissive)},
        };
        bool ok = true;
        if (vk_.rtEnabled()) {
            ok = buildGfxPipe(particleOverlayRenderPass_, particlePipeLayout_, vs, fs, {pBind}, pAttrs,
                              true, false, VK_COMPARE_OP_GREATER_OR_EQUAL, true, VK_CULL_MODE_NONE, false, false, 1, 0, particleOverlayPipe_);
        } else {
            ok = buildGfxPipe(hdrRenderPass_, particlePipeLayout_, vs, fs, {pBind}, pAttrs,
                              true, false, VK_COMPARE_OP_GREATER_OR_EQUAL, true, VK_CULL_MODE_NONE, false, false, 1, 0, particlePipe_);
        }
        vkDestroyShaderModule(dev, vs, nullptr);
        vkDestroyShaderModule(dev, fs, nullptr);
        if (!ok) return false;
    }

    // 4. Compute Pipelines
    auto buildComp = [&](VkDescriptorSetLayout dsl, uint32_t pcSize, const char* spv,
                         VkPipelineLayout& outLayout, VkPipeline& outPipe) -> bool {
        VkPushConstantRange pcr{VK_SHADER_STAGE_COMPUTE_BIT, 0, pcSize};
        VkPipelineLayoutCreateInfo lci{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
        lci.setLayoutCount = 1; lci.pSetLayouts = &dsl;
        lci.pushConstantRangeCount = pcSize ? 1u : 0u;
        lci.pPushConstantRanges = pcSize ? &pcr : nullptr;
        if (outLayout == VK_NULL_HANDLE) {
            if (vkCreatePipelineLayout(dev, &lci, nullptr, &outLayout) != VK_SUCCESS) return false;
        }
        VkShaderModule cs = vk_.loadShaderModule(spv);
        if (!cs) return false;
        VkComputePipelineCreateInfo ci{VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
        ci.stage = stage(VK_SHADER_STAGE_COMPUTE_BIT, cs);
        ci.layout = outLayout;
        bool ok = vkCreateComputePipelines(dev, VK_NULL_HANDLE, 1, &ci, nullptr, &outPipe) == VK_SUCCESS;
        vkDestroyShaderModule(dev, cs, nullptr);
        return ok;
    };

    if (!vk_.rtEnabled()) {
        if (!buildComp(prefilterSetLayout_, 12, "shaders/cubemap_prefilter.comp.spv", prefilterPipeLayout_, prefilterPipe_)) return false;
    }
    if (!buildComp(adaptSetLayout_, 32, "shaders/auto_exposure.comp.spv", adaptPipeLayout_, adaptPipe_)) return false;
    if (!buildComp(bloomSetLayout_, 16, "shaders/bloom_down.comp.spv", bloomPipeLayout_, bloomDownPipe_)) return false;
    if (!buildComp(bloomSetLayout_, 16, "shaders/bloom_up.comp.spv", bloomPipeLayout_, bloomUpPipe_)) return false;

    // 5. Tonemap + Lens Flare + FXAA Pipeline
    {
        VkPushConstantRange pcr{VK_SHADER_STAGE_FRAGMENT_BIT, 0, 48};
        VkPipelineLayoutCreateInfo lci{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
        lci.setLayoutCount = 1; lci.pSetLayouts = &postSetLayout_;
        lci.pushConstantRangeCount = 1; lci.pPushConstantRanges = &pcr;
        if (vkCreatePipelineLayout(dev, &lci, nullptr, &postPipeLayout_) != VK_SUCCESS) return false;

        VkShaderModule vs = vk_.loadShaderModule("shaders/tonemap_fxaa.vert.spv");
        VkShaderModule fs = vk_.loadShaderModule("shaders/tonemap_fxaa.frag.spv");
        if (!vs || !fs) return false;
        bool ok = buildGfxPipe(finalRenderPass_, postPipeLayout_, vs, fs, {}, {},
                               false, false, VK_COMPARE_OP_ALWAYS, false, VK_CULL_MODE_NONE, false, false, 1, 0, postPipe_);
        vkDestroyShaderModule(dev, vs, nullptr);
        vkDestroyShaderModule(dev, fs, nullptr);
        if (!ok) return false;
    }

    // 6. Post-Tonemap Crisp HUD + SDF Text Pipeline
    {
        VkPushConstantRange pcr{VK_SHADER_STAGE_VERTEX_BIT, 0, 8};
        VkPipelineLayoutCreateInfo lci{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
        lci.setLayoutCount = 1; lci.pSetLayouts = &hudSetLayout_;
        lci.pushConstantRangeCount = 1; lci.pPushConstantRanges = &pcr;
        if (vkCreatePipelineLayout(dev, &lci, nullptr, &hudPipeLayout_) != VK_SUCCESS) return false;

        VkShaderModule vs = vk_.loadShaderModule("shaders/hud.vert.spv");
        VkShaderModule fs = vk_.loadShaderModule("shaders/hud.frag.spv");
        if (!vs || !fs) return false;

        VkVertexInputBindingDescription hBind{0, sizeof(HudVertex), VK_VERTEX_INPUT_RATE_VERTEX};
        std::vector<VkVertexInputAttributeDescription> hAttrs = {
            {0, 0, VK_FORMAT_R32G32_SFLOAT,       offsetof(HudVertex, x)},
            {1, 0, VK_FORMAT_R32G32_SFLOAT,       offsetof(HudVertex, u)},
            {2, 0, VK_FORMAT_R32G32B32A32_SFLOAT, offsetof(HudVertex, r)},
            {3, 0, VK_FORMAT_R32_SFLOAT,          offsetof(HudVertex, mode)},
        };
        bool ok = buildGfxPipe(finalRenderPass_, hudPipeLayout_, vs, fs, {hBind}, hAttrs,
                               false, false, VK_COMPARE_OP_ALWAYS, true, VK_CULL_MODE_NONE, false, false, 1, 0, hudPipe_);
        vkDestroyShaderModule(dev, vs, nullptr);
        vkDestroyShaderModule(dev, fs, nullptr);
        if (!ok) return false;
    }

    return true;
}

VkDescriptorSet Renderer::materialDescSet(MaterialId matId) const {
    int g = materialToTexGroup(matId);
    return materials_[static_cast<size_t>(g)].descSet;
}

void Renderer::fillMaterialPushConstant(MaterialId matId, const Mat4& model,
                                        const VehicleRenderPose& carPose,
                                        const CarPaintPalette* palette,
                                        ObjectPushConstant& pc) const {
    pc.model = model;
    pc.baseColor = {1.0f, 1.0f, 1.0f, 1.0f};
    pc.matParams = {static_cast<float>(matId), 1.0f, 1.0f, 0.0f};
    pc.emissive  = {0.0f, 0.0f, 0.0f, 0.0f};

    switch (matId) {
        case MaterialId::PineFoliage:
            pc.matParams = {static_cast<float>(matId), 0.92f, 0.0f, 0.0f};
            pc.emissive.w = 1.0f;
            break;
        case MaterialId::CarPaint: {
            Vec3 col = palette ? palette->baseColorLinear : Vec3(0.44f, 0.015f, 0.018f);
            float rough = palette ? palette->roughness : 0.14f;
            float metal = palette ? palette->metallic : 0.62f;
            float cc    = palette ? palette->clearcoat : 1.0f;
            pc.baseColor = {col.x, col.y, col.z, 1.0f};
            pc.matParams = {static_cast<float>(matId), rough, metal, cc};
            break;
        }
        case MaterialId::CarGlass:
            pc.baseColor = {0.04f, 0.06f, 0.08f, 0.44f};
            pc.matParams = {static_cast<float>(matId), 0.035f, 0.0f, 1.0f};
            break;
        case MaterialId::CarInterior:
            pc.baseColor = {0.085f, 0.09f, 0.10f, 1.0f};
            pc.matParams = {static_cast<float>(matId), 0.85f, 0.0f, 0.0f};
            break;
        case MaterialId::CarPlastic:
            pc.baseColor = {0.06f, 0.064f, 0.072f, 1.0f};
            pc.matParams = {static_cast<float>(matId), 0.55f, 0.08f, 0.0f};
            break;
        case MaterialId::CarAluminum: {
            Vec3 rim = palette ? palette->rimColorLinear : Vec3(0.80f, 0.82f, 0.85f);
            pc.baseColor = {rim.x, rim.y, rim.z, 1.0f};
            pc.matParams = {static_cast<float>(matId), 0.22f, 0.94f, 0.0f};
            break;
        }
        case MaterialId::CarTire:
            pc.baseColor = {1.0f, 1.0f, 1.0f, 1.0f};
            pc.matParams = {static_cast<float>(matId), 0.95f, 0.0f, 0.0f};
            break;
        case MaterialId::CarBrakeDisc:
            pc.baseColor = {0.95f, 0.95f, 0.95f, 1.0f};
            pc.matParams = {static_cast<float>(matId), 0.34f, 0.92f, 0.0f};
            break;
        case MaterialId::CarCaliper: {
            Vec3 cal = palette ? palette->caliperColorLinear : Vec3(0.85f, 0.58f, 0.06f);
            pc.baseColor = {cal.x, cal.y, cal.z, 1.0f};
            pc.matParams = {static_cast<float>(matId), 0.28f, 0.35f, 0.65f};
            break;
        }
        case MaterialId::CarHeadlight:
            pc.baseColor = {0.95f, 0.97f, 1.0f, 1.0f};
            pc.matParams = {static_cast<float>(matId), 0.12f, 0.1f, 0.5f};
            pc.emissive  = {5.2f, 5.0f, 4.6f, 0.0f};
            break;
        case MaterialId::CarTaillight: {
            float brkBoost = carPose.brakeLightsOn ? 7.8f : 2.1f;
            pc.baseColor = {0.85f, 0.04f, 0.03f, 1.0f};
            pc.matParams = {static_cast<float>(matId), 0.14f, 0.0f, 0.8f};
            pc.emissive  = {brkBoost, brkBoost * 0.05f, brkBoost * 0.03f, 0.0f};
            break;
        }
        case MaterialId::CarReverseLight: {
            float revBoost = carPose.reverseLightsOn ? 6.5f : 0.08f;
            pc.baseColor = {0.92f, 0.94f, 0.98f, 1.0f};
            pc.matParams = {static_cast<float>(matId), 0.18f, 0.0f, 0.5f};
            pc.emissive  = {revBoost, revBoost * 0.98f, revBoost * 0.92f, 0.0f};
            break;
        }
        case MaterialId::StartArchLight:
            pc.baseColor = {1.0f, 0.94f, 0.82f, 1.0f};
            pc.matParams = {static_cast<float>(matId), 0.2f, 0.0f, 0.0f};
            pc.emissive  = {3.6f, 3.2f, 2.5f, 0.0f};
            break;
        case MaterialId::VillaWall:
            pc.baseColor = {0.95f, 0.91f, 0.84f, 1.0f};
            pc.matParams = {static_cast<float>(matId), 0.92f, 0.0f, 0.0f};
            break;
        case MaterialId::VillaRoof:
            pc.baseColor = {0.72f, 0.30f, 0.17f, 1.0f};
            pc.matParams = {static_cast<float>(matId), 0.88f, 0.0f, 0.0f};
            break;
        default:
            break;
    }
}

void Renderer::computeCascades(const GameCamera& cam, const Vec3& sunDir, Mat4 outLightVP[3], Vec4& outSplits) const {
    const float splits[3] = {28.0f, 105.0f, 320.0f};
    const float radii[3]  = {24.0f, 82.0f, 235.0f};
    outSplits = {splits[0], splits[1], splits[2], static_cast<float>(shadowSize_)};

    Vec3 camFwd = normalizeSafe(cam.target() - cam.position(), {0, 0, 1});
    Vec3 lightUp = std::fabs(sunDir.y) > 0.95f ? Vec3(0, 0, 1) : Vec3(0, 1, 0);

    for (int c = 0; c < 3; ++c) {
        float centerDist = (c == 0) ? 10.0f : ((c == 1) ? 48.0f : 155.0f);
        Vec3 center = cam.position() + camFwd * centerDist;
        float r = radii[c];

        Mat4 lightView = Mat4::lookAt(center + sunDir * 240.0f, center, lightUp);
        Vec3 centerLS = lightView.transformPoint(center);
        float texelWorld = (2.0f * r) / static_cast<float>(shadowSize_);
        centerLS.x = std::floor(centerLS.x / texelWorld) * texelWorld;
        centerLS.y = std::floor(centerLS.y / texelWorld) * texelWorld;

        Mat4 invLightView = lightView.inverse();
        Vec3 snappedCenter = invLightView.transformPoint(centerLS);
        lightView = Mat4::lookAt(snappedCenter + sunDir * 240.0f, snappedCenter, lightUp);
        Mat4 lightProj = Mat4::orthoVulkan(-r, r, -r, r, 10.0f, 520.0f);
        outLightVP[c] = lightProj * lightView;
    }
}

bool Renderer::findActiveWetZone(const Track& track, const GameCamera& cam, Vec3& outOrigin, Vec3& outNormal) const {
    if (!settings_.enableWetReflections || track.wetZones().empty()) return false;
    Vec3 camFwd = normalizeSafe(cam.target() - cam.position(), {0, 0, 1});
    float bestScore = 1e9f;
    bool found = false;
    for (const auto& wz : track.wetZones()) {
        Vec3 c = wz.bounds.center();
        Vec3 toC = c - cam.position();
        float d = length(toC);
        if (d > 195.0f) continue;
        float align = (d > 1.0f) ? dot(toC / d, camFwd) : 1.0f;
        float score = d - align * 35.0f;
        if (score < bestScore) {
            bestScore = score;
            outOrigin = wz.planeOrigin;
            outNormal = wz.planeNormal;
            found = true;
        }
    }
    return found;
}

void Renderer::readFrameTimestamps(uint32_t frameIdx) {
    if (!timestampPool_ || !timestampValid_[frameIdx]) return;
    uint64_t ts[6]{};
    VkResult res = vkGetQueryPoolResults(vk_.device(), timestampPool_, frameIdx * 6, 6,
                                         sizeof(ts), ts, sizeof(uint64_t), VK_QUERY_RESULT_64_BIT);
    if (res != VK_SUCCESS) return;
    double nsPerTick = static_cast<double>(vk_.timestampPeriodNs());
    if (ts[5] > ts[0]) {
        float totMs = static_cast<float>(static_cast<double>(ts[5] - ts[0]) * nsPerTick * 1e-6);
        lastTotalGpuMs_ = (lastTotalGpuMs_ <= 0.001f) ? totMs : lerpf(lastTotalGpuMs_, totMs, 0.18f);
    }
    if (vk_.rtEnabled()) {
        if (ts[2] > ts[1]) {
            float asMs = static_cast<float>(static_cast<double>(ts[2] - ts[1]) * nsPerTick * 1e-6);
            lastAsGpuMs_ = (lastAsGpuMs_ <= 0.001f) ? asMs : lerpf(lastAsGpuMs_, asMs, 0.18f);
        }
        if (ts[4] > ts[3]) {
            float rtMs = static_cast<float>(static_cast<double>(ts[4] - ts[3]) * nsPerTick * 1e-6);
            lastRtGpuMs_ = (lastRtGpuMs_ <= 0.001f) ? rtMs : lerpf(lastRtGpuMs_, rtMs, 0.18f);
        }
        rtRefl_.setMeasuredGpuTimes(lastAsGpuMs_, lastRtGpuMs_);
    }
}

void Renderer::recordShadowPass(VkCommandBuffer cmd, const Mat4 lightVP[3],
                                int activeCarCount, const std::array<VehicleRenderPose, MAX_CARS>& carPoses) {
    struct ShadowPC { Mat4 lightVP; Mat4 model; } spc;

    VkViewport vp{0, 0, static_cast<float>(shadowSize_), static_cast<float>(shadowSize_), 0.0f, 1.0f};
    VkRect2D sc{{0, 0}, {shadowSize_, shadowSize_}};
    VkClearValue clearD{};
    clearD.depthStencil = {1.0f, 0};

    int nCars = std::clamp(activeCarCount, 1, MAX_CARS);

    for (uint32_t c = 0; c < 3; ++c) {
        VkRenderPassBeginInfo rbi{VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO};
        rbi.renderPass = shadowRenderPass_;
        rbi.framebuffer = shadowFBs_[c];
        rbi.renderArea = {{0, 0}, {shadowSize_, shadowSize_}};
        rbi.clearValueCount = 1;
        rbi.pClearValues = &clearD;
        vkCmdBeginRenderPass(cmd, &rbi, VK_SUBPASS_CONTENTS_INLINE);
        vkCmdSetViewport(cmd, 0, 1, &vp);
        vkCmdSetScissor(cmd, 0, 1, &sc);

        spc.lightVP = lightVP[c];
        spc.model = Mat4::identity();

        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, shadowStaticPipe_);
        VkDescriptorSet lastDS = VK_NULL_HANDLE;
        VkDeviceSize zeroOff = 0;

        for (const auto& m : worldStaticMeshes_) {
            if (m.material == MaterialId::Asphalt || m.material == MaterialId::Curb) continue;
            VkDescriptorSet ds = materialDescSet(m.material);
            if (ds != lastDS) {
                vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, shadowPipeLayout_, 0, 1, &ds, 0, nullptr);
                lastDS = ds;
            }
            vkCmdPushConstants(cmd, shadowPipeLayout_, VK_SHADER_STAGE_VERTEX_BIT, 0, sizeof(ShadowPC), &spc);
            vkCmdBindVertexBuffers(cmd, 0, 1, &m.vertexBuffer.buffer, &zeroOff);
            vkCmdBindIndexBuffer(cmd, m.indexBuffer.buffer, 0, VK_INDEX_TYPE_UINT32);
            vkCmdDrawIndexed(cmd, m.indexCount, 1, 0, 0, 0);
        }

        // All active race cars cast shadows in cascades 0 & 1!
        if (c < 2) {
            VkDescriptorSet ds = materialDescSet(MaterialId::CarPaint);
            vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, shadowPipeLayout_, 0, 1, &ds, 0, nullptr);
            for (int ci = 0; ci < nCars; ++ci) {
                const auto& pose = carPoses[static_cast<size_t>(ci)];
                const auto& cg = carGpu_[static_cast<size_t>(ci)];
                spc.model = Mat4::fromTRS(pose.position, pose.orientation);
                vkCmdPushConstants(cmd, shadowPipeLayout_, VK_SHADER_STAGE_VERTEX_BIT, 0, sizeof(ShadowPC), &spc);
                for (const auto& m : cg.chassisOpaque) {
                    vkCmdBindVertexBuffers(cmd, 0, 1, &m.vertexBuffer.buffer, &zeroOff);
                    vkCmdBindIndexBuffer(cmd, m.indexBuffer.buffer, 0, VK_INDEX_TYPE_UINT32);
                    vkCmdDrawIndexed(cmd, m.indexCount, 1, 0, 0, 0);
                }
                if (!cg.wheelRotating.empty()) {
                    for (int w = 0; w < 4; ++w) {
                        bool isRight = (w == 1 || w == 3);
                        Quat flipQ = isRight ? Quat::fromAxisAngle({0, 1, 0}, PI) : Quat::identity();
                        Quat steerQ = Quat::fromAxisAngle({0, 1, 0}, -pose.wheelSteerAngle[static_cast<size_t>(w)]);
                        Quat spinQ  = Quat::fromAxisAngle({1, 0, 0}, isRight ? -pose.wheelSpinAngle[static_cast<size_t>(w)] : pose.wheelSpinAngle[static_cast<size_t>(w)]);
                        spc.model = Mat4::fromTRS(pose.wheelWorldPos[static_cast<size_t>(w)], pose.orientation * steerQ * flipQ * spinQ);
                        vkCmdPushConstants(cmd, shadowPipeLayout_, VK_SHADER_STAGE_VERTEX_BIT, 0, sizeof(ShadowPC), &spc);
                        vkCmdBindVertexBuffers(cmd, 0, 1, &cg.wheelRotating[0].vertexBuffer.buffer, &zeroOff);
                        vkCmdBindIndexBuffer(cmd, cg.wheelRotating[0].indexBuffer.buffer, 0, VK_INDEX_TYPE_UINT32);
                        vkCmdDrawIndexed(cmd, cg.wheelRotating[0].indexCount, 1, 0, 0, 0);
                    }
                }
            }
        }

        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, shadowInstPipe_);
        spc.model = Mat4::identity();
        vkCmdPushConstants(cmd, shadowPipeLayout_, VK_SHADER_STAGE_VERTEX_BIT, 0, sizeof(ShadowPC), &spc);
        for (const auto& b : worldInstancedBatches_) {
            VkDescriptorSet ds = materialDescSet(b.mesh.material);
            vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, shadowPipeLayout_, 0, 1, &ds, 0, nullptr);
            VkBuffer vbs[2] = {b.mesh.vertexBuffer.buffer, b.instanceBuffer.buffer};
            VkDeviceSize offs[2] = {0, 0};
            vkCmdBindVertexBuffers(cmd, 0, 2, vbs, offs);
            vkCmdBindIndexBuffer(cmd, b.mesh.indexBuffer.buffer, 0, VK_INDEX_TYPE_UINT32);
            vkCmdDrawIndexed(cmd, b.mesh.indexCount, b.instanceCount, 0, 0, 0);
        }

        vkCmdEndRenderPass(cmd);
    }
}

void Renderer::recordSceneGeometry(VkCommandBuffer cmd, VkDescriptorSet sceneDesc, const Frustum& frustum,
                                   bool useRtPipelines, int activeCarCount, int excludeCarIndex,
                                   bool includeSkids, bool includeParticles,
                                   const std::array<VehicleRenderPose, MAX_CARS>& carPoses,
                                   uint32_t activeSkidQuads, uint32_t activeParticleVerts) {
    VkDeviceSize zeroOff = 0;

    VkPipeline skyP   = useRtPipelines ? skyRtPipe_           : skyPipe_;
    VkPipeline statP  = useRtPipelines ? pbrRtStaticPipe_     : pbrStaticPipe_;
    VkPipeline instP  = useRtPipelines ? pbrRtInstPipe_       : pbrInstPipe_;
    VkPipeline glassP = useRtPipelines ? pbrRtGlassPipe_      : pbrGlassPipe_;
    VkPipeline csP    = useRtPipelines ? contactShadowRtPipe_ : contactShadowPipe_;
    VkPipeline skidP  = useRtPipelines ? skidRtPipe_          : skidPipe_;

    // 1. Sky Dome
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, skyP);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pbrPipeLayout_, 0, 1, &sceneDesc, 0, nullptr);
    vkCmdDraw(cmd, 3, 1, 0, 0);

    // 2. Static Opaque World Geometry
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, statP);
    VkDescriptorSet lastMatDS = VK_NULL_HANDLE;
    ObjectPushConstant pc{};
    const VehicleRenderPose& refPose = carPoses[0];

    auto drawMesh = [&](const GpuMesh& m, const Mat4& model, bool checkFrustum,
                        const VehicleRenderPose& pose, const CarPaintPalette* pal) {
        if (m.indexCount == 0) return;
        if (checkFrustum && !frustum.intersects(m.bounds)) return;
        VkDescriptorSet mds = materialDescSet(m.material);
        if (mds != lastMatDS) {
            vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pbrPipeLayout_, 1, 1, &mds, 0, nullptr);
            lastMatDS = mds;
        }
        fillMaterialPushConstant(m.material, model, pose, pal, pc);
        vkCmdPushConstants(cmd, pbrPipeLayout_, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(pc), &pc);
        vkCmdBindVertexBuffers(cmd, 0, 1, &m.vertexBuffer.buffer, &zeroOff);
        vkCmdBindIndexBuffer(cmd, m.indexBuffer.buffer, 0, VK_INDEX_TYPE_UINT32);
        vkCmdDrawIndexed(cmd, m.indexCount, 1, 0, 0, 0);
    };

    Mat4 id = Mat4::identity();
    drawMesh(distantMountainsMesh_, id, false, refPose, nullptr);
    drawMesh(seaMesh_, id, false, refPose, nullptr);

    for (const auto& m : worldStaticMeshes_) {
        drawMesh(m, id, true, refPose, nullptr);
    }

    // 3. Instanced Mediterranean Vegetation & Boulders
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, instP);
    lastMatDS = VK_NULL_HANDLE;
    for (const auto& b : worldInstancedBatches_) {
        if (!frustum.intersects(b.totalBounds)) continue;
        VkDescriptorSet mds = materialDescSet(b.mesh.material);
        if (mds != lastMatDS) {
            vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pbrPipeLayout_, 1, 1, &mds, 0, nullptr);
            lastMatDS = mds;
        }
        fillMaterialPushConstant(b.mesh.material, id, refPose, nullptr, pc);
        vkCmdPushConstants(cmd, pbrPipeLayout_, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(pc), &pc);
        VkBuffer vbs[2] = {b.mesh.vertexBuffer.buffer, b.instanceBuffer.buffer};
        VkDeviceSize offs[2] = {0, 0};
        vkCmdBindVertexBuffers(cmd, 0, 2, vbs, offs);
        vkCmdBindIndexBuffer(cmd, b.mesh.indexBuffer.buffer, 0, VK_INDEX_TYPE_UINT32);
        vkCmdDrawIndexed(cmd, b.mesh.indexCount, b.instanceCount, 0, 0, 0);
    }

    // 4. World-Space Tire Skidmarks & Wet Exit Tracks
    if (includeSkids && activeSkidQuads > 0) {
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, skidP);
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pbrPipeLayout_, 0, 1, &sceneDesc, 0, nullptr);
        vkCmdBindVertexBuffers(cmd, 0, 1, &skidVB_.buffer, &zeroOff);
        vkCmdDraw(cmd, activeSkidQuads * 6, 1, 0, 0);
    }

    // 5. All Active Race Cars (Opaque bodies + steering wheels + 4 spinning/steering wheels + calipers)
    int nCars = std::clamp(activeCarCount, 1, MAX_CARS);
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, statP);
    lastMatDS = VK_NULL_HANDLE;
    for (int ci = 0; ci < nCars; ++ci) {
        if (ci == excludeCarIndex) continue;
        const auto& pose = carPoses[static_cast<size_t>(ci)];
        const auto& cg = carGpu_[static_cast<size_t>(ci)];
        Mat4 carModel = Mat4::fromTRS(pose.position, pose.orientation);

        for (const auto& m : cg.chassisOpaque) {
            drawMesh(m, carModel, false, pose, &cg.palette);
        }

        Quat swTilt = Quat::fromAxisAngle({1, 0, 0}, -0.35f);
        Quat swSpin = Quat::fromAxisAngle({0, 0, 1}, pose.steeringWheelAngle);
        Mat4 swModel = carModel * Mat4::fromTRS(cg.steeringWheelLocalPos, swTilt * swSpin);
        for (const auto& m : cg.steeringWheel) {
            drawMesh(m, swModel, false, pose, &cg.palette);
        }

        for (int w = 0; w < 4; ++w) {
            bool isRight = (w == 1 || w == 3);
            Quat flipQ  = isRight ? Quat::fromAxisAngle({0, 1, 0}, PI) : Quat::identity();
            Quat steerQ = Quat::fromAxisAngle({0, 1, 0}, -pose.wheelSteerAngle[static_cast<size_t>(w)]);
            Quat spinQ  = Quat::fromAxisAngle({1, 0, 0}, isRight ? -pose.wheelSpinAngle[static_cast<size_t>(w)] : pose.wheelSpinAngle[static_cast<size_t>(w)]);

            Mat4 rotWheelM = Mat4::fromTRS(pose.wheelWorldPos[static_cast<size_t>(w)], pose.orientation * steerQ * flipQ * spinQ);
            for (const auto& m : cg.wheelRotating) {
                drawMesh(m, rotWheelM, false, pose, &cg.palette);
            }
            Mat4 calM = Mat4::fromTRS(pose.wheelWorldPos[static_cast<size_t>(w)], pose.orientation * steerQ * flipQ);
            for (const auto& m : cg.wheelCaliper) {
                drawMesh(m, calM, false, pose, &cg.palette);
            }
        }
    }

    // 5b. Undercarriage Contact Shadows for all visible cars
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, csP);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pbrPipeLayout_, 0, 1, &sceneDesc, 0, nullptr);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pbrPipeLayout_, 1, 1, &contactShadowMatDescSet_, 0, nullptr);
    for (int ci = 0; ci < nCars; ++ci) {
        if (ci == excludeCarIndex) continue;
        const auto& pose = carPoses[static_cast<size_t>(ci)];
        const auto& cg = carGpu_[static_cast<size_t>(ci)];
        Vec3 avgWheelPt = (pose.wheelWorldPos[0] + pose.wheelWorldPos[1] + pose.wheelWorldPos[2] + pose.wheelWorldPos[3]) * 0.25f;
        Vec3 csPos = avgWheelPt - pose.orientation.up() * 0.315f;
        pc.model = Mat4::fromTRS(csPos, pose.orientation);
        pc.baseColor = {1.0f, 1.0f, 1.0f, 0.90f};
        pc.matParams = {0, 1, 0, 0};
        pc.emissive  = {0, 0, 0, 2.0f};
        vkCmdPushConstants(cmd, pbrPipeLayout_, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(pc), &pc);
        vkCmdBindVertexBuffers(cmd, 0, 1, &cg.contactShadow.vertexBuffer.buffer, &zeroOff);
        vkCmdBindIndexBuffer(cmd, cg.contactShadow.indexBuffer.buffer, 0, VK_INDEX_TYPE_UINT32);
        vkCmdDrawIndexed(cmd, cg.contactShadow.indexCount, 1, 0, 0, 0);
    }

    // 5c. Tinted Automotive Glass for all visible cars (after interior opaque geometry!)
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, glassP);
    lastMatDS = VK_NULL_HANDLE;
    for (int ci = 0; ci < nCars; ++ci) {
        if (ci == excludeCarIndex) continue;
        const auto& pose = carPoses[static_cast<size_t>(ci)];
        const auto& cg = carGpu_[static_cast<size_t>(ci)];
        Mat4 carModel = Mat4::fromTRS(pose.position, pose.orientation);
        for (const auto& m : cg.chassisTransparent) {
            drawMesh(m, carModel, false, pose, &cg.palette);
        }
    }

    // 6. Depth-Tested Particles (in Raster path drawn here; in RT path drawn in particleOverlayRenderPass_ AFTER RT composite!)
    if (includeParticles && activeParticleVerts > 0 && particlePipe_ != VK_NULL_HANDLE) {
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, particlePipe_);
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, particlePipeLayout_, 0, 1, &sceneDesc, 0, nullptr);
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, particlePipeLayout_, 1, 1, &particleDescSet_, 0, nullptr);
        vkCmdBindVertexBuffers(cmd, 0, 1, &particleVB_[currentFrame_].buffer, &zeroOff);
        vkCmdDraw(cmd, activeParticleVerts, 1, 0, 0);
    }
}

void Renderer::recordCubemapPass(VkCommandBuffer cmd, uint32_t frameIdx, const Vec3& probeCenter,
                                 const SceneUBOData& baseUbo, int activeCarCount,
                                 const std::array<VehicleRenderPose, MAX_CARS>& carPoses) {
    Vec3 probePos = probeCenter + Vec3(0.0f, 0.65f, 0.0f);
    const Vec3 dirs[6] = {{ 1,0,0}, {-1,0,0}, {0, 1,0}, {0,-1,0}, {0,0, 1}, {0,0,-1}};
    const Vec3 ups[6]  = {{ 0,-1,0}, {0,-1,0}, {0, 0, 1}, {0, 0,-1}, {0,-1,0}, {0,-1,0}};

    Mat4 cubeProj = Mat4::perspectiveReverseZ(HALF_PI, 1.0f, 0.25f, 4500.0f);
    cubeProj.col[1].y = -cubeProj.col[1].y;

    uint32_t facesToRender = forceAllCubeFaces_ ? 6u : static_cast<uint32_t>(std::clamp(settings_.reflectionFacesPerFrame, 1, 6));
    forceAllCubeFaces_ = false;

    VkViewport vp{0, 0, static_cast<float>(CUBE_SIZE), static_cast<float>(CUBE_SIZE), 0.0f, 1.0f};
    VkRect2D sc{{0, 0}, {CUBE_SIZE, CUBE_SIZE}};
    VkClearValue clears[2]{};
    clears[0].color = {{0.2f, 0.4f, 0.7f, 1.0f}};
    clears[1].depthStencil = {0.0f, 0};

    for (uint32_t k = 0; k < facesToRender; ++k) {
        uint32_t f = (facesToRender == 6u) ? k : ((cubeFaceCursor_++) % 6u);

        SceneUBOData ubo = baseUbo;
        ubo.view = Mat4::lookAt(probePos, probePos + dirs[f], ups[f]);
        ubo.viewProj = cubeProj * ubo.view;
        ubo.invViewProj = ubo.viewProj.inverse();
        ubo.cameraPosTime.x = probePos.x;
        ubo.cameraPosTime.y = probePos.y;
        ubo.cameraPosTime.z = probePos.z;
        ubo.skyHorizonColor.w = 0.0f;
        ubo.clipPlane = {0, 0, 0, 0};
        std::memcpy(cubeUbo_[frameIdx][f].mapped, &ubo, sizeof(ubo));

        Frustum fr = Frustum::fromViewProjReverseZ(ubo.viewProj);

        VkRenderPassBeginInfo rbi{VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO};
        rbi.renderPass = hdrRenderPass_;
        rbi.framebuffer = cubeFaceFBs_[f];
        rbi.renderArea = {{0, 0}, {CUBE_SIZE, CUBE_SIZE}};
        rbi.clearValueCount = 2; rbi.pClearValues = clears;
        vkCmdBeginRenderPass(cmd, &rbi, VK_SUBPASS_CONTENTS_INLINE);
        vkCmdSetViewport(cmd, 0, 1, &vp);
        vkCmdSetScissor(cmd, 0, 1, &sc);
        vkCmdSetFrontFace(cmd, VK_FRONT_FACE_CLOCKWISE);

        // Exclude player car (index 0) from its own cubemap, while INCLUDING rival cars 1..3!
        recordSceneGeometry(cmd, cubeSceneDesc_[frameIdx][f], fr, false, activeCarCount, 0, false, false, carPoses, 0, 0);
        vkCmdEndRenderPass(cmd);
    }

    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, prefilterPipe_);
    uint32_t mipSz = CUBE_SIZE / 2;
    for (uint32_t m = 1; m < CUBE_MIPS; ++m) {
        VulkanContext::transitionImageLayout(cmd, envCube_.image, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_GENERAL,
                                             VK_IMAGE_ASPECT_COLOR_BIT, m, 1, 0, 6);

        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, prefilterPipeLayout_, 0, 1, &prefilterDescSets_[m - 1], 0, nullptr);
        struct PrefPC { uint32_t dstSize; float roughness; float srcMip; } ppc;
        ppc.dstSize = mipSz;
        ppc.roughness = static_cast<float>(m) / static_cast<float>(CUBE_MIPS - 1);
        ppc.srcMip = 0.0f;
        vkCmdPushConstants(cmd, prefilterPipeLayout_, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(ppc), &ppc);

        uint32_t g = (mipSz + 7) / 8;
        vkCmdDispatch(cmd, g, g, 6);

        VulkanContext::transitionImageLayout(cmd, envCube_.image, VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                                             VK_IMAGE_ASPECT_COLOR_BIT, m, 1, 0, 6);
        mipSz = std::max(1u, mipSz / 2);
    }
}

void Renderer::recordPlanarPass(VkCommandBuffer cmd, uint32_t frameIdx, const GameCamera& cam,
                                const Vec3& planeOrig, const Vec3& planeNorm,
                                const SceneUBOData& baseUbo, int activeCarCount,
                                const std::array<VehicleRenderPose, MAX_CARS>& carPoses) {
    Mat4 reflM = makePlanarReflectionMatrix(planeOrig, planeNorm);
    float aspect = static_cast<float>(vk_.swapchainExtent().width) / std::max(1.0f, static_cast<float>(vk_.swapchainExtent().height));

    SceneUBOData ubo = baseUbo;
    ubo.view = cam.viewMatrix() * reflM;
    Mat4 proj = cam.projMatrixReverseZ(aspect);
    ubo.viewProj = proj * ubo.view;
    ubo.invViewProj = ubo.viewProj.inverse();
    Vec3 mirEye = reflM.transformPoint(cam.position());
    ubo.cameraPosTime.x = mirEye.x;
    ubo.cameraPosTime.y = mirEye.y;
    ubo.cameraPosTime.z = mirEye.z;
    ubo.skyHorizonColor.w = 0.0f;
    Vec3 n = normalize(planeNorm);
    ubo.clipPlane = {n.x, n.y, n.z, -dot(n, planeOrig) + 0.04f};
    std::memcpy(planarUbo_[frameIdx].mapped, &ubo, sizeof(ubo));

    Frustum fr = Frustum::fromViewProjReverseZ(ubo.viewProj);

    VkViewport vp{0, 0, static_cast<float>(PLANAR_W), static_cast<float>(PLANAR_H), 0.0f, 1.0f};
    VkRect2D sc{{0, 0}, {PLANAR_W, PLANAR_H}};
    VkClearValue clears[2]{};
    clears[0].color = {{0.2f, 0.35f, 0.55f, 1.0f}};
    clears[1].depthStencil = {0.0f, 0};

    VkRenderPassBeginInfo rbi{VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO};
    rbi.renderPass = hdrRenderPass_;
    rbi.framebuffer = planarFB_;
    rbi.renderArea = {{0, 0}, {PLANAR_W, PLANAR_H}};
    rbi.clearValueCount = 2; rbi.pClearValues = clears;
    vkCmdBeginRenderPass(cmd, &rbi, VK_SUBPASS_CONTENTS_INLINE);
    vkCmdSetViewport(cmd, 0, 1, &vp);
    vkCmdSetScissor(cmd, 0, 1, &sc);
    vkCmdSetFrontFace(cmd, VK_FRONT_FACE_CLOCKWISE);

    // Planar wet reflection includes ALL active cars (excludeCarIndex = -1)
    recordSceneGeometry(cmd, planarSceneDesc_[frameIdx], fr, false, activeCarCount, -1, false, false, carPoses, 0, 0);
    vkCmdEndRenderPass(cmd);
}

void Renderer::recordPostCompute(VkCommandBuffer cmd, uint32_t /*frameIdx*/, const SceneUBOData& mainUbo, float dtSec) {
    // 1. Auto-Exposure + GPU Sun Depth-Occlusion Probe (tightened ceiling prevents horizon & tunnel-exit whiteout)
    {
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, adaptPipe_);
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, adaptPipeLayout_, 0, 1, &adaptDescSet_, 0, nullptr);
        struct AdaptPC { Vec4 sunUvDt; Vec4 params; } apc;
        apc.sunUvDt = {mainUbo.sunScreenUv.x, mainUbo.sunScreenUv.y, mainUbo.sunScreenUv.z, dtSec};
        apc.params  = {0.30f, 0.44f, 1.35f, resetExposure_ ? 1.0f : 0.0f};
        resetExposure_ = false;
        vkCmdPushConstants(cmd, adaptPipeLayout_, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(apc), &apc);
        vkCmdDispatch(cmd, 1, 1, 1);

        VkMemoryBarrier mb{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
        mb.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
        mb.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
        vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
                             0, 1, &mb, 0, nullptr, 0, nullptr);
    }

    // 2. Dual-Filter 5-Mip HDR Bloom
    if (settings_.enableBloom) {
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, bloomDownPipe_);
        for (uint32_t i = 0; i < BLOOM_MIPS; ++i) {
            VulkanContext::transitionImageLayout(cmd, bloomImgs_[i].image, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_GENERAL);
            vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, bloomPipeLayout_, 0, 1, &bloomDownDescSets_[i], 0, nullptr);
            struct BPC { float invW, invH, thresh, first; } bpc;
            bpc.invW = 1.0f / static_cast<float>(bloomImgs_[i].width);
            bpc.invH = 1.0f / static_cast<float>(bloomImgs_[i].height);
            bpc.thresh = 1.35f;
            bpc.first = (i == 0) ? 1.0f : 0.0f;
            vkCmdPushConstants(cmd, bloomPipeLayout_, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(bpc), &bpc);
            vkCmdDispatch(cmd, (bloomImgs_[i].width + 7) / 8, (bloomImgs_[i].height + 7) / 8, 1);
            VulkanContext::transitionImageLayout(cmd, bloomImgs_[i].image, VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
        }

        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, bloomUpPipe_);
        for (int i = static_cast<int>(BLOOM_MIPS) - 2; i >= 0; --i) {
            uint32_t ui = static_cast<uint32_t>(i);
            VulkanContext::transitionImageLayout(cmd, bloomImgs_[ui].image, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_IMAGE_LAYOUT_GENERAL);
            vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, bloomPipeLayout_, 0, 1, &bloomUpDescSets_[ui], 0, nullptr);
            struct BPC { float invW, invH, radius, weight; } bpc;
            bpc.invW = 1.0f / static_cast<float>(bloomImgs_[ui].width);
            bpc.invH = 1.0f / static_cast<float>(bloomImgs_[ui].height);
            bpc.radius = 1.35f;
            bpc.weight = 0.62f;
            vkCmdPushConstants(cmd, bloomPipeLayout_, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(bpc), &bpc);
            vkCmdDispatch(cmd, (bloomImgs_[ui].width + 7) / 8, (bloomImgs_[ui].height + 7) / 8, 1);
            VulkanContext::transitionImageLayout(cmd, bloomImgs_[ui].image, VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
        }
    }
}

bool Renderer::renderFrame(const Track& track,
                           int activeCarCount,
                           const std::array<VehicleRenderPose, MAX_CARS>& carPoses,
                           const RaceManager& race,
                           const GameCamera& cam,
                           EffectsSystem& fx,
                           const HudBuildContext& hudCtx,
                           float dtSec,
                           float elapsedSec) {
    VkDevice dev = vk_.device();

    if (framebufferResized_) {
        if (pendingWidth_ == 0 || pendingHeight_ == 0) return false;
        framebufferResized_ = false;
        vkDeviceWaitIdle(dev);
        if (vk_.rtEnabled()) rtRefl_.destroySwapchainTargets();
        destroySwapchainDependentResources();
        if (!vk_.recreateSwapchain(pendingWidth_, pendingHeight_)) return false;
        createSwapchainDependentResources();
        if (vk_.rtEnabled()) {
            std::array<VkBuffer, FRAMES> uboBufs{};
            for (uint32_t f = 0; f < FRAMES; ++f) uboBufs[f] = mainUbo_[f].buffer;
            rtRefl_.createSwapchainTargets(vk_.swapchainExtent().width, vk_.swapchainExtent().height,
                                           hdrColor_.view, hdrDepth_.view,
                                           rtNormalRough_.view, rtReflParams_.view, uboBufs);
        }
        updateStaticDescriptorSets();
    }

    vkWaitForFences(dev, 1, &inFlightFences_[currentFrame_], VK_TRUE, UINT64_MAX);
    readFrameTimestamps(currentFrame_);

    uint32_t imageIndex = 0;
    VkResult acq = vkAcquireNextImageKHR(dev, vk_.swapchain(), UINT64_MAX, imgAvailableSem_[currentFrame_], VK_NULL_HANDLE, &imageIndex);
    if (acq == VK_ERROR_OUT_OF_DATE_KHR) {
        framebufferResized_ = true;
        return false;
    } else if (acq != VK_SUCCESS && acq != VK_SUBOPTIMAL_KHR) {
        return false;
    }

    vkResetFences(dev, 1, &inFlightFences_[currentFrame_]);

    if (fx.consumeSkidDirty() && fx.activeSkidQuads() > 0) {
        size_t bytes = static_cast<size_t>(fx.activeSkidQuads()) * 6 * sizeof(SkidVertex);
        std::memcpy(skidVB_.mapped, fx.skidVertices().data(), bytes);
    }

    Vec3 camFwd = normalizeSafe(cam.target() - cam.position(), {0, 0, 1});
    Vec3 camRight = normalizeSafe(cross(camFwd, cam.up()), {1, 0, 0});
    Vec3 camUp = cross(camRight, camFwd);
    fx.buildParticleVertices(camRight, camUp, particleVertsScratch_);
    uint32_t particleVertCount = static_cast<uint32_t>(std::min<size_t>(particleVertsScratch_.size(), EffectsSystem::MAX_PARTICLES * 6));
    if (particleVertCount > 0) {
        std::memcpy(particleVB_[currentFrame_].mapped, particleVertsScratch_.data(), particleVertCount * sizeof(ParticleVertex));
    }

    HudBuildContext hctx = hudCtx;
    hctx.screenW = static_cast<float>(vk_.swapchainExtent().width);
    hctx.screenH = static_cast<float>(vk_.swapchainExtent().height);
    hctx.gpuName = vk_.gpuName();
    hctx.presentMode = vk_.presentModeName();
    hctx.gfxSettings = settings_;
    hctx.rtDiag = rtDiagnostics();
    hudBuilder_.build(hctx, track, race.playerCar(), race, fx, hudVertsScratch_);
    uint32_t hudVertCount = static_cast<uint32_t>(std::min<size_t>(hudVertsScratch_.size(), MAX_HUD_VERTS));
    if (hudVertCount > 0) {
        std::memcpy(hudVB_[currentFrame_].mapped, hudVertsScratch_.data(), hudVertCount * sizeof(HudVertex));
    }

    const VehicleRenderPose& playerPose = carPoses[0];
    const Vec3 sunDir = normalize(Vec3(-0.62f, 0.34f, 0.71f));
    float aspect = static_cast<float>(vk_.swapchainExtent().width) / std::max(1.0f, static_cast<float>(vk_.swapchainExtent().height));

    SceneUBOData mainUbo{};
    mainUbo.view = cam.viewMatrix();
    Mat4 mainProj = cam.projMatrixReverseZ(aspect);
    mainUbo.viewProj = mainProj * mainUbo.view;
    mainUbo.invViewProj = mainUbo.viewProj.inverse();
    computeCascades(cam, sunDir, mainUbo.lightSpace, mainUbo.cascadeSplits);

    Vec3 wetOrig, wetNorm;
    bool hasWetZone = (!vk_.rtEnabled()) && findActiveWetZone(track, cam, wetOrig, wetNorm);
    mainUbo.planarViewProj = mainUbo.viewProj;

    mainUbo.cameraPosTime   = {cam.position().x, cam.position().y, cam.position().z, elapsedSec};
    mainUbo.sunDirIntensity = {sunDir.x, sunDir.y, sunDir.z, 4.9f};
    mainUbo.sunColorFogDist = {1.05f, 0.84f, 0.60f, 0.00050f};
    mainUbo.skyZenithColor  = {0.08f, 0.27f, 0.68f, track.totalLength()};
    mainUbo.skyHorizonColor = {0.58f, 0.73f, 0.88f, hasWetZone ? 1.0f : 0.0f};

    float galleryFactor = track.getGalleryFactor(playerPose.position);
    float hlIntensity = lerpf(0.0f, 24.0f, galleryFactor);
    Vec3 carFwd = playerPose.orientation.forward();
    Vec3 carRight = playerPose.orientation.right();
    Vec3 carUp = playerPose.orientation.up();
    Vec3 hlDir = normalize(carFwd - carUp * 0.075f);
    Vec3 hlL = playerPose.position + carFwd * 2.15f - carRight * 0.68f + carUp * 0.14f;
    Vec3 hlR = playerPose.position + carFwd * 2.15f + carRight * 0.68f + carUp * 0.14f;
    mainUbo.headlightPos[0] = {hlL.x, hlL.y, hlL.z, hlIntensity};
    mainUbo.headlightPos[1] = {hlR.x, hlR.y, hlR.z, hlIntensity};
    mainUbo.headlightDir[0] = {hlDir.x, hlDir.y, hlDir.z, std::cos(34.0f * DEG2RAD)};
    mainUbo.headlightDir[1] = {hlDir.x, hlDir.y, hlDir.z, std::cos(34.0f * DEG2RAD)};

    mainUbo.carLightFlags = {
        playerPose.brakeLightsOn ? 1.0f : 0.0f,
        playerPose.reverseLightsOn ? 1.0f : 0.0f,
        galleryFactor,
        static_cast<float>(CUBE_MIPS - 1)
    };

    // Nearest 16 gallery warm sodium overhead lights (toned for dramatic dark-gallery contrast!)
    std::vector<std::pair<float, int>> nearGL;
    nearGL.reserve(galleryLights_.size());
    for (int i = 0; i < static_cast<int>(galleryLights_.size()); ++i) {
        float d2 = lengthSq(galleryLights_[static_cast<size_t>(i)].position - cam.position());
        if (d2 < 260.0f * 260.0f) nearGL.push_back({d2, i});
    }
    std::sort(nearGL.begin(), nearGL.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    for (size_t i = 0; i < 16 && i < nearGL.size(); ++i) {
        const auto& gl = galleryLights_[static_cast<size_t>(nearGL[i].second)];
        mainUbo.galleryLightsPos[i] = {gl.position.x, gl.position.y, gl.position.z, gl.radius};
        mainUbo.galleryLightsCol[i] = {gl.color.x, gl.color.y, gl.color.z, 16.5f};
    }

    Vec3 sunFarWorld = cam.position() + sunDir * 4000.0f;
    Vec4 sunClip = mainUbo.viewProj * Vec4(sunFarWorld, 1.0f);
    if (sunClip.w > 0.01f) {
        Vec2 sunNdc{sunClip.x / sunClip.w, sunClip.y / sunClip.w};
        mainUbo.sunScreenUv = {sunNdc.x * 0.5f + 0.5f, sunNdc.y * 0.5f + 0.5f, 1.0f, sunClip.z / sunClip.w};
    } else {
        mainUbo.sunScreenUv = {-2.0f, -2.0f, 0.0f, 0.0f};
    }
    mainUbo.clipPlane = {0, 0, 0, 0};

    std::memcpy(mainUbo_[currentFrame_].mapped, &mainUbo, sizeof(mainUbo));

    // Record Command Buffer
    VkCommandBuffer cmd = cmdBufs_[currentFrame_];
    vkResetCommandBuffer(cmd, 0);
    VkCommandBufferBeginInfo cbi{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
    cbi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    vkBeginCommandBuffer(cmd, &cbi);

    uint32_t qBase = currentFrame_ * 6;
    if (timestampPool_) {
        vkCmdResetQueryPool(cmd, timestampPool_, qBase, 6);
        vkCmdWriteTimestamp(cmd, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, timestampPool_, qBase + 0);
    }

    // Pass 1: 3-Cascade Stabilized Shadow Maps (all active cars!)
    recordShadowPass(cmd, mainUbo.lightSpace, activeCarCount, carPoses);

    Frustum mainFrustum = Frustum::fromViewProjReverseZ(mainUbo.viewProj);
    VkViewport fullVP{0, 0, static_cast<float>(vk_.swapchainExtent().width), static_cast<float>(vk_.swapchainExtent().height), 0.0f, 1.0f};
    VkRect2D fullSc{{0, 0}, vk_.swapchainExtent()};

    if (vk_.rtEnabled()) {
        // ====================================================================
        // HARDWARE RAY-TRACED REFLECTIONS PATH (--rt auto / --rt on)
        // ====================================================================
        if (timestampPool_) vkCmdWriteTimestamp(cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, timestampPool_, qBase + 1);
        rtRefl_.recordUpdateTlas(cmd, currentFrame_, activeCarCount, carPoses);
        if (timestampPool_) vkCmdWriteTimestamp(cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, timestampPool_, qBase + 2);

        // Pass 2: Main HDR + RT Reflection G-Buffer MRT Pass (no particles yet so RT reflects cleanly behind spray!)
        VkClearValue clears[4]{};
        clears[0].color = {{0.1f, 0.25f, 0.5f, 1.0f}};
        clears[1].color = {{0.0f, 0.0f, 0.0f, -1.0f}};
        clears[2].color = {{0.0f, 0.0f, 0.0f, 0.0f}};
        clears[3].depthStencil = {0.0f, 0};

        VkRenderPassBeginInfo rbi{VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO};
        rbi.renderPass = hdrRtRenderPass_;
        rbi.framebuffer = hdrRtFB_;
        rbi.renderArea = fullSc;
        rbi.clearValueCount = 4; rbi.pClearValues = clears;
        vkCmdBeginRenderPass(cmd, &rbi, VK_SUBPASS_CONTENTS_INLINE);
        vkCmdSetViewport(cmd, 0, 1, &fullVP);
        vkCmdSetScissor(cmd, 0, 1, &fullSc);
        vkCmdSetFrontFace(cmd, VK_FRONT_FACE_COUNTER_CLOCKWISE);

        recordSceneGeometry(cmd, mainSceneDesc_[currentFrame_], mainFrustum, true, activeCarCount, -1,
                            true, false, carPoses, fx.activeSkidQuads(), 0);
        vkCmdEndRenderPass(cmd);

        // Pass 3: Half-Res Ray-Query Reflection Trace + Full-Res Edge-Aware Bilateral Composite into hdrColor!
        if (timestampPool_) vkCmdWriteTimestamp(cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, timestampPool_, qBase + 3);
        rtRefl_.recordTraceAndComposite(cmd, currentFrame_, hdrColor_.image,
                                        vk_.swapchainExtent().width, vk_.swapchainExtent().height, frameCounter_);
        if (timestampPool_) vkCmdWriteTimestamp(cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, timestampPool_, qBase + 4);

        // Pass 4: Post-RT Depth-Tested Particles Overlay (3-layer wet spray, wake ripples, wispy smoke, sparks!)
        if (particleVertCount > 0) {
            VkRenderPassBeginInfo pbi{VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO};
            pbi.renderPass = particleOverlayRenderPass_;
            pbi.framebuffer = particleOverlayFB_;
            pbi.renderArea = fullSc;
            vkCmdBeginRenderPass(cmd, &pbi, VK_SUBPASS_CONTENTS_INLINE);
            vkCmdSetViewport(cmd, 0, 1, &fullVP);
            vkCmdSetScissor(cmd, 0, 1, &fullSc);
            vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, particleOverlayPipe_);
            vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, particlePipeLayout_, 0, 1, &mainSceneDesc_[currentFrame_], 0, nullptr);
            vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, particlePipeLayout_, 1, 1, &particleDescSet_, 0, nullptr);
            VkDeviceSize zOff = 0;
            vkCmdBindVertexBuffers(cmd, 0, 1, &particleVB_[currentFrame_].buffer, &zOff);
            vkCmdDraw(cmd, particleVertCount, 1, 0, 0);
            vkCmdEndRenderPass(cmd);
        }
    } else {
        // ====================================================================
        // COMPLETE RASTER FALLBACK PATH (--rt off or unsupported GPU)
        // ====================================================================
        if (timestampPool_) {
            vkCmdWriteTimestamp(cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, timestampPool_, qBase + 1);
            vkCmdWriteTimestamp(cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, timestampPool_, qBase + 2);
            vkCmdWriteTimestamp(cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, timestampPool_, qBase + 3);
            vkCmdWriteTimestamp(cmd, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT, timestampPool_, qBase + 4);
        }

        // Dynamic Cubemap (excludes player car, includes rival cars!) + Roughness Prefilter
        recordCubemapPass(cmd, currentFrame_, playerPose.position, mainUbo, activeCarCount, carPoses);

        // Clipped Mirrored Planar Reflection for nearest wet zone (includes all 4 cars!)
        if (hasWetZone) {
            recordPlanarPass(cmd, currentFrame_, cam, wetOrig, wetNorm, mainUbo, activeCarCount, carPoses);
        }

        // Main HDR Scene Pass
        VkClearValue clears[2]{};
        clears[0].color = {{0.1f, 0.25f, 0.5f, 1.0f}};
        clears[1].depthStencil = {0.0f, 0};

        VkRenderPassBeginInfo rbi{VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO};
        rbi.renderPass = hdrRenderPass_;
        rbi.framebuffer = hdrFB_;
        rbi.renderArea = fullSc;
        rbi.clearValueCount = 2; rbi.pClearValues = clears;
        vkCmdBeginRenderPass(cmd, &rbi, VK_SUBPASS_CONTENTS_INLINE);
        vkCmdSetViewport(cmd, 0, 1, &fullVP);
        vkCmdSetScissor(cmd, 0, 1, &fullSc);
        vkCmdSetFrontFace(cmd, VK_FRONT_FACE_COUNTER_CLOCKWISE);

        recordSceneGeometry(cmd, mainSceneDesc_[currentFrame_], mainFrustum, false, activeCarCount, -1,
                            true, true, carPoses, fx.activeSkidQuads(), particleVertCount);
        vkCmdEndRenderPass(cmd);
    }

    // Pass 5: Compute Auto-Exposure + GPU Sun Depth-Occlusion Probe + 5-Mip HDR Bloom
    recordPostCompute(cmd, currentFrame_, mainUbo, dtSec);

    // Pass 6: Final Swapchain Pass (ACES Tonemap + Bloom + Lens Flare + FXAA -> Crisp Post-Tonemap HUD)
    {
        VkRenderPassBeginInfo rbi{VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO};
        rbi.renderPass = finalRenderPass_;
        rbi.framebuffer = swapchainFBs_[imageIndex];
        rbi.renderArea = fullSc;
        vkCmdBeginRenderPass(cmd, &rbi, VK_SUBPASS_CONTENTS_INLINE);
        vkCmdSetViewport(cmd, 0, 1, &fullVP);
        vkCmdSetScissor(cmd, 0, 1, &fullSc);

        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, postPipe_);
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, postPipeLayout_, 0, 1, &postDescSet_, 0, nullptr);
        struct PostPC {
            Vec4 sunUvAspectBloom;
            Vec4 flagsInvW;
            Vec4 invHSpeed;
        } ppc;
        ppc.sunUvAspectBloom = {mainUbo.sunScreenUv.x, mainUbo.sunScreenUv.y, aspect, 0.22f};
        ppc.flagsInvW = {
            settings_.enableBloom ? 1.0f : 0.0f,
            settings_.enableLensFlare ? 1.0f : 0.0f,
            settings_.enableFXAA ? 1.0f : 0.0f,
            1.0f / static_cast<float>(vk_.swapchainExtent().width)
        };
        ppc.invHSpeed = {1.0f / static_cast<float>(vk_.swapchainExtent().height), saturate(race.playerCar().speedKmh() / 240.0f), 0, 0};
        vkCmdPushConstants(cmd, postPipeLayout_, VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(ppc), &ppc);
        vkCmdDraw(cmd, 3, 1, 0, 0);

        if (hudVertCount > 0) {
            vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, hudPipe_);
            vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, hudPipeLayout_, 0, 1, &hudDescSet_, 0, nullptr);
            float invSz[2] = {1.0f / static_cast<float>(vk_.swapchainExtent().width),
                              1.0f / static_cast<float>(vk_.swapchainExtent().height)};
            vkCmdPushConstants(cmd, hudPipeLayout_, VK_SHADER_STAGE_VERTEX_BIT, 0, sizeof(invSz), invSz);
            VkDeviceSize zOff = 0;
            vkCmdBindVertexBuffers(cmd, 0, 1, &hudVB_[currentFrame_].buffer, &zOff);
            vkCmdDraw(cmd, hudVertCount, 1, 0, 0);
        }

        vkCmdEndRenderPass(cmd);
    }

    if (timestampPool_) {
        vkCmdWriteTimestamp(cmd, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, timestampPool_, qBase + 5);
        timestampValid_[currentFrame_] = true;
    }

    vkEndCommandBuffer(cmd);

    VkPipelineStageFlags waitStage = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    VkSubmitInfo si{VK_STRUCTURE_TYPE_SUBMIT_INFO};
    si.waitSemaphoreCount = 1;
    si.pWaitSemaphores = &imgAvailableSem_[currentFrame_];
    si.pWaitDstStageMask = &waitStage;
    si.commandBufferCount = 1;
    si.pCommandBuffers = &cmd;
    si.signalSemaphoreCount = 1;
    si.pSignalSemaphores = &renderFinishedSem_[imageIndex];
    if (vkQueueSubmit(vk_.graphicsQueue(), 1, &si, inFlightFences_[currentFrame_]) != VK_SUCCESS) {
        return false;
    }

    if (!pendingScreenshotPath_.empty()) {
        vkWaitForFences(dev, 1, &inFlightFences_[currentFrame_], VK_TRUE, UINT64_MAX);
        writeSwapchainImageBMP(vk_.swapchainImages()[imageIndex],
                               vk_.swapchainExtent().width, vk_.swapchainExtent().height, pendingScreenshotPath_);
        pendingScreenshotPath_.clear();
    }

    VkSwapchainKHR sc = vk_.swapchain();
    VkPresentInfoKHR pi{VK_STRUCTURE_TYPE_PRESENT_INFO_KHR};
    pi.waitSemaphoreCount = 1;
    pi.pWaitSemaphores = &renderFinishedSem_[imageIndex];
    pi.swapchainCount = 1;
    pi.pSwapchains = &sc;
    pi.pImageIndices = &imageIndex;
    VkResult pres = vkQueuePresentKHR(vk_.presentQueue(), &pi);
    if (pres == VK_ERROR_OUT_OF_DATE_KHR || pres == VK_SUBOPTIMAL_KHR) {
        framebufferResized_ = true;
    }

    currentFrame_ = (currentFrame_ + 1) % FRAMES;
    ++frameCounter_;
    return true;
}

void Renderer::writeSwapchainImageBMP(VkImage srcImg, uint32_t w, uint32_t h, const std::string& path) {
    VkDeviceSize sz = static_cast<VkDeviceSize>(w) * static_cast<VkDeviceSize>(h) * 4;
    GpuBuffer readback = vk_.createBuffer(sz, VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                                          VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, true);

    vk_.immediateSubmit([&](VkCommandBuffer cmd) {
        VkImageMemoryBarrier b{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
        b.oldLayout = VK_IMAGE_LAYOUT_PRESENT_SRC_KHR;
        b.newLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
        b.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        b.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        b.image = srcImg;
        b.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        b.srcAccessMask = VK_ACCESS_MEMORY_READ_BIT;
        b.dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
        vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, nullptr, 0, nullptr, 1, &b);

        VkBufferImageCopy region{};
        region.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
        region.imageExtent = {w, h, 1};
        vkCmdCopyImageToBuffer(cmd, srcImg, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, readback.buffer, 1, &region);

        b.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
        b.newLayout = VK_IMAGE_LAYOUT_PRESENT_SRC_KHR;
        b.srcAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
        b.dstAccessMask = VK_ACCESS_MEMORY_READ_BIT;
        vkCmdPipelineBarrier(cmd, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, nullptr, 0, nullptr, 1, &b);
    });

    std::ofstream f(path, std::ios::binary | std::ios::trunc);
    if (f.is_open()) {
        uint32_t rowStride = ((w * 3 + 3) & ~3u);
        uint32_t imgBytes = rowStride * h;
        uint32_t fileBytes = 54 + imgBytes;
        uint8_t hdr[54]{};
        hdr[0] = 'B'; hdr[1] = 'M';
        std::memcpy(hdr + 2, &fileBytes, 4);
        uint32_t off = 54; std::memcpy(hdr + 10, &off, 4);
        uint32_t ih = 40; std::memcpy(hdr + 14, &ih, 4);
        int32_t iw = static_cast<int32_t>(w), ihSigned = -static_cast<int32_t>(h);
        std::memcpy(hdr + 18, &iw, 4);
        std::memcpy(hdr + 22, &ihSigned, 4);
        uint16_t planes = 1, bpp = 24;
        std::memcpy(hdr + 26, &planes, 2);
        std::memcpy(hdr + 28, &bpp, 2);
        std::memcpy(hdr + 34, &imgBytes, 4);
        f.write(reinterpret_cast<const char*>(hdr), 54);

        const uint8_t* src = static_cast<const uint8_t*>(readback.mapped);
        bool isBGRA = (vk_.swapchainFormat() == VK_FORMAT_B8G8R8A8_UNORM || vk_.swapchainFormat() == VK_FORMAT_B8G8R8A8_SRGB);
        std::vector<uint8_t> row(rowStride, 0);
        for (uint32_t y = 0; y < h; ++y) {
            for (uint32_t x = 0; x < w; ++x) {
                size_t si = (static_cast<size_t>(y) * w + x) * 4;
                if (isBGRA) {
                    row[x * 3 + 0] = src[si + 0];
                    row[x * 3 + 1] = src[si + 1];
                    row[x * 3 + 2] = src[si + 2];
                } else {
                    row[x * 3 + 0] = src[si + 2];
                    row[x * 3 + 1] = src[si + 1];
                    row[x * 3 + 2] = src[si + 0];
                }
            }
            f.write(reinterpret_cast<const char*>(row.data()), static_cast<std::streamsize>(rowStride));
        }
    }
    vk_.destroyBuffer(readback);
}

} // namespace sc
