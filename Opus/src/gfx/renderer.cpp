#include "gfx/renderer.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <format>
#include <fstream>

#include "core/log.hpp"
#include "world/materials.hpp"

namespace kromka::gfx {
namespace {

constexpr VkFormat kHdrFormat = VK_FORMAT_R16G16B16A16_SFLOAT;
constexpr VkFormat kDepthFormat = VK_FORMAT_D32_SFLOAT;
constexpr VkFormat kDisplayFormat = VK_FORMAT_R8G8B8A8_UNORM;
constexpr VkFormat kTrackFormat = VK_FORMAT_R8G8B8A8_UNORM, kRippleFormat = VK_FORMAT_R16G16_SFLOAT;
constexpr VkShaderStageFlags kAllStages = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT | VK_SHADER_STAGE_COMPUTE_BIT;
constexpr float kNearPlane = 0.12f;
constexpr std::array<float, kCascadeCount> kCascadeEnd{13, 46, 150, 480};
// The MSAA depth resolve is performed by the colour output stage.
constexpr Use kDepthResolve{VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
                            VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT, VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL};

std::vector<VkDescriptorSetLayoutBinding> sceneBindings() {
    std::vector<VkDescriptorSetLayoutBinding> b;
    for (std::uint32_t i = 0; i <= 26; ++i) {
        const VkDescriptorType type = i < 2 ? VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC : i < 4 ? VK_DESCRIPTOR_TYPE_STORAGE_BUFFER : VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        b.push_back({i, type, i == 8 ? std::uint32_t(kMaxCars) : 1u, kAllStages, nullptr});
    }
    return b;
}

ViewData makeView(const Mat4& viewProj, const Vec3& eye, const Vec3& forward, const Vec3& up, float tanY, float aspect, VkExtent2D extent, bool reflection) {
    ViewData v;
    v.viewProj = viewProj;
    v.inverseViewProj = inverse(viewProj);
    v.cameraPosition = {eye, kNearPlane};
    const Vec3 right = normalize(cross(forward, up), {1, 0, 0});
    v.cameraForward = {forward, tanY};
    v.cameraRight = {right, aspect};
    v.cameraUp = {cross(right, forward), reflection ? 1.0f : 0.0f};
    v.viewport = {float(extent.width), float(extent.height), 1.0f / float(extent.width), 1.0f / float(extent.height)};
    return v;
}

Mat4 reflection(const Vec4& plane) {
    const Vec3 n = plane.xyz();
    return {{{Vec4{1 - 2 * n.x * n.x, -2 * n.x * n.y, -2 * n.x * n.z, 0}, Vec4{-2 * n.y * n.x, 1 - 2 * n.y * n.y, -2 * n.y * n.z, 0},
              Vec4{-2 * n.z * n.x, -2 * n.z * n.y, 1 - 2 * n.z * n.z, 0}, Vec4{-2 * n.x * plane.w, -2 * n.y * plane.w, -2 * n.z * plane.w, 1}}}};
}

}  // namespace

// ---------------------------------------------------------------- creation

Renderer::Renderer(Device& device, Swapchain& swapchain, const WorldData& world, const RenderSettings& settings, std::uint32_t width, std::uint32_t height, std::filesystem::path shaders)
    : device_(device),
      settings_(settings),
      swapchain_(swapchain),
      world_(world),
      pipelines_(device, std::move(shaders), sceneBindings()),
      samplers_([&] {
          Samplers s;
          s.create(device);
          return s;
      }()),
      textures_(device, pipelines_, samplers_, world, settings.materialSize, settings.skySize),
      requestedWidth_(width),
      requestedHeight_(height),
      sunDirection_(world.sunDirection) {
    samples_ = device_.supportedSamples(VkSampleCountFlagBits(settings_.samples));
    if (samples_ == VK_SAMPLE_COUNT_1_BIT) samples_ = VK_SAMPLE_COUNT_4_BIT;  // 4x MSAA is mandatory for every Vulkan device
    createFrames();
    createStaticBuffers(world);
    createShadowMap();
    selectReflections();
    if (swapchain_.extent().width == 0) swapchain_.create(width, height, settings_.vsync);
    swapchainDirty_ = swapchain_.vsync() != settings_.vsync || swapchain_.extent().width != width || swapchain_.extent().height != height;
    createPipelines();
    createTargets();

    const std::array<std::uint32_t, 2> offsets{0, 0};
    // The scene sets already reference the foliage atlas, which is enough to capture the tree views.
    textures_.bakeImpostors(frames_[0].sceneSet, offsets, world, vertices_.handle, indices_.handle);
    writeSceneSets();
}

Renderer::~Renderer() {
    device_.waitIdle();
    destroyTargets();
    tracer_.reset();
    probes_.reset();
    device_.destroy(shadowMap_);
    for (Buffer* buffer : {&vertices_, &indices_, &instances_, &materials_, &skidVertices_, &skidIndices_, &screenshotBuffer_}) device_.destroy(*buffer);
    for (Frame& f : frames_) {
        device_.destroy(f.upload);
        vkDestroyQueryPool(device_.handle(), f.queries, nullptr);
        vkDestroySemaphore(device_.handle(), f.acquired, nullptr);
        vkDestroyFence(device_.handle(), f.fence, nullptr);
        vkDestroyCommandPool(device_.handle(), f.pool, nullptr);
    }
}

void Renderer::createFrames() {
    const VkDevice d = device_.handle();
    for (Frame& f : frames_) {
        VkCommandPoolCreateInfo pool{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
        pool.queueFamilyIndex = device_.queueFamily();
        check(vkCreateCommandPool(d, &pool, nullptr, &f.pool), "Frame command pool");
        VkCommandBufferAllocateInfo allocate{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
        allocate.commandPool = f.pool;
        allocate.commandBufferCount = 1;
        check(vkAllocateCommandBuffers(d, &allocate, &f.cmd), "Frame command buffer");
        VkFenceCreateInfo fence{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
        fence.flags = VK_FENCE_CREATE_SIGNALED_BIT;
        check(vkCreateFence(d, &fence, nullptr, &f.fence), "Frame fence");
        const VkSemaphoreCreateInfo semaphore{VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
        check(vkCreateSemaphore(d, &semaphore, nullptr, &f.acquired), "Frame semaphore");
        VkQueryPoolCreateInfo queries{VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO};
        queries.queryType = VK_QUERY_TYPE_TIMESTAMP;
        queries.queryCount = kTimestamps;
        check(vkCreateQueryPool(d, &queries, nullptr, &f.queries), "GPU timers");
        f.upload = device_.createBuffer(kUploadSize, VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT | VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT, true, "Frame data");
        f.sceneSet = pipelines_.allocateSceneSet();
        f.hudSet = pipelines_.allocatePassSet();
        f.particleSet = pipelines_.allocatePassSet();
    }
}

void Renderer::createStaticBuffers(const WorldData& world) {
    const auto create = [&](std::span<const std::byte> data, VkBufferUsageFlags usage, const char* name) {
        const Buffer b = device_.createBuffer(data.size(), usage, false, name);
        device_.upload(b, 0, data);
        return b;
    };
    // A device with ray tracing also reads the geometry in the structure builder and in the shading of hits.
    const VkBufferUsageFlags read = device_.rayTracing() ? VK_BUFFER_USAGE_STORAGE_BUFFER_BIT : 0;
    const VkBufferUsageFlags build = device_.rayTracing() ? read | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT | VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_BIT_KHR : 0;
    vertices_ = create(bytesOf(world.mesh.vertices), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT | build, "World vertices");
    indices_ = create(bytesOf(world.mesh.indices), VK_BUFFER_USAGE_INDEX_BUFFER_BIT | build, "World indices");
    instances_ = create(bytesOf(world.instances), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT | read, "Plant instances");
    materials_ = create(bytesOf(materialTable()), VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, "Materials");
    chunks_ = world.chunks;
    // Sorting by kind reduces the number of pipeline switches.
    std::ranges::stable_sort(chunks_, {}, &DrawChunk::kind);
    species_ = world.species;
    cells_ = world.cells;
    std::ranges::stable_sort(cells_, {}, &PlantCell::species);
    lights_ = world.lights;
    carModels_ = world.cars;
    waterPlanes_ = world.waterPlanes;
    waterFrom_ = world.waterFrom;
    profileWidth_ = world.profileWidth;
    lapLength_ = world.lapLength;

    // Road pieces that overlap a wet zone: only they can reflect.
    for (std::size_t i = 0; i < chunks_.size(); ++i) {
        const DrawChunk& c = chunks_[i];
        if (c.kind != ChunkKind::Ground) continue;
        float from = 1e9f, to = -1e9f;
        for (std::uint32_t k = 0; k < c.lods[0].indexCount; ++k) {
            const float s = world.mesh.vertices[world.mesh.indices[c.lods[0].firstIndex + k]].uv.y;
            from = std::min(from, s);
            to = std::max(to, s);
        }
        constexpr float length = float(WaterField::kColumns * WaterField::kCell);
        if (std::ranges::any_of(waterFrom_, [&](float zone) { return to > zone && from < zone + length; })) wetChunks_.push_back(i);
    }
}

void Renderer::selectReflections() {
    rayTracingNote_.clear();
    tracer_.reset();
    if (settings_.rayTracing != RayTracingRequest::Off) {
        if (device_.rayTracing()) {
            const std::string& defect = device_.simulatedDefect();
            const RayTracer::Scene scene{world_, vertices_.handle, indices_.handle, instances_.handle, device_.address(vertices_), device_.address(indices_)};
            try {
                tracer_ = std::make_unique<RayTracer>(device_, pipelines_, samplers_, scene,
                                                      defect == "shaders" ? RayTracer::Fault::Shaders : defect == "build" ? RayTracer::Fault::Build : RayTracer::Fault::None);
            } catch (const std::exception& error) {
                rayTracingNote_ = error.what();
            }
        } else {
            // Either the checks failed when the device was created, or it was created with ray tracing switched off.
            rayTracingNote_ = device_.rayTracingNote().empty() ? device_.judgeRayTracing().reason : device_.rayTracingNote();
        }
        if (!tracer_) log::warning("Hardware ray tracing is not available: {}. The game continues with raster reflections.", rayTracingNote_);
    }
    if (tracer_) {
        probes_.reset();
    } else if (!probes_) {
        // The player's car fills more of the screen than the rivals.
        const std::uint32_t probe = settings_.probeSize, small = std::max(probe / 2, 128u);
        probes_ = std::make_unique<ReflectionProbes>(device_, pipelines_, samplers_, std::array<std::uint32_t, kMaxCars>{probe, small, small, small});
    }
}

void Renderer::createShadowMap() {
    if (shadowMap_.handle) device_.destroy(shadowMap_);
    const std::uint32_t size = 1024u << std::clamp(settings_.shadowQuality, 0, 2);
    shadowMap_ = device_.createImage({kDepthFormat, size, size, 1, kCascadeCount, VK_SAMPLE_COUNT_1_BIT, VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT, false, true,
                                      VK_FORMAT_UNDEFINED, "Shadow cascades"});
    for (std::uint32_t i = 0; i < kCascadeCount; ++i) shadowViews_[i] = device_.createView(shadowMap_, VK_IMAGE_VIEW_TYPE_2D, {0, 1, i, 1});
}

void Renderer::createPipelines() {
    const auto world = [&](std::vector<VkFormat> colors, VkSampleCountFlagBits samples, std::string_view suffix, bool lite) {
        GraphicsDesc d;
        d.colors = std::move(colors);
        d.depth = kDepthFormat;
        d.samples = samples;
        d.vertex = "mesh.vert";
        // After the depth prepass the depth is ready: only the visible surface is shaded.
        d.compare = lite ? VK_COMPARE_OP_GREATER_OR_EQUAL : VK_COMPARE_OP_EQUAL;
        d.depthWrite = lite;
        WorldPipelines p;
        const auto build = [&](std::string_view name) {
            const std::string fragment = std::format("{}{}.frag", name, suffix);
            d.fragment = fragment;
            return pipelines_.graphics(d);
        };
        p.ground = build("ground");
        p.terrain = build("terrain");
        d.cull = VK_CULL_MODE_NONE;
        p.prop = build("prop");
        p.cutout = p.prop;
        d.vertex = "foliage.vert";
        d.layout = VertexLayout::Instanced;
        p.foliage = build("foliage");
        d.vertex = "impostor.vert";
        d.layout = VertexLayout::Billboard;
        p.impostor = build("impostor");
        return p;
    };
    mainPipelines_ = world({kHdrFormat}, samples_, "", false);
    litePipelines_ = world({kHdrFormat}, VK_SAMPLE_COUNT_1_BIT, "_lite", true);

    const auto depthOnly = [&](VkSampleCountFlagBits samples, bool shadow) {
        GraphicsDesc d;
        d.depth = kDepthFormat;
        d.samples = samples;
        d.vertex = "mesh.vert";
        d.depthBias = d.depthClamp = shadow;
        WorldPipelines p;
        p.ground = p.terrain = pipelines_.graphics(d);
        d.cull = VK_CULL_MODE_NONE;
        p.prop = pipelines_.graphics(d);
        d.alphaToCoverage = !shadow;
        d.fragment = shadow ? "cutout_shadow.frag" : "cutout_depth.frag";
        p.cutout = pipelines_.graphics(d);
        d.vertex = "foliage.vert";
        d.layout = VertexLayout::Instanced;
        d.fragment = shadow ? "foliage_shadow.frag" : "foliage_depth.frag";
        p.foliage = pipelines_.graphics(d);
        d.vertex = "impostor.vert";
        d.layout = VertexLayout::Billboard;
        d.fragment = shadow ? "impostor_shadow.frag" : "impostor_depth.frag";
        p.impostor = pipelines_.graphics(d);
        return p;
    };
    shadowPipelines_ = depthOnly(VK_SAMPLE_COUNT_1_BIT, true);
    depthPipelines_ = depthOnly(samples_, false);

    GraphicsDesc car;
    car.vertex = "mesh.vert";
    car.depth = kDepthFormat;
    car.cull = VK_CULL_MODE_NONE;
    car.depthBias = car.depthClamp = true;
    shadowCar_ = pipelines_.graphics(car);
    car.depthBias = car.depthClamp = false;
    car.samples = samples_;
    depthCar_ = pipelines_.graphics(car);
    for (std::uint32_t i = 0; i < std::min(std::uint32_t(samples_), std::uint32_t(depthWheel_.size())); ++i) {
        car.sampleMask = 1u << i;
        depthWheel_[i] = pipelines_.graphics(car);
    }
    car.sampleMask = ~0u;
    car.fragment = "car.frag";
    car.colors = {kHdrFormat};
    car.compare = VK_COMPARE_OP_EQUAL;
    car.depthWrite = false;
    mainCar_ = pipelines_.graphics(car);
    car.fragment = "car_glass.frag";
    car.compare = VK_COMPARE_OP_GREATER_OR_EQUAL;
    car.blend = BlendMode::Premultiplied;
    car.cull = VK_CULL_MODE_FRONT_BIT;  // far glass panes first, from inside
    carGlassInner_ = pipelines_.graphics(car);
    car.cull = VK_CULL_MODE_BACK_BIT;
    carGlass_ = pipelines_.graphics(car);
    car.fragment = "car_lite.frag";
    car.blend = BlendMode::Opaque;
    car.cull = VK_CULL_MODE_NONE;
    car.samples = VK_SAMPLE_COUNT_1_BIT;
    car.depthWrite = true;
    liteCar_ = pipelines_.graphics(car);
    car.fragment = "car_glass_lite.frag";
    car.cull = VK_CULL_MODE_BACK_BIT;
    liteGlass_ = pipelines_.graphics(car);

    GraphicsDesc sky;
    sky.vertex = "sky.vert";
    sky.fragment = "sky.frag";
    sky.layout = VertexLayout::None;
    sky.colors = {kHdrFormat};
    sky.depth = kDepthFormat;
    sky.cull = VK_CULL_MODE_NONE;
    sky.depthWrite = false;
    sky.samples = samples_;
    sky_ = pipelines_.graphics(sky);
    sky.vertex = "sea.vert";
    sky.fragment = "sea.frag";
    sky.compare = VK_COMPARE_OP_EQUAL;
    sea_ = pipelines_.graphics(sky);
    sky.fragment = "";
    sky.colors.clear();
    sky.compare = VK_COMPARE_OP_GREATER_OR_EQUAL;
    sky.depthWrite = true;
    seaDepth_ = pipelines_.graphics(sky);
    sky.samples = VK_SAMPLE_COUNT_1_BIT;
    sky.colors = {kHdrFormat};
    sky.fragment = "sea_lite.frag";
    seaLite_ = pipelines_.graphics(sky);
    sky.vertex = "sky.vert";
    sky.fragment = "sky_lite.frag";
    sky.depthWrite = false;
    skyLite_ = pipelines_.graphics(sky);

    GraphicsDesc skid;
    skid.vertex = "skid.vert";
    skid.fragment = "skid.frag";
    skid.layout = VertexLayout::Skid;
    skid.colors = {kTrackFormat, kRippleFormat};
    skid.depth = kDepthFormat;
    skid.depthWrite = false;
    skid.cull = VK_CULL_MODE_NONE;
    skid.blends = {BlendMode::Maximum, BlendMode::Additive};
    skidPipeline_ = pipelines_.graphics(skid);

    GraphicsDesc particle;
    particle.vertex = "particle.vert";
    particle.fragment = "particle.frag";
    particle.layout = VertexLayout::None;
    particle.colors = {kHdrFormat};
    particle.depth = kDepthFormat;
    particle.depthWrite = false;
    particle.cull = VK_CULL_MODE_NONE;
    particle.blend = BlendMode::Premultiplied;
    particlePipeline_ = pipelines_.graphics(particle);

    GraphicsDesc post;
    post.vertex = "fullscreen.vert";
    post.layout = VertexLayout::None;
    post.cull = VK_CULL_MODE_NONE;
    post.fragment = "resolve.frag";
    post.colors = {kHdrFormat};
    post.variant = std::uint32_t(samples_);
    resolve_ = pipelines_.graphics(post);
    post.fragment = "composite.frag";
    post.colors = {kDisplayFormat};
    composite_ = pipelines_.graphics(post);
    post.fragment = "fxaa.frag";
    post.colors = {swapchain_.format()};
    fxaa_ = pipelines_.graphics(post);
    post.vertex = "hud.vert";
    post.fragment = "hud.frag";
    post.blend = BlendMode::Premultiplied;
    hudPipeline_ = pipelines_.graphics(post);

    occlusion_ = pipelines_.compute("ssao.comp");
    blur_ = pipelines_.compute("ssao_blur.comp");
    bloomDownPipeline_ = pipelines_.compute("bloom_down.comp");
    bloomUpPipeline_ = pipelines_.compute("bloom_up.comp");
    adapt_ = pipelines_.compute("adapt.comp");

    for (VkDescriptorSet* set : {&occlusionSet_, &blurSet_, &resolveSet_, &adaptSet_, &compositeSet_, &fxaaSet_}) *set = pipelines_.allocatePassSet();
    for (std::uint32_t i = 0; i < kBloomLevels; ++i) {
        bloomDownSets_[i] = pipelines_.allocatePassSet();
        bloomUpSets_[i] = pipelines_.allocatePassSet();
    }

    // Shared index buffer of the marks: two triangles per segment.
    std::vector<std::uint32_t> quad;
    quad.reserve(std::size_t(kSkidCapacity) * 6);
    for (std::uint32_t i = 0; i < kSkidCapacity; ++i)
        for (const std::uint32_t k : {0u, 1u, 3u, 0u, 3u, 2u}) quad.push_back(i * 4 + k);
    skidIndices_ = device_.createBuffer(quad.size() * 4, VK_BUFFER_USAGE_INDEX_BUFFER_BIT, false, "Mark indices");
    device_.upload(skidIndices_, 0, bytesOf(quad));
    skidVertices_ = device_.createBuffer(VkDeviceSize(kSkidCapacity) * 4 * sizeof(SkidVertex), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, false, "Mark vertices");
}

void Renderer::createTargets() {
    const VkExtent2D e = swapchain_.extent();
    if (e.width == 0) return;
    const VkExtent2D half{std::max(e.width / 2, 1u), std::max(e.height / 2, 1u)};
    constexpr VkImageUsageFlags color = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT, storage = VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
    const auto make = [&](VkFormat format, VkExtent2D size, VkImageUsageFlags usage, const char* name, VkSampleCountFlagBits samples = VK_SAMPLE_COUNT_1_BIT, std::uint32_t mips = 1) {
        return device_.createImage({format, size.width, size.height, mips, 1, samples, usage, false, false, VK_FORMAT_UNDEFINED, name});
    };
    hdrSamples_ = make(kHdrFormat, e, color, "MSAA scene", samples_);
    depthSamples_ = make(kDepthFormat, e, VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT, "MSAA depth", samples_);
    hdr_ = make(kHdrFormat, e, color, "HDR scene");
    depth_ = make(kDepthFormat, e, VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT, "Depth");
    ambientRaw_ = make(kDisplayFormat, e, storage, "Raw occlusion");
    ambient_ = make(kDisplayFormat, e, storage, "Occlusion");
    trackMask_ = make(kTrackFormat, e, color, "Track marks");
    ripples_ = make(kRippleFormat, e, color, "Water ripples");
    if (tracer_) {
        tracer_->resize(e, settings_.traceQuality);
    } else {
        constexpr std::uint32_t mirrorMips = 4;
        mirror_ = make(kHdrFormat, half, color | VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT, "Water reflection", VK_SAMPLE_COUNT_1_BIT, mirrorMips);
        mirrorTarget_ = device_.createView(mirror_, VK_IMAGE_VIEW_TYPE_2D, {0, 1});
        mirrorDepth_ = make(kDepthFormat, half, VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT, "Reflection depth");
        device_.immediate([&](VkCommandBuffer cmd) { barrier(cmd, mirror_, use::kNone, use::kSampled); });
    }
    display_ = make(kDisplayFormat, e, color, "Frame before antialiasing");
    VkExtent2D level = e;
    for (std::uint32_t i = 0; i < kBloomLevels; ++i) {
        level = {std::max(level.width / 2, 1u), std::max(level.height / 2, 1u)};
        bloomDown_[i] = make(kHdrFormat, level, storage, "Bloom down");
        bloomUp_[i] = make(kHdrFormat, level, storage, "Bloom up");
    }

    const VkImageLayout depthRead = use::kDepthRead.layout;
    pipelines_.writePass(occlusionSet_, std::array{PassInput::sampled(0, depth_.view, samplers_.nearest, depthRead), PassInput::storage(6, ambientRaw_.view)});
    pipelines_.writePass(blurSet_, std::array{PassInput::sampled(0, ambientRaw_.view, samplers_.nearest), PassInput::sampled(1, depth_.view, samplers_.nearest, depthRead),
                                              PassInput::storage(6, ambient_.view)});
    pipelines_.writePass(resolveSet_, std::array{PassInput::sampled(0, hdrSamples_.view, samplers_.nearest)});
    pipelines_.writePass(adaptSet_, std::array{PassInput::sampled(0, bloomDown_[3].view, samplers_.clamp), PassInput::sampled(1, depth_.view, samplers_.nearest, depthRead),
                                               PassInput::storage(8, textures_.skyState.handle)});
    pipelines_.writePass(compositeSet_, std::array{PassInput::sampled(0, hdr_.view, samplers_.clamp), PassInput::sampled(1, bloomUp_[0].view, samplers_.clamp),
                                                   PassInput::sampled(2, bloomDown_[4].view, samplers_.clamp)});
    pipelines_.writePass(fxaaSet_, std::array{PassInput::sampled(0, display_.view, samplers_.clamp)});
    for (std::uint32_t i = 0; i < kBloomLevels; ++i) {
        pipelines_.writePass(bloomDownSets_[i], std::array{PassInput::sampled(0, i == 0 ? hdr_.view : bloomDown_[i - 1].view, samplers_.clamp), PassInput::storage(6, bloomDown_[i].view)});
        const VkImageView wide = i + 1 < kBloomLevels - 1 ? bloomUp_[i + 1].view : bloomDown_[kBloomLevels - 1].view;
        pipelines_.writePass(bloomUpSets_[i], std::array{PassInput::sampled(0, wide, samplers_.clamp), PassInput::sampled(1, bloomDown_[i].view, samplers_.clamp), PassInput::storage(6, bloomUp_[i].view)});
    }
    writeSceneSets();
    targetsReady_ = true;
    stats_.width = e.width;
    stats_.height = e.height;
}

void Renderer::destroyTargets() {
    for (Image* image : {&hdrSamples_, &depthSamples_, &hdr_, &depth_, &ambient_, &ambientRaw_, &trackMask_, &ripples_, &mirror_, &mirrorDepth_, &display_}) device_.destroy(*image);
    for (std::uint32_t i = 0; i < kBloomLevels; ++i) {
        device_.destroy(bloomDown_[i]);
        device_.destroy(bloomUp_[i]);
    }
    targetsReady_ = false;
}

void Renderer::writeSceneSets() {
    for (Frame& f : frames_) {
        const VkDescriptorBufferInfo viewInfo{f.upload.handle, 0, sizeof(ViewData)}, frameInfo{f.upload.handle, 0, sizeof(FrameData)};
        const VkDescriptorBufferInfo materialInfo{materials_.handle, 0, VK_WHOLE_SIZE}, skyInfo{textures_.skyState.handle, 0, VK_WHOLE_SIZE};
        std::vector<VkWriteDescriptorSet> writes;
        const auto buffer = [&](std::uint32_t binding, VkDescriptorType type, const VkDescriptorBufferInfo& info) {
            VkWriteDescriptorSet w{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
            w.dstSet = f.sceneSet;
            w.dstBinding = binding;
            w.descriptorCount = 1;
            w.descriptorType = type;
            w.pBufferInfo = &info;
            writes.push_back(w);
        };
        buffer(0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC, viewInfo);
        buffer(1, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC, frameInfo);
        buffer(2, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, materialInfo);
        buffer(3, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, skyInfo);

        struct Binding {
            std::uint32_t index;
            VkImageView view;
            VkSampler sampler;
            VkImageLayout layout;
            std::uint32_t element{};
        };
        constexpr VkImageLayout read = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        const auto probe = [&](std::size_t car) { return probes_ ? probes_->view(car) : VkImageView{}; };
        const std::array<Binding, 26> images{{{4, textures_.albedo.view, samplers_.repeat, read},          {5, textures_.normals.view, samplers_.repeat, read},
                                              {6, shadowMap_.view, samplers_.shadow, read},                {7, textures_.sky.view, samplers_.clamp, read},
                                              {9, ambient_.view, samplers_.clamp, read},                   {10, trackMask_.view, samplers_.clamp, read},
                                              {11, mirror_.view, samplers_.clamp, read},                   {23, textures_.water.view, samplers_.aniso, read},
                                              {24, ripples_.view, samplers_.clamp, read},
                                              {8, probe(0), samplers_.clamp, read, 0},                     {8, probe(1), samplers_.clamp, read, 1},
                                              {8, probe(2), samplers_.clamp, read, 2},                     {8, probe(3), samplers_.clamp, read, 3},
                                              {25, tracer_ ? tracer_->radiance() : VkImageView{}, samplers_.clamp, read},
                                              {26, tracer_ ? tracer_->guide() : VkImageView{}, samplers_.nearest, read},
                                              {12, textures_.road.view, samplers_.track, read},            {13, textures_.signs.view, samplers_.repeat, read},
                                              {14, textures_.noise.view, samplers_.repeat, read},          {15, textures_.brdf.view, samplers_.clamp, read},
                                              {16, textures_.foliage.view, samplers_.repeat, read},        {17, textures_.foliageNormals.view, samplers_.repeat, read},
                                              {18, depth_.view, samplers_.nearest, use::kDepthRead.layout}, {19, textures_.impostors.view, samplers_.clamp, read},
                                              {20, textures_.impostorNormals.view, samplers_.clamp, read}, {21, textures_.profile.view, samplers_.track, read},
                                              {22, textures_.heights.view, samplers_.clamp, read}}};
        std::array<VkDescriptorImageInfo, images.size()> infos{};
        for (std::size_t i = 0; i < images.size(); ++i) {
            if (!images[i].view) continue;
            infos[i] = {images[i].sampler, images[i].view, images[i].layout};
            VkWriteDescriptorSet w{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
            w.dstSet = f.sceneSet;
            w.dstBinding = images[i].index;
            w.dstArrayElement = images[i].element;
            w.descriptorCount = 1;
            w.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            w.pImageInfo = &infos[i];
            writes.push_back(w);
        }
        vkUpdateDescriptorSets(device_.handle(), std::uint32_t(writes.size()), writes.data(), 0, nullptr);
        pipelines_.writePass(f.hudSet, std::array{PassInput::sampled(0, textures_.font.view, samplers_.clamp), PassInput::storage(8, f.upload.handle)});
        pipelines_.writePass(f.particleSet, std::array{PassInput::storage(8, f.upload.handle)});
    }
}

bool Renderer::recreateSwapchain() {
    // A full GPU stop is needed only here, not in every frame.
    device_.waitIdle();
    const VkExtent2D before = swapchain_.extent();
    if (!swapchain_.create(requestedWidth_, requestedHeight_, settings_.vsync)) return false;
    swapchainDirty_ = false;
    if (before.width != swapchain_.extent().width || before.height != swapchain_.extent().height || !targetsReady_) {
        destroyTargets();
        createTargets();
    }
    return true;
}

void Renderer::resize(std::uint32_t width, std::uint32_t height) {
    if (width == requestedWidth_ && height == requestedHeight_) return;
    requestedWidth_ = width;
    requestedHeight_ = height;
    swapchainDirty_ = true;
}

void Renderer::applySettings(const RenderSettings& settings) {
    if (settings == settings_) return;
    const RenderSettings before = settings_;
    settings_ = settings;
    settings_.materialSize = before.materialSize;
    settings_.skySize = before.skySize;
    settings_.probeSize = before.probeSize;
    settings_.samples = before.samples;
    if (settings.vsync != before.vsync) swapchainDirty_ = true;
    // Automatic and forced ray tracing differ only in the request: nothing has to be built again between them.
    const bool modeChanged = (settings.rayTracing == RayTracingRequest::Off) != (before.rayTracing == RayTracingRequest::Off);
    if (modeChanged || (tracer_ && settings.traceQuality != before.traceQuality)) {
        // Switching the mode is not part of a frame: the GPU may stand still here.
        device_.waitIdle();
        destroyTargets();
        if (modeChanged) selectReflections();
        createTargets();
    }
    if (settings.shadowQuality != before.shadowQuality) {
        device_.waitIdle();
        createShadowMap();
        writeSceneSets();
    }
}

// ---------------------------------------------------------------- helpers

VkDeviceSize Renderer::pushUpload(Frame& frame, const void* data, VkDeviceSize size, VkDeviceSize alignment) {
    const VkDeviceSize offset = (frame.used + alignment - 1) / alignment * alignment;
    if (offset + size > kUploadSize) throw GfxError("The frame data buffer is full");
    std::memcpy(frame.upload.memory.mapped + offset, data, std::size_t(size));
    frame.used = offset + size;
    return offset;
}

std::uint32_t Renderer::addView(Frame& frame, const ViewData& view) {
    const VkDeviceSize offset = pushUpload(frame, &view, sizeof(view), 256);
    views_.push_back({std::uint32_t(offset), Frustum::fromMatrix(view.viewProj), view.cameraPosition.xyz()});
    return std::uint32_t(views_.size() - 1);
}

void Renderer::bindScene(VkCommandBuffer cmd, VkPipelineBindPoint point, std::uint32_t viewIndex) {
    const std::array offsets{views_[viewIndex].offset, frameDataOffset_};
    vkCmdBindDescriptorSets(cmd, point, pipelines_.layout(), 0, 1, &frames_[frameIndex_].sceneSet, std::uint32_t(offsets.size()), offsets.data());
}

void Renderer::bindPass(VkCommandBuffer cmd, VkPipelineBindPoint point, VkDescriptorSet set) const {
    vkCmdBindDescriptorSets(cmd, point, pipelines_.layout(), 1, 1, &set, 0, nullptr);
}

void Renderer::pushObject(VkCommandBuffer cmd, const ObjectPush& push) const { vkCmdPushConstants(cmd, pipelines_.layout(), kAllStages, 0, sizeof(push), &push); }

void Renderer::beginRendering(VkCommandBuffer cmd, VkExtent2D extent, std::span<const Target> colors, const Target* depth, bool mirrored) const {
    std::vector<VkRenderingAttachmentInfo> infos;
    for (const Target& t : colors) {
        VkRenderingAttachmentInfo a{VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
        a.imageView = t.view;
        a.imageLayout = t.layout;
        a.loadOp = t.clear ? VK_ATTACHMENT_LOAD_OP_CLEAR : VK_ATTACHMENT_LOAD_OP_LOAD;
        a.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        infos.push_back(a);
    }
    VkRenderingAttachmentInfo depthInfo{VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
    if (depth) {
        depthInfo.imageView = depth->view;
        depthInfo.imageLayout = depth->layout;
        depthInfo.loadOp = depth->clear ? VK_ATTACHMENT_LOAD_OP_CLEAR : VK_ATTACHMENT_LOAD_OP_LOAD;
        // Storing counts as a write; depth opened for reading only must not be touched.
        depthInfo.storeOp = depth->layout == VK_IMAGE_LAYOUT_DEPTH_READ_ONLY_OPTIMAL ? VK_ATTACHMENT_STORE_OP_NONE : VK_ATTACHMENT_STORE_OP_STORE;
        depthInfo.clearValue.depthStencil = {0.0f, 0};  // reversed depth: zero is infinity
        if (depth->resolve) {
            depthInfo.resolveMode = VK_RESOLVE_MODE_SAMPLE_ZERO_BIT;
            depthInfo.resolveImageView = depth->resolve;
            depthInfo.resolveImageLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
        }
    }
    VkRenderingInfo info{VK_STRUCTURE_TYPE_RENDERING_INFO};
    info.renderArea = {{0, 0}, extent};
    info.layerCount = 1;
    info.colorAttachmentCount = std::uint32_t(infos.size());
    info.pColorAttachments = infos.data();
    info.pDepthAttachment = depth ? &depthInfo : nullptr;
    vkCmdBeginRendering(cmd, &info);
    const VkViewport viewport{0, 0, float(extent.width), float(extent.height), 0, 1};
    vkCmdSetViewport(cmd, 0, 1, &viewport);
    vkCmdSetScissor(cmd, 0, 1, &info.renderArea);
    vkCmdSetFrontFace(cmd, mirrored ? VK_FRONT_FACE_CLOCKWISE : VK_FRONT_FACE_COUNTER_CLOCKWISE);
}

void Renderer::drawRange(VkCommandBuffer cmd, const MeshRange& range, std::uint32_t instances, std::uint32_t firstInstance) {
    if (range.indexCount == 0) return;
    vkCmdDrawIndexed(cmd, range.indexCount, instances, range.firstIndex, 0, firstInstance);
    ++drawCount_;
    triangleCount_ += range.indexCount / 3 * instances;
}

void Renderer::drawFullscreen(VkCommandBuffer cmd, VkPipeline pipeline) const {
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline);
    vkCmdDraw(cmd, 3, 1, 0, 0);
}

void Renderer::timestamp(VkCommandBuffer cmd, std::uint32_t index) const {
    if (device_.timestampsSupported()) vkCmdWriteTimestamp2(cmd, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, frames_[frameIndex_].queries, index);
}

void Renderer::readTimestamps(Frame& frame) {
    stats_.gpuTimesValid = false;
    if (!frame.queriesWritten || !device_.timestampsSupported()) return;
    std::array<std::uint64_t, kTimestamps> t{};
    if (vkGetQueryPoolResults(device_.handle(), frame.queries, 0, kTimestamps, sizeof(t), t.data(), sizeof(std::uint64_t), VK_QUERY_RESULT_64_BIT) != VK_SUCCESS) return;
    const std::uint64_t mask = device_.timestampBits() >= 64 ? ~0ull : (1ull << device_.timestampBits()) - 1;
    const auto ms = [&](std::size_t a, std::size_t b) { return float(double((t[b] - t[a]) & mask) * double(device_.properties().limits.timestampPeriod) * 1e-6); };
    for (std::size_t i = 0; i + 1 < kTimestamps; ++i) stats_.passMs[i] = ms(i, i + 1);
    stats_.gpuMs = ms(0, kTimestamps - 1);
    stats_.gpuTimesValid = true;
}

// ---------------------------------------------------------------- frame data

void Renderer::fillFrameData(const FrameInput& input, FrameData& data) {
    const float t = float(std::fmod(input.time, 4096.0));
    data.sunDirection = {sunDirection_, 0.0078f};
    // The sun colour matches the sky: atmospheric transmittance at its elevation.
    data.sunColor = {13.6f, 9.6f, 5.6f, t};
    data.fogColor = {0.92f, 0.97f, 1.04f, 0.000165f};
    const std::size_t cars = std::min(input.cars.size(), std::size_t(kMaxCars));
    for (std::size_t i = 0; i < cars; ++i) {
        const CarPose& car = input.cars[i];
        data.cars[i] = {inverse(car.body), {car.body.col[3].xyz(), car.skyVisibility}, car.footprint, {car.brake, car.reverse, car.headlights, 0}, car.contacts, {}};
        if (probes_) data.cars[i].probePositions = probes_->positions(i);
    }
    data.roadInfo = {lapLength_, 16.0f, float(cars), 0};
    data.waterInfo = {float(WaterField::kColumns * WaterField::kCell), float(WaterField::kRows * WaterField::kCell), float(waterFrom_.size()), tracer_ ? 1.0f : 0.0f};
    for (std::size_t i = 0; i < std::min(waterFrom_.size(), std::size_t(kMaxWaterZones)); ++i) data.waterZones[i].x = waterFrom_[i];
    data.effects = {1, 1, 1, float(input.startLights)};

    // Lights: headlamps and tail lamps of all cars, then the luminaires nearest to the eye.
    std::size_t count = 0;
    const auto add = [&](const LightData& l) {
        if (count < kMaxLights) data.lights[count++] = l;
    };
    const Vec3 focus = cars > 0 ? input.cars[0].body.col[3].xyz() : input.camera.position;
    for (const CarPose& car : input.cars.first(cars)) {
        const CarModel& model = carModels_[car.model];
        if (distance(car.body.col[3].xyz(), input.camera.position) > 160) continue;
        if (car.headlights > 0.01f)
            for (const Vec3& lamp : model.headlights) {
                const Vec3 p = transformPoint(car.body, lamp);
                const Vec3 d = normalize(transformVector(car.body, {lamp.x > 0 ? 0.03f : -0.03f, -0.075f, -1}));
                add({{p, 75}, {Vec3{1.0f, 0.93f, 0.80f} * (250.0f * car.headlights), 0.970f}, {d, 0.80f}});
            }
        // The cone points backwards: the lamps light the road, not their own bumper.
        // In daylight they hardly brighten the asphalt, in the gallery they colour it clearly.
        const float tail = (0.10f + 1.0f * car.brake) * lerp(2.0f, 1.0f, saturate(car.skyVisibility));
        const Vec3 tailPoint = transformPoint(car.body, (model.tailLights[0] + model.tailLights[1]) * 0.5f + Vec3{0, 0, 0.12f});
        const Vec3 backwards = normalize(transformVector(car.body, {0, -0.35f, 1}));
        add({{tailPoint, 8}, {Vec3{1.0f, 0.03f, 0.02f} * tail, 0.70f}, {backwards, 0.10f}});
        if (car.reverse > 0.01f) add({{tailPoint, 12}, {Vec3{1.0f, 0.95f, 0.85f} * (9.0f * car.reverse), 0.75f}, {backwards, 0.15f}});
    }
    std::vector<const StaticLight*> near;
    for (const StaticLight& l : lights_)
        if (distance(l.position, focus) < 95 + l.radius) near.push_back(&l);
    std::ranges::sort(near, {}, [&](const StaticLight* l) { return distance(l->position, focus); });
    for (const StaticLight* l : near) add({{l->position, l->radius}, {l->color, l->innerCosine}, {l->direction, l->outerCosine}});
    data.roadInfo.w = float(count);

    // Shadow cascades: a sphere around a frustum slice, its centre snaps to the texel grid.
    const float aspect = float(stats_.width) / float(std::max(stats_.height, 1u));
    const float tanY = std::tan(radians(70.0f) / 2), k2 = tanY * tanY * (1 + aspect * aspect);
    const Vec3 lightForward = -sunDirection_;
    const Vec3 lightRight = normalize(cross(lightForward, Vec3{0, 1, 0})), lightUp = cross(lightRight, lightForward);
    Frame& frame = frames_[frameIndex_];
    float nearEnd = kNearPlane;
    for (std::size_t i = 0; i < kCascadeCount; ++i) {
        const float farEnd = kCascadeEnd[i];
        const float along = std::min((farEnd + nearEnd) * 0.5f * (1 + k2), farEnd);
        const float radius = std::ceil(std::sqrt(sq(farEnd - along) + farEnd * farEnd * k2) * 4) / 4;
        const float texel = 2 * radius / float(shadowMap_.desc.width);
        const Vec3 center = input.camera.position + input.camera.forward * along;
        const float x = std::floor(dot(center, lightRight) / texel) * texel, y = std::floor(dot(center, lightUp) / texel) * texel;
        const Vec3 snapped = lightRight * x + lightUp * y + lightForward * dot(center, lightForward);
        const float back = radius + 420.0f, depth = back + radius + 160.0f;
        const Mat4 matrix = orthographicReversed(radius, radius, 0.0f, depth) * viewMatrix(snapped - lightForward * back, lightForward, lightUp);
        data.cascades[i] = matrix;
        data.cascadeInfo[i] = {farEnd, texel, texel * 1.5f, depth};
        cascadeViews_[i] = addView(frame, makeView(matrix, input.camera.position, lightForward, lightUp, 1, 1, shadowMap_.extent(), false));
        nearEnd = farEnd * 0.9f;
    }

    // The mirrored view follows the nearest visible pool; distant water shows the sky. Traced water needs no such view.
    mirrorWeight_ = 0;
    if (tracer_) return;
    std::size_t chosen = 0;
    for (std::size_t i = 0; i < waterPlanes_.size(); ++i) {
        const WaterPlane& w = waterPlanes_[i];
        const Vec3 to = w.center.xyz() - input.camera.position;
        const float height = dot(w.plane.xyz(), input.camera.position) + w.plane.w;
        if (height < 0.1f || dot(to, input.camera.forward) < -w.center.w) continue;
        const Vec3 reach{w.center.w, 1.5f, w.center.w};
        if (!views_[mainView_].frustum.intersects({w.center.xyz() - reach, w.center.xyz() + reach})) continue;
        const float weight = smoothstep(130.0f, 90.0f, length(to));
        if (weight > mirrorWeight_) {
            mirrorWeight_ = weight;
            chosen = i;
        }
    }
    if (!waterPlanes_.empty()) {
        data.mirrorPlane = waterPlanes_[chosen].plane;
        data.mirrorInfo = {waterPlanes_[chosen].center.xyz(), mirrorWeight_};
    }
}

// ---------------------------------------------------------------- world drawing

MeshRange Renderer::levelOfDetail(const DrawChunk& chunk, const Vec3& eye, float detail) {
    const Vec3 nearest = maxPerAxis(chunk.bounds.lo, minPerAxis(eye, chunk.bounds.hi));
    const float d = distance(nearest, eye);
    if (d > chunk.maxDistance * std::max(detail, 0.5f)) return {};
    std::size_t lod = d < chunk.lodDistance * detail ? 0 : d < chunk.lodDistance * detail * 3 ? 1 : 2;
    while (lod > 0 && chunk.lods[lod].indexCount == 0) --lod;
    return chunk.lods[lod];
}

void Renderer::drawWorld(VkCommandBuffer cmd, PassKind kind, const WorldPipelines& pipelines, const Frustum& frustum, const Vec3& eye, float detail) {
    const VkDeviceSize zero = 0;
    vkCmdBindVertexBuffers(cmd, 0, 1, &vertices_.handle, &zero);
    vkCmdBindIndexBuffer(cmd, indices_.handle, 0, VK_INDEX_TYPE_UINT32);
    pushObject(cmd, {});
    std::optional<ChunkKind> bound;
    for (const DrawChunk& chunk : chunks_) {
        if (kind == PassKind::Shadow && !chunk.castsShadow) continue;
        if (!frustum.intersects(chunk.bounds)) continue;
        const MeshRange range = levelOfDetail(chunk, eye, detail);
        if (range.indexCount == 0) continue;
        if (bound != chunk.kind) {
            bound = chunk.kind;
            const VkPipeline p = chunk.kind == ChunkKind::Ground ? pipelines.ground : chunk.kind == ChunkKind::Terrain ? pipelines.terrain : chunk.kind == ChunkKind::Prop ? pipelines.prop : pipelines.cutout;
            vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, p);
        }
        drawRange(cmd, range);
    }
    drawPlants(cmd, kind, pipelines, frustum, eye, detail);
}

void Renderer::drawPlants(VkCommandBuffer cmd, PassKind kind, const WorldPipelines& pipelines, const Frustum& frustum, const Vec3& eye, float detail) {
    if (cells_.empty()) return;
    const std::array buffers{vertices_.handle, instances_.handle};
    const std::array<VkDeviceSize, 2> offsets{};
    vkCmdBindVertexBuffers(cmd, 0, 2, buffers.data(), offsets.data());
    // Volumetric crowns first, flat distant ones second: one pipeline switch each.
    for (const bool flat : {false, true}) {
        bool bound = false;
        std::uint32_t pushed = ~0u;
        for (const PlantCell& cell : cells_) {
            const PlantSpecies& s = species_[cell.species];
            if (kind == PassKind::Shadow && !s.castsShadow) continue;
            if (kind == PassKind::Lite && s.grass) continue;
            if (!frustum.intersects(cell.bounds)) continue;
            const float d = std::max(distance(cell.bounds.center(), eye) - length(cell.bounds.extent()) * 0.5f, 0.0f);
            if (d > s.maxDistance) continue;
            const bool useFlat = !s.grass && d > s.impostorDistance * detail;
            if (useFlat != flat) continue;
            if (!bound) {
                vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, flat ? pipelines.impostor : pipelines.foliage);
                bound = true;
            }
            if (pushed != cell.species) {
                ObjectPush push;
                push.params = {s.grass ? s.maxDistance : 0.0f, kind == PassKind::Shadow ? 1.0f : 0.0f, 0, 0};
                pushObject(cmd, push);
                pushed = cell.species;
            }
            drawRange(cmd, flat ? s.impostor : d < s.middleDistance * detail || s.middle.indexCount == 0 ? s.near : s.middle, cell.count, cell.firstInstance);
        }
    }
    const VkDeviceSize zero = 0;
    vkCmdBindVertexBuffers(cmd, 0, 1, &vertices_.handle, &zero);
}

Aabb Renderer::worldBounds(const CarPose& car, const CarModel& model) {
    const float radius = length(model.bounds.extent()) + 0.15f;
    const Vec3 center = transformPoint(car.body, model.bounds.center());
    return {center - Vec3{radius, radius, radius}, center + Vec3{radius, radius, radius}};
}

void Renderer::drawCar(VkCommandBuffer cmd, VkPipeline pipeline, const FrameInput& input, std::size_t index, CarDetail detail) {
    const CarPose& car = input.cars[index];
    const CarModel& model = carModels_[car.model];
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline);
    ObjectPush push;
    push.params = {car.brake, car.reverse, car.headlights, float(index)};
    push.model = car.body;
    pushObject(cmd, push);
    drawRange(cmd, detail == CarDetail::Far ? model.farBody : model.body);
    if (detail == CarDetail::Full) {
        drawRange(cmd, model.interior);
        push.model = car.steeringWheel;
        pushObject(cmd, push);
        drawRange(cmd, model.steeringWheel);
    }
    if (detail == CarDetail::Far) {
        for (std::size_t i = 0; i < 4; ++i) {
            push.model = car.wheels[i];
            pushObject(cmd, push);
            drawRange(cmd, model.farWheel[i / 2]);
        }
        return;
    }
    for (std::size_t i = 0; i < 4; ++i) {
        push.model = car.hubs[i];
        pushObject(cmd, push);
        drawRange(cmd, model.hub[i]);
    }
    for (std::size_t i = 0; i < 4; ++i) {
        // Every sample of a pixel sees a fast wheel at another moment of the exposure: the spokes blur. The depth pass assigns
        // the samples, the colour pass follows its depth. Wheels that hide their face need no blur.
        const Vec3 toEye = input.camera.position - car.wheels[i].col[3].xyz();
        const bool blurred = (pipeline == depthCar_ || pipeline == mainCar_) && std::abs(car.wheelBlur[i]) > 0.03f && dot(toEye, car.wheels[i].col[0].xyz()) > 0.08f * length(toEye);
        const std::uint32_t moments = blurred ? std::min(std::uint32_t(samples_), std::uint32_t(depthWheel_.size())) : 1;
        for (std::uint32_t k = 0; k < moments; ++k) {
            if (pipeline == depthCar_) vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, moments > 1 ? depthWheel_[k] : depthCar_);
            push.model = car.wheels[i] * toMat4(Quat::axisAngle({1, 0, 0}, car.wheelBlur[i] * ((float(k) + 0.5f) / float(moments) - 0.5f)), {});
            pushObject(cmd, push);
            drawRange(cmd, model.wheel[i / 2]);
        }
    }
}

void Renderer::drawReflectedCar(VkCommandBuffer cmd, const FrameInput& input, std::size_t index, CarDetail detail) {
    drawCar(cmd, liteCar_, input, index, detail);
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, liteGlass_);
    ObjectPush push;
    push.model = input.cars[index].body;
    push.params.w = float(index);
    pushObject(cmd, push);
    drawRange(cmd, carModels_[input.cars[index].model].glass);
}

void Renderer::drawSea(VkCommandBuffer cmd, VkPipeline pipeline) {
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline);
    constexpr std::uint32_t rings = 48, sectors = 96;
    vkCmdDraw(cmd, rings * sectors * 6, 1, 0, 0);
    ++drawCount_;
    triangleCount_ += rings * sectors * 2;
}

// ---------------------------------------------------------------- passes

void Renderer::recordShadows(VkCommandBuffer cmd, const FrameInput& input) {
    barrier(cmd, shadowMap_, use::kDiscard, use::kDepthWrite);
    for (std::uint32_t i = 0; i < kCascadeCount; ++i) {
        const Target depth{shadowViews_[i], VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL, true, {}};
        beginRendering(cmd, shadowMap_.extent(), {}, &depth);
        vkCmdSetDepthBias(cmd, -1.5f, 0.0f, -2.2f);
        bindScene(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, cascadeViews_[i]);
        drawWorld(cmd, PassKind::Shadow, shadowPipelines_, views_[cascadeViews_[i]].frustum, input.camera.position, i < 2 ? 0.9f : 0.5f);
        for (std::size_t k = 0; k < input.cars.size(); ++k)
            if (views_[cascadeViews_[i]].frustum.intersects(worldBounds(input.cars[k], carModels_[input.cars[k].model])))
                drawCar(cmd, shadowCar_, input, k, i == 0 ? CarDetail::Full : i == 1 ? CarDetail::Exterior : CarDetail::Far);
        vkCmdEndRendering(cmd);
    }
    barrier(cmd, shadowMap_, use::kDepthWrite, use::kSampled);
}

// Decides which reflections of the raster mode are refreshed in this frame.
void Renderer::planReflections(Frame& frame, const FrameInput& input) {
    std::vector<ReflectionProbes::Subject> subjects;
    const ViewInfo& main = views_[mainView_];
    for (const CarPose& car : input.cars) {
        const CarModel& model = carModels_[car.model];
        const Vec3 center = transformPoint(car.body, {0, 0.62f, model.bounds.center().z});
        const float away = std::max(distance(center, input.camera.position), 1.0f);
        const bool visible = main.frustum.intersects(worldBounds(car, model));
        subjects.push_back({center, visible ? sq(6.0f / away) : 0.0f, car.generation});
    }
    probePlan_ = probes_->plan(subjects, settings_.reflectionFaces);
    probeViews_.clear();
    for (const ReflectionProbes::Face& f : probePlan_) probeViews_.push_back(addView(frame, f.view));
}

void Renderer::recordProbes(VkCommandBuffer cmd, const FrameInput& input) {
    probes_->record(cmd, [&](std::size_t k, const ReflectionProbes::Target& target) {
        const ViewInfo& view = views_[probeViews_[k]];
        const std::array colors{Target{target.color, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, true, {}}};
        const Target depth{target.depth, VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL, true, {}};
        beginRendering(cmd, target.extent, colors, &depth, true);
        bindScene(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, probeViews_[k]);
        drawWorld(cmd, PassKind::Lite, litePipelines_, view.frustum, view.eye, 0.35f);
        // The owner does not see itself, the other cars do appear on its panels.
        for (std::size_t i = 0; i < input.cars.size(); ++i)
            if (i != probePlan_[k].car && view.frustum.intersects(worldBounds(input.cars[i], carModels_[input.cars[i].model])) && distance(input.cars[i].body.col[3].xyz(), view.eye) < 90)
                drawReflectedCar(cmd, input, i, CarDetail::Far);
        drawSea(cmd, seaLite_);
        drawFullscreen(cmd, skyLite_);
        vkCmdEndRendering(cmd);
    });
}

void Renderer::recordMirror(VkCommandBuffer cmd, const FrameInput& input) {
    if (mirrorWeight_ <= 0) return;
    barrier(cmd, mirror_, use::kDiscard, use::kColorWrite, {0, 1});
    barrier(cmd, mirrorDepth_, use::kDiscard, use::kDepthWrite);
    const std::array colors{Target{mirrorTarget_, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, true, {}}};
    const Target depth{mirrorDepth_.view, VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL, true, {}};
    beginRendering(cmd, mirror_.extent(), colors, &depth, true);
    bindScene(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, mirrorView_);
    drawWorld(cmd, PassKind::Lite, litePipelines_, views_[mirrorView_].frustum, views_[mirrorView_].eye, 0.5f);
    for (std::size_t i = 0; i < input.cars.size(); ++i)
        if (views_[mirrorView_].frustum.intersects(worldBounds(input.cars[i], carModels_[input.cars[i].model])))
            drawReflectedCar(cmd, input, i, distance(input.cars[i].body.col[3].xyz(), input.camera.position) < kCarDetailDistance ? CarDetail::Exterior : CarDetail::Far);
    drawFullscreen(cmd, skyLite_);
    vkCmdEndRendering(cmd);
    device_.generateMips(cmd, mirror_, use::kColorWrite);
}

void Renderer::placeInstances(const FrameInput& input) {
    std::array<RayTracer::CarPlace, kMaxCars> places;
    const std::size_t count = std::min(input.cars.size(), places.size());
    for (std::size_t i = 0; i < count; ++i) {
        const CarPose& car = input.cars[i];
        const auto drawn = std::ranges::find(visibleCars_, i, &VisibleCar::index);
        const bool detailed = drawn != visibleCars_.end() ? drawn->detail != CarDetail::Far : distance(car.body.col[3].xyz(), input.camera.position) < kCarDetailDistance;
        places[i] = {car.model, detailed, car.body, car.wheels, car.hubs};
    }
    tracer_->place(frameIndex_, input.camera.position, std::span(places).first(count));
}

// Draws every surface that can mirror something once more; its fragment shader follows one ray per pixel.
void Renderer::recordTracing(VkCommandBuffer cmd, const FrameInput& input) {
    bindScene(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, traceView_);
    tracer_->begin(cmd, frameIndex_);
    const VkDeviceSize zero = 0;
    vkCmdBindVertexBuffers(cmd, 0, 1, &vertices_.handle, &zero);
    vkCmdBindIndexBuffer(cmd, indices_.handle, 0, VK_INDEX_TYPE_UINT32);
    // The nearest car first, its windows before the body: hidden surfaces cost no rays.
    for (const bool glass : {true, false}) {
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, glass ? tracer_->glassPipeline() : tracer_->carPipeline());
        for (auto it = visibleCars_.rbegin(); it != visibleCars_.rend(); ++it) {
            const CarPose& car = input.cars[it->index];
            const CarModel& model = carModels_[car.model];
            if (distance(car.body.col[3].xyz(), input.camera.position) > RayTracer::kCarReach) continue;
            ObjectPush push;
            push.model = car.body;
            push.params.w = float(it->index);
            push.params2.x = tracer_->raysPerPixel();
            pushObject(cmd, push);
            if (glass) {
                drawRange(cmd, model.glass);
                continue;
            }
            const bool coarse = it->detail == CarDetail::Far;
            drawRange(cmd, coarse ? model.farBody : model.body);
            for (std::size_t w = 0; w < 4 && !coarse; ++w) {
                push.model = car.wheels[w];
                pushObject(cmd, push);
                drawRange(cmd, model.wheel[w / 2]);
            }
        }
    }
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, tracer_->waterPipeline());
    ObjectPush road;
    road.params2.x = tracer_->raysPerPixel();
    pushObject(cmd, road);
    for (const std::size_t i : wetChunks_) {
        const DrawChunk& chunk = chunks_[i];
        const Vec3 nearest = maxPerAxis(chunk.bounds.lo, minPerAxis(input.camera.position, chunk.bounds.hi));
        if (views_[mainView_].frustum.intersects(chunk.bounds) && distance(nearest, input.camera.position) < RayTracer::kWaterReach) drawRange(cmd, levelOfDetail(chunk, input.camera.position, 1.0f));
    }
    tracer_->end(cmd);
}

void Renderer::recordDepth(VkCommandBuffer cmd, const FrameInput& input) {
    barrier(cmd, depthSamples_, use::kDiscard, use::kDepthWrite);
    barrier(cmd, depth_, use::kDiscard, kDepthResolve);
    const Target depth{depthSamples_.view, VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL, true, depth_.view};
    beginRendering(cmd, swapchain_.extent(), {}, &depth);
    bindScene(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, mainView_);
    const VkDeviceSize zero = 0;
    vkCmdBindVertexBuffers(cmd, 0, 1, &vertices_.handle, &zero);
    vkCmdBindIndexBuffer(cmd, indices_.handle, 0, VK_INDEX_TYPE_UINT32);
    for (const auto& [index, detail] : visibleCars_) drawCar(cmd, depthCar_, input, index, detail);
    drawWorld(cmd, PassKind::Depth, depthPipelines_, views_[mainView_].frustum, input.camera.position, 1.0f);
    drawSea(cmd, seaDepth_);
    vkCmdEndRendering(cmd);
    barrier(cmd, depth_, kDepthResolve, use::kDepthRead);
    barrier(cmd, depthSamples_, use::kDepthWrite, use::kDepthWrite);
}

void Renderer::recordOcclusion(VkCommandBuffer cmd) {
    const auto run = [&](VkPipeline pipeline, VkDescriptorSet set, const Image& target) {
        barrier(cmd, target, use::kDiscard, use::kStorage);
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pipeline);
        bindPass(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, set);
        vkCmdDispatch(cmd, (target.desc.width + 7) / 8, (target.desc.height + 7) / 8, 1);
        barrier(cmd, target, use::kStorage, use::kSampled);
    };
    bindScene(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, mainView_);
    run(occlusion_, occlusionSet_, ambientRaw_);
    run(blur_, blurSet_, ambient_);
}

void Renderer::recordSkids(VkCommandBuffer cmd, Frame&, const FrameInput& input) {
    barrier(cmd, trackMask_, use::kDiscard, use::kColorWrite);
    barrier(cmd, ripples_, use::kDiscard, use::kColorWrite);
    const std::array colors{Target{trackMask_.view, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, true, {}}, Target{ripples_.view, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, true, {}}};
    const Target depth{depth_.view, use::kDepthRead.layout, false, {}};
    beginRendering(cmd, swapchain_.extent(), colors, &depth);
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, skidPipeline_);
    bindScene(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, mainView_);
    const VkDeviceSize zero = 0;
    vkCmdBindVertexBuffers(cmd, 0, 1, &skidVertices_.handle, &zero);
    vkCmdBindIndexBuffer(cmd, skidIndices_.handle, 0, VK_INDEX_TYPE_UINT32);
    ObjectPush push;
    push.params = {input.skids.head, input.skids.capacity, 0, 0};
    pushObject(cmd, push);
    for (const SkidView::Block& block : input.skids.blocks) {
        if (block.count == 0 || !views_[mainView_].frustum.intersects(block.bounds)) continue;
        const Vec3 nearest = maxPerAxis(block.bounds.lo, minPerAxis(input.camera.position, block.bounds.hi));
        if (distance(nearest, input.camera.position) > 220) continue;
        drawRange(cmd, {block.firstSegment * 6, block.count * 6});
    }
    if (firstFrame_) {
        // The pipeline runs idle with an empty output area: otherwise the driver would finish building it at the first wheelspin.
        const VkRect2D nothing{};
        vkCmdSetScissor(cmd, 0, 1, &nothing);
        drawRange(cmd, {0, 6});
    }
    vkCmdEndRendering(cmd);
    barrier(cmd, trackMask_, use::kColorWrite, use::kSampled);
    barrier(cmd, ripples_, use::kColorWrite, use::kSampled);
}

void Renderer::recordMain(VkCommandBuffer cmd, const FrameInput& input) {
    barrier(cmd, hdrSamples_, use::kDiscard, use::kColorWrite);
    const std::array colors{Target{hdrSamples_.view, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, true, {}}};
    const Target depth{depthSamples_.view, VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL, false, {}};
    beginRendering(cmd, swapchain_.extent(), colors, &depth);
    bindScene(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, mainView_);
    drawWorld(cmd, PassKind::Main, mainPipelines_, views_[mainView_].frustum, input.camera.position, 1.0f);
    for (const auto& [index, detail] : visibleCars_) drawCar(cmd, mainCar_, input, index, detail);
    drawSea(cmd, sea_);
    drawFullscreen(cmd, sky_);
    // Glass from the farthest car to the nearest, inner faces before outer ones.
    for (const auto& [index, detail] : visibleCars_) {
        const CarPose& car = input.cars[index];
        ObjectPush push;
        push.model = car.body;
        push.params.w = float(index);
        for (const VkPipeline pipeline : {carGlassInner_, carGlass_}) {
            vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline);
            pushObject(cmd, push);
            drawRange(cmd, carModels_[car.model].glass);
        }
    }
    vkCmdEndRendering(cmd);
    barrier(cmd, hdrSamples_, use::kColorWrite, use::kSampled);

    barrier(cmd, hdr_, use::kDiscard, use::kColorWrite);
    const std::array resolved{Target{hdr_.view, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, true, {}}};
    beginRendering(cmd, swapchain_.extent(), resolved, nullptr);
    bindPass(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, resolveSet_);
    drawFullscreen(cmd, resolve_);
    vkCmdEndRendering(cmd);
}

void Renderer::recordParticles(VkCommandBuffer cmd, Frame& frame, const FrameInput& input) {
    // The first frame draws one zero-sized particle: the pipeline is ready before the start.
    const ParticleInstance idle{};
    const std::span<const ParticleInstance> particles = input.particles.empty() && firstFrame_ ? std::span(&idle, 1) : input.particles;
    if (particles.empty()) return;
    const VkDeviceSize offset = pushUpload(frame, particles.data(), particles.size_bytes(), sizeof(ParticleInstance));
    barrier(cmd, hdr_, use::kColorWrite, use::kColorWrite);
    const std::array colors{Target{hdr_.view, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, false, {}}};
    const Target depth{depth_.view, use::kDepthRead.layout, false, {}};
    beginRendering(cmd, swapchain_.extent(), colors, &depth);
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, particlePipeline_);
    bindScene(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, mainView_);
    bindPass(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, frame.particleSet);
    ObjectPush push;
    push.params = {float(offset / sizeof(ParticleInstance)), 1.0f, 0, 0};
    pushObject(cmd, push);
    vkCmdDraw(cmd, 6, std::uint32_t(particles.size()), 0, 0);
    ++drawCount_;
    vkCmdEndRendering(cmd);
}

void Renderer::recordPost(VkCommandBuffer cmd, const FrameInput& input) {
    barrier(cmd, hdr_, use::kColorWrite, use::kSampled);
    const auto run = [&](VkPipeline pipeline, VkDescriptorSet set, const Image& target, float option) {
        barrier(cmd, target, use::kDiscard, use::kStorage);
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pipeline);
        bindPass(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, set);
        const Vec4 push{option, 0, 0, 0};
        vkCmdPushConstants(cmd, pipelines_.layout(), kAllStages, 0, sizeof(push), &push);
        vkCmdDispatch(cmd, (target.desc.width + 7) / 8, (target.desc.height + 7) / 8, 1);
        barrier(cmd, target, use::kStorage, use::kSampled);
    };
    for (std::uint32_t i = 0; i < kBloomLevels; ++i) run(bloomDownPipeline_, bloomDownSets_[i], bloomDown_[i], i == 0 ? 1.0f : 0.0f);

    bindScene(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, mainView_);
    bindPass(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, adaptSet_);
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, adapt_);
    ObjectPush push;
    push.params = {input.deltaTime, exposureReset_ ? 1.0f : 0.0f, 0.205f, 0};
    pushObject(cmd, push);
    memoryBarrier(cmd, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_SHADER_STORAGE_READ_BIT, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                  VK_ACCESS_2_SHADER_STORAGE_READ_BIT | VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
    vkCmdDispatch(cmd, 1, 1, 1);
    memoryBarrier(cmd, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_SHADER_STORAGE_READ_BIT);
    exposureReset_ = false;

    for (std::uint32_t i = kBloomLevels - 1; i-- > 0;) run(bloomUpPipeline_, bloomUpSets_[i], bloomUp_[i], 0.62f);

    barrier(cmd, display_, use::kDiscard, use::kColorWrite);
    const std::array colors{Target{display_.view, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, true, {}}};
    beginRendering(cmd, swapchain_.extent(), colors, nullptr);
    bindScene(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, mainView_);
    bindPass(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, compositeSet_);
    drawFullscreen(cmd, composite_);
    vkCmdEndRendering(cmd);
    barrier(cmd, display_, use::kColorWrite, use::kSampled);
}

void Renderer::recordOutput(VkCommandBuffer cmd, Frame& frame, const FrameInput& input, std::uint32_t imageIndex) {
    const VkImage image = swapchain_.image(imageIndex);
    barrier(cmd, image, VK_IMAGE_ASPECT_COLOR_BIT, use::kAcquired, use::kColorWrite);
    const std::array colors{Target{swapchain_.view(imageIndex), VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, true, {}}};
    beginRendering(cmd, swapchain_.extent(), colors, nullptr);
    bindPass(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, fxaaSet_);
    drawFullscreen(cmd, fxaa_);
    if (!input.hud.empty()) {
        const VkDeviceSize offset = pushUpload(frame, input.hud.data(), input.hud.size_bytes(), sizeof(HudItem));
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, hudPipeline_);
        bindPass(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, frame.hudSet);
        const Vec4 push{float(stats_.width), float(stats_.height), float(offset / sizeof(HudItem)), 0};
        vkCmdPushConstants(cmd, pipelines_.layout(), kAllStages, 0, sizeof(push), &push);
        vkCmdDraw(cmd, 6, std::uint32_t(input.hud.size()), 0, 0);
        ++drawCount_;
    }
    vkCmdEndRendering(cmd);
    if (screenshotPath_ && swapchain_.canCopyFrom()) recordScreenshot(cmd, imageIndex);
    else barrier(cmd, image, VK_IMAGE_ASPECT_COLOR_BIT, use::kColorWrite, use::kPresent);
}

// ---------------------------------------------------------------- screenshot

void Renderer::recordScreenshot(VkCommandBuffer cmd, std::uint32_t imageIndex) {
    const VkExtent2D e = swapchain_.extent();
    const VkDeviceSize size = VkDeviceSize(e.width) * e.height * 4;
    if (screenshotBuffer_.size < size) {
        device_.destroy(screenshotBuffer_);
        screenshotBuffer_ = device_.createBuffer(size, VK_BUFFER_USAGE_TRANSFER_DST_BIT, true, "Screenshot");
    }
    const VkImage image = swapchain_.image(imageIndex);
    barrier(cmd, image, VK_IMAGE_ASPECT_COLOR_BIT, use::kColorWrite, use::kCopySource);
    VkBufferImageCopy region{};
    region.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
    region.imageExtent = {e.width, e.height, 1};
    vkCmdCopyImageToBuffer(cmd, image, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, screenshotBuffer_.handle, 1, &region);
    memoryBarrier(cmd, VK_PIPELINE_STAGE_2_ALL_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_2_HOST_BIT, VK_ACCESS_2_HOST_READ_BIT);
    barrier(cmd, image, VK_IMAGE_ASPECT_COLOR_BIT, use::kCopySource, use::kPresent);
    screenshotPending_ = std::move(*screenshotPath_);
    screenshotPath_.reset();
}

void Renderer::saveScreenshot() {
    device_.waitIdle();
    const VkExtent2D e = swapchain_.extent();
    const bool blueFirst = swapchain_.format() == VK_FORMAT_B8G8R8A8_UNORM;
    const std::uint32_t stride = (e.width * 3 + 3) / 4 * 4, pixels = stride * e.height, total = 54 + pixels;
    std::vector<std::uint8_t> out(total);
    const auto put32 = [&](std::size_t at, std::uint32_t v) { std::memcpy(out.data() + at, &v, 4); };
    out[0] = 'B';
    out[1] = 'M';
    put32(2, total);
    put32(10, 54);
    put32(14, 40);
    put32(18, e.width);
    put32(22, e.height);
    out[26] = 1;
    out[28] = 24;
    put32(34, pixels);
    // Mapped memory is not cached: reading it byte by byte would take a second.
    std::vector<std::uint8_t> copy(std::size_t(e.width) * e.height * 4);
    std::memcpy(copy.data(), screenshotBuffer_.memory.mapped, copy.size());
    for (std::uint32_t y = 0; y < e.height; ++y)
        for (std::uint32_t x = 0; x < e.width; ++x) {
            const std::uint8_t* p = copy.data() + (std::size_t(y) * e.width + x) * 4;
            std::uint8_t* q = out.data() + 54 + std::size_t(e.height - 1 - y) * stride + x * 3;
            q[0] = p[blueFirst ? 0 : 2];
            q[1] = p[1];
            q[2] = p[blueFirst ? 2 : 0];
        }
    std::ofstream(screenshotPending_, std::ios::binary).write(reinterpret_cast<const char*>(out.data()), std::streamsize(out.size()));
    log::info("Screenshot: {}", screenshotPending_.string());
    screenshotPending_.clear();
}

// ---------------------------------------------------------------- whole frame

bool Renderer::render(const FrameInput& input) {
    if (tracer_ && device_.simulatedDefect() == "device-lost" && ++tracedFrames_ == 240) throw DeviceLost("Simulated: the graphics device was lost");
    if (swapchainDirty_ || !targetsReady_) {
        if (!recreateSwapchain()) return false;
    }
    Frame& frame = frames_[frameIndex_];
    const auto waitStart = std::chrono::steady_clock::now();
    check(vkWaitForFences(device_.handle(), 1, &frame.fence, VK_TRUE, UINT64_MAX), "Waiting for the frame");
    readTimestamps(frame);
    std::uint32_t imageIndex = 0;
    const VkResult acquired = swapchain_.acquire(frame.acquired, imageIndex);
    stats_.waitMs = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - waitStart).count();
    if (acquired == VK_ERROR_OUT_OF_DATE_KHR) {
        swapchainDirty_ = true;
        return false;
    }
    if (acquired != VK_SUBOPTIMAL_KHR) check(acquired, "Acquiring an image");
    check(vkResetFences(device_.handle(), 1, &frame.fence), "Resetting a fence");
    check(vkResetCommandPool(device_.handle(), frame.pool, 0), "Resetting commands");

    frame.used = 0;
    views_.clear();
    drawCount_ = triangleCount_ = 0;
    const VkExtent2D extent = swapchain_.extent();
    const float aspect = float(extent.width) / float(extent.height), tanY = std::tan(input.camera.fovY / 2);
    const Mat4 projection = perspectiveReversedInfinite(input.camera.fovY, aspect, kNearPlane);
    const Mat4 viewProj = projection * viewMatrix(input.camera.position, input.camera.forward, input.camera.up);
    mainView_ = addView(frame, makeView(viewProj, input.camera.position, input.camera.forward, input.camera.up, tanY, aspect, extent, false));

    // After a restart or a camera cut nothing of the old picture is reused.
    if (input.generation != seenGeneration_) {
        seenGeneration_ = input.generation;
        exposureReset_ = true;
        if (probes_) probes_->forget();
    }
    visibleCars_.clear();
    for (std::size_t i = 0; i < std::min(input.cars.size(), std::size_t(kMaxCars)); ++i)
        if (views_[mainView_].frustum.intersects(worldBounds(input.cars[i], carModels_[input.cars[i].model])))
            visibleCars_.push_back({i, distance(input.cars[i].body.col[3].xyz(), input.camera.position) < kCarDetailDistance ? CarDetail::Full : CarDetail::Far});
    std::ranges::sort(visibleCars_, std::greater{}, [&](const VisibleCar& c) { return distance(input.cars[c.index].body.col[3].xyz(), input.camera.position); });
    if (tracer_) {
        traceView_ = addView(frame, makeView(viewProj, input.camera.position, input.camera.forward, input.camera.up, tanY, aspect, tracer_->extent(), false));
        placeInstances(input);
    } else {
        planReflections(frame, input);
    }

    FrameData data;
    fillFrameData(input, data);
    if (mirrorWeight_ > 0) {
        const Mat4 flip = reflection(data.mirrorPlane);
        const Mat4 mirrored = viewProj * flip;
        data.mirrorViewProj = mirrored;
        ViewData view = makeView(mirrored, transformPoint(flip, input.camera.position), transformVector(flip, input.camera.forward), transformVector(flip, input.camera.up), tanY, aspect,
                                 mirror_.extent(), true);
        view.clipPlane = data.mirrorPlane;
        view.clipPlane.w += 0.02f;
        mirrorView_ = addView(frame, view);
    }
    frameDataOffset_ = std::uint32_t(pushUpload(frame, &data, sizeof(data), 256));

    const VkCommandBuffer cmd = frame.cmd;
    VkCommandBufferBeginInfo begin{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
    begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    check(vkBeginCommandBuffer(cmd, &begin), "Beginning the frame");
    if (device_.timestampsSupported()) vkCmdResetQueryPool(cmd, frame.queries, 0, kTimestamps);

    // New mark segments; whatever does not fit into the frame buffer moves to the next frame.
    pendingSkids_.insert(pendingSkids_.end(), input.skids.dirty.begin(), input.skids.dirty.end());
    if (!pendingSkids_.empty() && !input.skids.vertices.empty()) {
        std::vector<VkBufferCopy> copies;
        VkDeviceSize budget = 6u << 20;
        std::vector<std::pair<std::uint32_t, std::uint32_t>> rest;
        for (const auto& [first, count] : pendingSkids_) {
            constexpr VkDeviceSize segment = 4 * sizeof(SkidVertex);
            const auto now = std::uint32_t(std::min<VkDeviceSize>(count, budget / segment));
            if (now > 0) {
                const VkDeviceSize source = pushUpload(frame, &input.skids.vertices[std::size_t(first) * 4], now * segment, 16);
                copies.push_back({source, first * segment, now * segment});
                budget -= now * segment;
            }
            if (now < count) rest.emplace_back(first + now, count - now);
        }
        pendingSkids_ = std::move(rest);
        if (!copies.empty()) {
            memoryBarrier(cmd, VK_PIPELINE_STAGE_2_VERTEX_INPUT_BIT, VK_ACCESS_2_VERTEX_ATTRIBUTE_READ_BIT, VK_PIPELINE_STAGE_2_ALL_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT);
            vkCmdCopyBuffer(cmd, frame.upload.handle, skidVertices_.handle, std::uint32_t(copies.size()), copies.data());
            memoryBarrier(cmd, VK_PIPELINE_STAGE_2_ALL_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_2_VERTEX_INPUT_BIT, VK_ACCESS_2_VERTEX_ATTRIBUTE_READ_BIT);
        }
    }

    const auto passDone = [&](GpuPass pass) { timestamp(cmd, std::uint32_t(pass) + 1); };
    timestamp(cmd, 0);
    recordShadows(cmd, input);
    passDone(GpuPass::Shadows);
    if (tracer_) tracer_->recordStructure(cmd, frameIndex_);
    passDone(GpuPass::Structures);
    recordDepth(cmd, input);
    recordOcclusion(cmd);
    recordSkids(cmd, frame, input);
    passDone(GpuPass::Depth);
    if (tracer_) {
        recordTracing(cmd, input);
    } else {
        recordProbes(cmd, input);
        recordMirror(cmd, input);
    }
    passDone(GpuPass::Reflections);
    recordMain(cmd, input);
    recordParticles(cmd, frame, input);
    passDone(GpuPass::Scene);
    recordPost(cmd, input);
    recordOutput(cmd, frame, input, imageIndex);
    passDone(GpuPass::Post);
    frame.queriesWritten = true;
    check(vkEndCommandBuffer(cmd), "Ending the frame");

    const VkResult presented = swapchain_.submit(cmd, frame.acquired, frame.fence, imageIndex);
    if (presented == VK_ERROR_OUT_OF_DATE_KHR || presented == VK_SUBOPTIMAL_KHR || acquired == VK_SUBOPTIMAL_KHR) swapchainDirty_ = true;
    else check(presented, "Presenting the frame");

    stats_.draws = drawCount_;
    stats_.triangles = triangleCount_;
    stats_.probeFaces = tracer_ ? 0 : std::uint32_t(probePlan_.size());
    stats_.mirror = mirrorWeight_ > 0;
    stats_.rayTraced = tracer_ != nullptr;
    stats_.tracedWidth = tracer_ ? tracer_->extent().width : 0;
    stats_.tracedHeight = tracer_ ? tracer_->extent().height : 0;
    stats_.instances = tracer_ ? tracer_->instanceCount() : 0;
    if (!screenshotPending_.empty()) saveScreenshot();
    frameIndex_ = (frameIndex_ + 1) % kFramesInFlight;
    firstFrame_ = false;
    return true;
}

}  // namespace kromka::gfx
