// Frame renderer: shadows, reflections, opaque scene, transparency, post-processing and interface.
#pragma once

#include <array>
#include <filesystem>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "gfx/pipeline.hpp"
#include "gfx/ray_tracer.hpp"
#include "gfx/reflection_probes.hpp"
#include "gfx/rt_support.hpp"
#include "gfx/scene_textures.hpp"
#include "gfx/shader_types.hpp"
#include "gfx/swapchain.hpp"

namespace kromka::gfx {

// Capacity of the mark ring buffer in segments: two laps of four cars with rubber, wet prints and wakes.
inline constexpr std::uint32_t kSkidCapacity = 131072;

struct RenderSettings {
    int shadowQuality{1};      // 0 — 1024, 1 — 2048, 2 — 4096
    int reflectionFaces{3};    // raster mode: cube map faces per frame over all cars: 1, 2, 3 or 6
    RayTracingRequest rayTracing{RayTracingRequest::Auto};
    int traceQuality{2};       // resolution of the traced reflections: 0 — half, 1 — three quarters, 2 — full
    bool vsync{true};
    int samples{4};            // MSAA
    std::uint32_t materialSize{1024}, skySize{1024}, probeSize{512};
    friend bool operator==(const RenderSettings&, const RenderSettings&) = default;
};

struct Camera {
    Vec3 position;
    Vec3 forward{0, 0, -1};
    Vec3 up{0, 1, 0};
    float fovY{radians(58.0f)};
};

struct CarPose {
    std::uint32_t model{};                    // number in WorldData::cars
    Mat4 body;
    std::array<Mat4, 4> wheels, hubs;
    std::array<float, 4> wheelBlur{};         // rad that the wheel turns around its own axis during the exposure of a frame
    Mat4 steeringWheel;
    float brake{}, reverse{}, headlights{};  // 0..1
    std::array<Vec4, 4> contacts{};          // point and pressure
    Vec4 footprint{0.72f, -1.88f, 2.08f, -0.30f};  // contact shadow: half-width, nose, tail, height of the floor
    float skyVisibility{1};
    std::uint32_t generation{};               // changes with a teleport: the cube map is captured anew
};

// Ring buffer of marks: the renderer copies only changed segments to the GPU.
struct SkidView {
    struct Block {
        std::uint32_t firstSegment{}, count{};
        Aabb bounds;
    };
    std::span<const SkidVertex> vertices;  // four per segment
    std::span<const std::pair<std::uint32_t, std::uint32_t>> dirty;  // segments: first, count
    std::span<const Block> blocks;
    float head{};      // number of the last segment
    float capacity{};
};

struct FrameInput {
    double time{};
    float deltaTime{};
    Camera camera;
    std::span<const CarPose> cars;  // the first one belongs to the player
    SkidView skids;
    std::span<const ParticleInstance> particles;  // from far to near
    std::span<const HudItem> hud;
    std::uint32_t generation{};     // restart or camera cut: exposure and reflections start afresh
    int startLights{};              // 0 is dark, 1 to 3 pairs in red during the countdown, -1 is green
};

enum class GpuPass : std::uint8_t { Shadows, Structures, Depth, Reflections, Scene, Post, Count };

struct FrameStats {
    std::array<float, std::size_t(GpuPass::Count)> passMs{};
    float gpuMs{};                   // the whole frame
    float pass(GpuPass p) const { return passMs[std::size_t(p)]; }
    bool gpuTimesValid{};
    float waitMs{};                  // time spent waiting for the GPU and presentation inside render()
    std::uint32_t draws{}, triangles{};
    std::uint32_t width{}, height{};
    std::uint32_t probeFaces{};      // raster mode: cube map faces drawn in this frame
    bool mirror{};                   // raster mode: the mirrored view of a pool was drawn
    bool rayTraced{};                // reflections of this frame come from hardware ray queries
    std::uint32_t tracedWidth{}, tracedHeight{};  // internal resolution of the traced reflections
    std::uint32_t instances{};       // in the top-level acceleration structure
};

class Renderer {
public:
    // The swapchain belongs to the caller: the splash stays on the screen until the first frame.
    Renderer(Device& device, Swapchain& swapchain, const WorldData& world, const RenderSettings& settings, std::uint32_t width, std::uint32_t height, std::filesystem::path shaders);
    ~Renderer();
    Renderer(const Renderer&) = delete;
    Renderer& operator=(const Renderer&) = delete;

    // Returns false when the frame was skipped (minimised window or a swapchain being recreated).
    bool render(const FrameInput& input);
    void resize(std::uint32_t width, std::uint32_t height);
    void applySettings(const RenderSettings& settings);
    const RenderSettings& settings() const { return settings_; }
    const FrameStats& stats() const { return stats_; }
    // Reflection mode that is really in use, and why it differs from the requested one.
    bool rayTraced() const { return tracer_ != nullptr; }
    const std::string& rayTracingNote() const { return rayTracingNote_; }
    const Swapchain& swapchain() const { return swapchain_; }
    VkExtent2D extent() const { return swapchain_.extent(); }
    void requestScreenshot(std::filesystem::path path) { screenshotPath_ = std::move(path); }

private:
    static constexpr std::uint32_t kFramesInFlight = 2;
    static constexpr std::uint32_t kBloomLevels = 6;
    static constexpr VkDeviceSize kUploadSize = 16ull << 20;
    static constexpr std::uint32_t kTimestamps = std::uint32_t(GpuPass::Count) + 1;
    static constexpr float kCarDetailDistance = 26;  // m, beyond it cars use the simplified body

    struct Frame {
        VkCommandPool pool{};
        VkCommandBuffer cmd{};
        VkFence fence{};
        VkSemaphore acquired{};
        VkQueryPool queries{};
        bool queriesWritten{};
        Buffer upload;
        VkDeviceSize used{};
        VkDescriptorSet sceneSet{}, hudSet{}, particleSet{};
    };
    enum class PassKind : std::uint8_t { Shadow, Depth, Main, Lite };
    struct WorldPipelines {
        VkPipeline ground{}, terrain{}, prop{}, cutout{}, foliage{}, impostor{};
    };
    struct Target {
        VkImageView view{};
        VkImageLayout layout{};
        bool clear{};
        VkImageView resolve{};
    };

    // Creation
    void createFrames();
    void createStaticBuffers(const WorldData& world);
    void createPipelines();
    void createShadowMap();
    void createTargets();
    void destroyTargets();
    void selectReflections();  // creates the resources of the chosen reflection mode and only them
    void writeSceneSets();
    bool recreateSwapchain();

    // Frame
    VkDeviceSize pushUpload(Frame& frame, const void* data, VkDeviceSize size, VkDeviceSize alignment);
    std::uint32_t addView(Frame& frame, const ViewData& view);
    void fillFrameData(const FrameInput& input, FrameData& data);
    void recordShadows(VkCommandBuffer cmd, const FrameInput& input);
    void planReflections(Frame& frame, const FrameInput& input);
    void recordProbes(VkCommandBuffer cmd, const FrameInput& input);
    void recordMirror(VkCommandBuffer cmd, const FrameInput& input);
    void placeInstances(const FrameInput& input);
    void recordTracing(VkCommandBuffer cmd, const FrameInput& input);
    void recordDepth(VkCommandBuffer cmd, const FrameInput& input);
    void recordOcclusion(VkCommandBuffer cmd);
    void recordSkids(VkCommandBuffer cmd, Frame& frame, const FrameInput& input);
    void recordMain(VkCommandBuffer cmd, const FrameInput& input);
    void recordParticles(VkCommandBuffer cmd, Frame& frame, const FrameInput& input);
    void recordPost(VkCommandBuffer cmd, const FrameInput& input);
    void recordOutput(VkCommandBuffer cmd, Frame& frame, const FrameInput& input, std::uint32_t imageIndex);
    void recordScreenshot(VkCommandBuffer cmd, std::uint32_t imageIndex);
    void saveScreenshot();

    void bindScene(VkCommandBuffer cmd, VkPipelineBindPoint point, std::uint32_t viewIndex);
    void bindPass(VkCommandBuffer cmd, VkPipelineBindPoint point, VkDescriptorSet set) const;
    void pushObject(VkCommandBuffer cmd, const ObjectPush& push) const;
    void beginRendering(VkCommandBuffer cmd, VkExtent2D extent, std::span<const Target> colors, const Target* depth, bool mirrored = false) const;
    void drawWorld(VkCommandBuffer cmd, PassKind kind, const WorldPipelines& pipelines, const Frustum& frustum, const Vec3& eye, float detail);
    void drawPlants(VkCommandBuffer cmd, PassKind kind, const WorldPipelines& pipelines, const Frustum& frustum, const Vec3& eye, float detail);
    enum class CarDetail : std::uint8_t { Full, Exterior, Far };  // with the cabin, without it, simplified body
    void drawCar(VkCommandBuffer cmd, VkPipeline pipeline, const FrameInput& input, std::size_t index, CarDetail detail);
    void drawReflectedCar(VkCommandBuffer cmd, const FrameInput& input, std::size_t index, CarDetail detail);  // for cube maps and the mirrored view
    // Triangles of a chunk at the level of detail that suits its distance; empty beyond its range.
    static MeshRange levelOfDetail(const DrawChunk& chunk, const Vec3& eye, float detail);
    static Aabb worldBounds(const CarPose& car, const CarModel& model);
    void drawSea(VkCommandBuffer cmd, VkPipeline pipeline);
    void drawFullscreen(VkCommandBuffer cmd, VkPipeline pipeline) const;
    void drawRange(VkCommandBuffer cmd, const MeshRange& range, std::uint32_t instances = 1, std::uint32_t firstInstance = 0);
    void timestamp(VkCommandBuffer cmd, std::uint32_t index) const;
    void readTimestamps(Frame& frame);

    static_assert(kFramesInFlight == RayTracer::kFrames);

    Device& device_;
    RenderSettings settings_;
    Swapchain& swapchain_;
    const WorldData& world_;
    PipelineLibrary pipelines_;
    Samplers samplers_;
    SceneTextures textures_;
    std::array<Frame, kFramesInFlight> frames_;
    std::uint32_t frameIndex_{};
    std::uint32_t requestedWidth_{}, requestedHeight_{};
    bool swapchainDirty_{};

    // Immutable world geometry
    std::vector<DrawChunk> chunks_;
    std::vector<std::size_t> wetChunks_;  // pieces of road with standing water
    std::vector<PlantSpecies> species_;
    std::vector<PlantCell> cells_;
    std::vector<StaticLight> lights_;
    std::array<CarModel, kCarCount> carModels_;
    std::vector<WaterPlane> waterPlanes_;
    std::vector<float> waterFrom_;
    Vec3 sunDirection_;
    std::uint32_t profileWidth_{};
    float lapLength_{};
    Buffer vertices_, indices_, instances_, materials_, skidVertices_, skidIndices_;

    // Images
    VkSampleCountFlagBits samples_{VK_SAMPLE_COUNT_4_BIT};
    Image shadowMap_;
    std::array<VkImageView, kCascadeCount> shadowViews_{};
    std::unique_ptr<ReflectionProbes> probes_;  // raster mode
    std::unique_ptr<RayTracer> tracer_;         // ray-traced mode
    std::uint32_t seenGeneration_{~0u};
    Image hdrSamples_, depthSamples_, hdr_, depth_, ambient_, ambientRaw_, trackMask_, ripples_, mirror_, mirrorDepth_, display_;
    VkImageView mirrorTarget_{};
    std::array<Image, kBloomLevels> bloomDown_, bloomUp_;
    bool targetsReady_{};
    bool exposureReset_{true}, firstFrame_{true};

    // Pass sets
    VkDescriptorSet occlusionSet_{}, blurSet_{}, resolveSet_{}, adaptSet_{}, compositeSet_{}, fxaaSet_{};
    std::array<VkDescriptorSet, kBloomLevels> bloomDownSets_{}, bloomUpSets_{};

    // Pipelines
    WorldPipelines shadowPipelines_, depthPipelines_, mainPipelines_, litePipelines_;
    VkPipeline shadowCar_{}, depthCar_{}, mainCar_{}, liteCar_{}, liteGlass_{}, carGlass_{}, carGlassInner_{};
    std::array<VkPipeline, 8> depthWheel_{};  // depth of a spinning wheel, one pipeline per sample of a pixel
    VkPipeline sky_{}, skyLite_{}, sea_{}, seaDepth_{}, seaLite_{}, skidPipeline_{}, particlePipeline_{};
    VkPipeline occlusion_{}, blur_{}, resolve_{}, bloomDownPipeline_{}, bloomUpPipeline_{}, adapt_{}, composite_{}, fxaa_{}, hudPipeline_{};

    // State of the current frame
    struct ViewInfo {
        std::uint32_t offset{};
        Frustum frustum;
        Vec3 eye;
    };
    std::vector<ViewInfo> views_;
    struct VisibleCar {
        std::size_t index{};
        CarDetail detail{};
    };
    std::vector<VisibleCar> visibleCars_;  // from the farthest to the nearest
    std::uint32_t frameDataOffset_{};
    std::array<std::uint32_t, kCascadeCount> cascadeViews_{};
    std::span<const ReflectionProbes::Face> probePlan_;
    std::vector<std::uint32_t> probeViews_;
    std::uint32_t mainView_{}, mirrorView_{}, traceView_{};
    float mirrorWeight_{};
    std::vector<std::pair<std::uint32_t, std::uint32_t>> pendingSkids_;
    FrameStats stats_;
    std::string rayTracingNote_;
    std::uint32_t tracedFrames_{};
    std::uint32_t drawCount_{}, triangleCount_{};

    std::optional<std::filesystem::path> screenshotPath_;
    std::filesystem::path screenshotPending_;
    Buffer screenshotBuffer_;
};

}  // namespace kromka::gfx
