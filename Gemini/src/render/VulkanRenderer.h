#pragma once
// ============================================================================
// Costa Veloce — Hybrid Vulkan 1.3 HDR PBR + Optional KHR Hardware Ray Tracing
// Renderer & 100% English Post-Tonemap HUD Compositor
//
// Render Graph per frame (zero vkDeviceWaitIdle per frame, zero CPU readbacks):
// 1. 3-Cascade Stabilized Directional Sun Shadow Maps (2048/1024 D32F array, 4 cars)
// 2. Dynamic Car Environment Cubemap (256x256 RGBA16F, 6 faces, GGX mips 0..5,
//    includes rival cars & nearby props, excludes owner car & HUD)
// 3. Coplanar-Grouped Wet Asphalt Planar Reflection Pass (raster mode only;
//    half-res mirror camera + hardware clip plane, includes all 4 cars)
// 4. Main 4x MSAA Linear HDR Scene + Reflection Guide Buffer (PBR + clearcoat +
//    skid/wet-trail decals + depth-writing tinted cabin glass + particles)
// 4b.[When Hardware RT Active] Dynamic Per-Frame TLAS Update + Half-Res Inline
//    Ray Query Reflections (rt_reflections.comp) + Full-Res Bilateral/Temporal
//    Reconstruction & Energy-Conserving HDR Composite (rt_reconstruct.comp)
// 5. GPU Compute Auto-Exposure & 16-Tap Depth Solar Flare Occlusion (SSBO)
// 6. Multi-Scale Soft-Knee HDR Bloom Pyramid
// 7. Filmic Tonemap + Lens Flare Ghosts + Edge AA + Crisp Post-Tonemap Vulkan HUD
// ============================================================================

#include "render/VulkanContext.h"
#include "render/VectorFont.h"
#include "render/ProceduralTextures.h"
#include "core/Track.h"
#include "core/CarMesh.h"
#include "core/RaceSession.h"
#include "core/Camera.h"
#include "core/EffectsSystem.h"
#include <string>
#include <vector>
#include <array>

namespace cv {

struct GraphicsSettings {
    uint32_t shadowMapSize        = 2048;        // Toggle 2048 / 1024 via F4
    int      cubemapFacesPerFrame = 2;           // Cycle 1 / 2 / 6 via F5
    RtMode   requestedRtMode      = RtMode::Auto;// Cycle AUTO / ON / OFF via F6 or Pause Menu
};

struct FrameTelemetry {
    float fps                  = 0.0f;
    float frameTimeMs          = 0.0f;
    bool  showF3Diag           = false;
    bool  benchmarkHud         = false;
    float benchmarkProgressSec = 0.0f;
    int   pauseMenuSelection   = 0; // 0 = Resume, 1 = Restart, 2 = Ray Tracing Mode, 3 = Quit
};

class VulkanRenderer {
public:
    static constexpr uint32_t kMaxFramesInFlight = 2;
    static constexpr uint32_t kCubemapSize       = 256;
    static constexpr uint32_t kCubemapMipLevels  = 6;
    static constexpr uint32_t kMaxTlasInstances  = 1536;

    VulkanRenderer() = default;
    ~VulkanRenderer();

    VulkanRenderer(const VulkanRenderer&) = delete;
    VulkanRenderer& operator=(const VulkanRenderer&) = delete;

    bool initialize(VulkanContext* ctx, const std::wstring& exeDir,
                    const Track& track,
                    const std::array<CarModelMeshes, static_cast<size_t>(CarArchetype::Count)>& carMeshes,
                    RtMode initialRtMode = RtMode::Auto);
    void shutdown();

    bool onResize(uint32_t width, uint32_t height, bool uncappedBenchmark);

    void cycleShadowQuality();
    void cycleReflectionBudget();
    void cycleRtMode(int direction = 1);
    void setRequestedRtMode(RtMode mode);

    const GraphicsSettings& settings() const { return settings_; }
    RtMode requestedRtMode() const { return settings_.requestedRtMode; }
    bool   effectiveRtActive() const;
    const char* activeReflectionPathLabel() const;
    std::string currentRtFallbackReason() const;
    VkExtent2D  internalRtExtent() const;
    float       lastAsUpdateGpuMs() const { return lastAsBuildGpuMs_; }
    float       lastRtReflectionsGpuMs() const { return lastRtTraceGpuMs_; }
    bool        hasValidRtGpuTimestamps() const { return rtGpuTimestampsValid_; }
    uint32_t    lastTlasInstanceCount() const { return lastTlasInstanceCount_; }

    // Force all 6 cubemap faces + RT temporal history clear + auto-exposure reset
    // on next frame (called on start, restart, camera cut, R reset, resize, RT toggle)
    void notifyTeleport() {
        forceFullEnvRefresh_ = true;
        rtResetHistory_      = true;
    }
    void notifyCameraCut() {
        rtResetHistory_ = true;
    }

    void renderFrame(float dt, float elapsedSeconds,
                     const Track& track,
                     const RaceSession& session,
                     const VehicleState* renderCars,
                     int carCount,
                     int focusCarIndex,
                     const Camera& camera,
                     const EffectsSystem& effects,
                     const FrameTelemetry& telemetry,
                     bool uncappedBenchmark,
                     const CarArchetype* overrideArchetypes = nullptr);

    // Saves the last presented swapchain image directly as .png or .bmp
    bool saveLastSwapchainImage(const std::wstring& outPath) const;
    bool saveLastSwapchainBmp(const std::wstring& bmpPath) const { return saveLastSwapchainImage(bmpPath); }

private:
    struct StaticGpuMesh {
        GpuBuffer vbo;
        GpuBuffer ibo;
        uint32_t  indexCount = 0;
        AABB      bounds;
    };

    struct StaticSectionGpu {
        AABB          bounds;
        StaticGpuMesh lod0;
        StaticGpuMesh lod1;
    };

    struct CarGpuModel {
        StaticGpuMesh bodyOpaque;
        StaticGpuMesh steeringWheel;
        StaticGpuMesh bodyGlass;
        StaticGpuMesh wheelRotating;
        StaticGpuMesh brakeCaliper;
        Vec3          steeringPivot{0.0f, 0.0f, 0.0f};
        Vec3          steeringAxis{0.0f, 0.0f, 1.0f};
    };

    // Static Bottom-Level Acceleration Structure entry (only populated when ctx_->rtDeviceReady())
    struct BlasEntry {
        VkAccelerationStructureKHR handle        = VK_NULL_HANDLE;
        VkDeviceAddress            deviceAddress = 0;
        uint32_t                   vertexOffset  = 0;
        uint32_t                   indexOffset   = 0;
        uint32_t                   primitiveCount= 0;
        AABB                       localBounds{};
    };

    struct CarBlasSet {
        int bodyOpaqueIdx    = -1;
        int bodyGlassIdx     = -1;
        int wheelRotatingIdx = -1;
        int brakeCaliperIdx  = -1;
    };

    struct FrameResources {
        VkCommandBuffer cmd               = VK_NULL_HANDLE;
        VkSemaphore     imageAvailableSem = VK_NULL_HANDLE;
        VkFence         inFlightFence     = VK_NULL_HANDLE;

        GpuBuffer       uboRing;            // 9 dynamic GlobalFrameUBO slices
        GpuBuffer       foliageInstanceBuf; // Culled LOD0 + LOD1 instances
        GpuBuffer       skidVertexBuf;
        GpuBuffer       particleInstanceBuf;
        GpuBuffer       uiVertexBuf;
        GpuBuffer       uiIndexBuf;

        // Per-frame dynamic TLAS & GPU timestamp resources (allocated ONLY when RT is initialized)
        VkAccelerationStructureKHR tlas            = VK_NULL_HANDLE;
        GpuBuffer                  tlasStorageBuf;
        GpuBuffer                  tlasScratchBuf;
        GpuBuffer                  tlasInstanceBuf;
        GpuBuffer                  rtInstanceMetaBuf;
        VkDescriptorSet            rtTraceSet      = VK_NULL_HANDLE;
        VkQueryPool                timestampPool   = VK_NULL_HANDLE;
        bool                       timestampsArmed = false;
    };

    bool uploadStaticMesh(const MeshData& src, StaticGpuMesh& outGpu);
    void destroyStaticMesh(StaticGpuMesh& m);
    bool uploadProceduralTexture(const ProceduralTexture2D& src, GpuImage& outImg);
    bool uploadFontTexture();

    bool createSamplers();
    bool createShadowResources();
    bool createCubemapResources();
    bool createResolutionDependentTargets();
    void destroyResolutionDependentTargets();
    bool createDescriptors();
    void updateDynamicTargetDescriptors();
    bool createPipelines(const std::wstring& shaderDir);
    void destroyPipelines();

    // Optional KHR Ray Tracing Lifecycle (strictly skipped when !ctx_->rtDeviceReady())
    bool initRayTracingSubsystem(
        const Track& track,
        const std::array<CarModelMeshes, static_cast<size_t>(CarArchetype::Count)>& carMeshes);
    void destroyRayTracingSubsystem();
    bool createRtResolutionTargets();
    void destroyRtResolutionTargets();
    void updateRtDescriptors();

    VkShaderModule loadShaderModule(const std::wstring& spvPath) const;

    void computeCascadedShadowMatrices(
        const Camera& cam, float aspect, const Vec3& sunDir,
        Mat4 outLightVP[3], Vec4& outSplits) const;

    void buildHudBatch(
        uint32_t screenW, uint32_t screenH,
        const Track& track,
        const RaceSession& session,
        const VehicleState* renderCars,
        int carCount,
        int focusCarIndex,
        const CarArchetype* archetypes,
        const EffectsSystem& effects,
        const FrameTelemetry& telemetry);

    VulkanContext*   ctx_             = nullptr;
    std::wstring     shaderDir_;
    GraphicsSettings settings_{};

    VectorFont       font_;
    UiBatch          uiBatch_;
    std::vector<Vec2> minimapNormPts_;
    Vec2             minimapWorldMin_{0, 0};
    Vec2             minimapWorldScale_{1, 1};

    // Samplers
    VkSampler        anisoRepeatSampler_ = VK_NULL_HANDLE;
    VkSampler        linearClampSampler_ = VK_NULL_HANDLE;
    VkSampler        shadowClampSampler_ = VK_NULL_HANDLE;
    VkSampler        cubemapMipSampler_  = VK_NULL_HANDLE;

    // Static Textures
    GpuImage         fontTexture_;
    std::array<GpuImage, 8> materialTextures_{};

    // Static Scene & 4 Distinct Vehicle Archetype Meshes
    std::vector<StaticSectionGpu> trackSectionsGpu_;
    std::vector<StaticSectionGpu> terrainChunksGpu_;
    StaticGpuMesh    startArchGpu_;
    StaticGpuMesh    seaGpu_;
    std::array<StaticSectionGpu, static_cast<size_t>(FoliageType::Count)> foliagePrototypesGpu_{};
    std::array<CarGpuModel, static_cast<size_t>(CarArchetype::Count)> carModelsGpu_{};
    GpuBuffer        skidStaticIbo_;

    // Shadow Cascades (3 layers)
    GpuImage         shadowCascadesImg_;
    VkImageView      shadowLayerViews_[3] = {VK_NULL_HANDLE, VK_NULL_HANDLE, VK_NULL_HANDLE};

    // Dynamic Car Environment Cubemap (256x256, 6 faces, 6 mips)
    GpuImage         carEnvCubeImg_;
    VkImageView      carEnvMip0CubeView_   = VK_NULL_HANDLE;
    VkImageView      carEnvFaceViews_[6]    = {};
    VkImageView      carEnvMipArrayViews_[kCubemapMipLevels] = {};
    GpuImage         carEnvDepthImg_;
    GpuImage         dummyCubeImg_;
    int              nextCubemapFaceCursor_ = 0;
    bool             forceFullEnvRefresh_   = true;

    // Resolution-dependent Targets (Planar Reflection, MSAA 4x HDR + Guide, 1x HDR + Guide + Depth, Bloom x3)
    GpuImage         planarReflColorImg_;
    GpuImage         planarReflDepthImg_;
    GpuImage         msaaColorImg_;
    GpuImage         msaaReflGuideImg_;
    GpuImage         msaaDepthImg_;
    GpuImage         hdrResolvedImg_;
    GpuImage         reflGuideResolvedImg_;
    GpuImage         depthResolvedImg_;
    GpuImage         bloomImgs_[3];

    // Persistent GPU Auto-Exposure & Depth-Occluded Flare State SSBO
    GpuBuffer        exposureFlareStateBuf_;

    // Descriptor Pool, Layouts & Sets
    VkDescriptorPool      descPool_             = VK_NULL_HANDLE;
    VkDescriptorSetLayout globalSetLayout_      = VK_NULL_HANDLE;
    VkDescriptorSetLayout prefilterSetLayout_   = VK_NULL_HANDLE;
    VkDescriptorSetLayout exposureSetLayout_    = VK_NULL_HANDLE;
    VkDescriptorSetLayout bloomSetLayout_       = VK_NULL_HANDLE;
    VkDescriptorSetLayout postSetLayout_        = VK_NULL_HANDLE;
    VkDescriptorSetLayout uiSetLayout_          = VK_NULL_HANDLE;

    VkDescriptorSet       globalSets_[kMaxFramesInFlight]     = {};
    VkDescriptorSet       reflGlobalSets_[kMaxFramesInFlight] = {};
    VkDescriptorSet       prefilterSets_[kCubemapMipLevels - 1] = {};
    VkDescriptorSet       exposureSet_          = VK_NULL_HANDLE;
    VkDescriptorSet       bloomSets_[3]         = {};
    VkDescriptorSet       postSet_              = VK_NULL_HANDLE;
    VkDescriptorSet       uiSet_                = VK_NULL_HANDLE;

    // Pipelines & Pipeline Layouts
    VkPipelineLayout      scenePipeLayout_      = VK_NULL_HANDLE;
    VkPipelineLayout      prefilterPipeLayout_  = VK_NULL_HANDLE;
    VkPipelineLayout      exposurePipeLayout_   = VK_NULL_HANDLE;
    VkPipelineLayout      bloomPipeLayout_      = VK_NULL_HANDLE;
    VkPipelineLayout      postPipeLayout_       = VK_NULL_HANDLE;
    VkPipelineLayout      uiPipeLayout_         = VK_NULL_HANDLE;

    VkPipeline            shadowPipe_           = VK_NULL_HANDLE;
    VkPipeline            shadowInstPipe_       = VK_NULL_HANDLE;
    VkPipeline            sceneMainPipe_        = VK_NULL_HANDLE;
    VkPipeline            sceneMainInstPipe_    = VK_NULL_HANDLE;
    VkPipeline            sceneReflPipe_        = VK_NULL_HANDLE;
    VkPipeline            sceneReflInstPipe_    = VK_NULL_HANDLE;
    VkPipeline            glassMainPipe_        = VK_NULL_HANDLE;
    VkPipeline            seaMainPipe_          = VK_NULL_HANDLE;
    VkPipeline            seaReflPipe_          = VK_NULL_HANDLE;
    VkPipeline            skyMainPipe_          = VK_NULL_HANDLE;
    VkPipeline            skyReflPipe_          = VK_NULL_HANDLE;
    VkPipeline            decalMainPipe_        = VK_NULL_HANDLE;
    VkPipeline            particleMainPipe_     = VK_NULL_HANDLE;
    VkPipeline            prefilterCompPipe_    = VK_NULL_HANDLE;
    VkPipeline            exposureCompPipe_     = VK_NULL_HANDLE;
    VkPipeline            bloomCompPipe_        = VK_NULL_HANDLE;
    VkPipeline            postPipe_             = VK_NULL_HANDLE;
    VkPipeline            uiPipe_               = VK_NULL_HANDLE;

    // Optional Hardware Ray Tracing State & Resources
    bool                  rtSubsystemReady_      = false;
    std::string           rtRuntimeFallbackReason_;
    float                 startupFallbackBannerTimerS_ = 0.0f;
    GpuBuffer             rtGlobalVertexBuf_;
    GpuBuffer             rtGlobalIndexBuf_;
    GpuBuffer             rtBlasPoolBuf_;
    std::vector<BlasEntry> rtBlasEntries_;
    std::vector<int>      rtTrackSectionBlasIdx_;
    int                   rtStartArchBlasIdx_    = -1;
    std::vector<int>      rtTerrainChunkBlasIdx_;
    std::array<int, static_cast<size_t>(FoliageType::Count)> rtFoliageBlasIdx_{};
    std::array<CarBlasSet, static_cast<size_t>(CarArchetype::Count)> rtCarBlas_{};

    GpuImage              rtRawHalfImg_;
    GpuImage              rtHistoryImgs_[2];
    uint32_t              rtHistoryParity_       = 0;
    bool                  rtResetHistory_        = true;
    uint32_t              rtFrameCounter_        = 0;
    Mat4                  prevMainVP_            = Mat4::identity();
    bool                  prevEffectiveRt_       = false;

    VkDescriptorSetLayout rtTraceSetLayout_      = VK_NULL_HANDLE;
    VkDescriptorSetLayout rtReconstructSetLayout_= VK_NULL_HANDLE;
    VkDescriptorSet       rtReconstructSets_[2]  = {VK_NULL_HANDLE, VK_NULL_HANDLE};
    VkPipelineLayout      rtTracePipeLayout_     = VK_NULL_HANDLE;
    VkPipelineLayout      rtReconstructPipeLayout_= VK_NULL_HANDLE;
    VkPipeline            rtTraceCompPipe_       = VK_NULL_HANDLE;
    VkPipeline            rtReconstructCompPipe_ = VK_NULL_HANDLE;

    float                 lastAsBuildGpuMs_      = 0.0f;
    float                 lastRtTraceGpuMs_      = 0.0f;
    bool                  rtGpuTimestampsValid_  = false;
    uint32_t              lastTlasInstanceCount_ = 0;

    FrameResources        frames_[kMaxFramesInFlight]{};
    uint32_t              currentFrameIdx_       = 0;
    uint32_t              lastPresentedImageIdx_ = 0;
    uint32_t              uboAlignedStride_      = 1536;
    uint32_t              maxFoliageInstances_   = 8192;
};

} // namespace cv
