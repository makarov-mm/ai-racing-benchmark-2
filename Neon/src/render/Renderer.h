#pragma once
#include "render/VulkanContext.h"
#include "render/RtReflections.h"
#include "render/HudBuilder.h"
#include "core/Math.h"
#include "core/Types.h"
#include "track/Track.h"
#include "physics/VehiclePhysics.h"
#include "game/RaceManager.h"
#include "game/Camera.h"
#include "assets/ProceduralTextures.h"
#include "assets/CarMeshGenerator.h"
#include "assets/WorldMeshGenerator.h"
#include "effects/EffectsSystem.h"

#include <array>
#include <vector>
#include <string>

namespace sc {

struct GpuMesh {
    GpuBuffer vertexBuffer;
    GpuBuffer indexBuffer;
    uint32_t vertexCount = 0;
    uint32_t indexCount = 0;
    MaterialId material = MaterialId::Asphalt;
    AABB bounds;
    bool transparent = false;
    bool doubleSided = false;
};

struct GpuInstancedBatch {
    GpuMesh mesh;
    GpuBuffer instanceBuffer;
    uint32_t instanceCount = 0;
    AABB totalBounds;
};

struct MaterialGpu {
    GpuImage albedo;
    GpuImage normal;
    GpuImage orm;
    VkDescriptorSet descSet = VK_NULL_HANDLE;
};

struct CarGpuSet {
    CarArchetype archetype = CarArchetype::PlayerRed;
    CarPaintPalette palette{};
    Vec3 steeringWheelLocalPos{0.34f, 0.27f, 0.32f};
    std::vector<GpuMesh> chassisOpaque;
    std::vector<GpuMesh> chassisTransparent;
    std::vector<GpuMesh> steeringWheel;
    std::vector<GpuMesh> wheelRotating;
    std::vector<GpuMesh> wheelCaliper;
    GpuMesh contactShadow;
};

// Matches GLSL SceneUBO exactly (std140)
struct alignas(16) SceneUBOData {
    Mat4 viewProj;
    Mat4 invViewProj;
    Mat4 view;
    Mat4 lightSpace[3];
    Mat4 planarViewProj;
    Vec4 cascadeSplits;
    Vec4 cameraPosTime;
    Vec4 sunDirIntensity;
    Vec4 sunColorFogDist;
    Vec4 skyZenithColor;  // rgb = zenith, w = totalTrackLength (m)
    Vec4 skyHorizonColor; // rgb = horizon, w = hasPlanarWetRefl (0/1)
    Vec4 headlightPos[2];
    Vec4 headlightDir[2];
    Vec4 carLightFlags;
    Vec4 galleryLightsPos[16];
    Vec4 galleryLightsCol[16];
    Vec4 clipPlane;
    Vec4 sunScreenUv;
};

struct ObjectPushConstant {
    Mat4 model;
    Vec4 baseColor;
    Vec4 matParams;
    Vec4 emissive;
};

class Renderer {
public:
    static constexpr int MAX_CARS = 4;

    Renderer() = default;
    ~Renderer();

    bool init(HWND hwnd, HINSTANCE hInstance, const Track& track, bool benchmarkMode,
              RtModeRequest rtRequested = RtModeRequest::Auto, bool simulateNoRt = false);
    void shutdown();

    void handleResize(uint32_t width, uint32_t height);

    // Forces full 6-face raster cubemap refresh & resets auto-exposure (startup, R reset, Enter restart)
    void requestFullCubemapRefresh() { forceAllCubeFaces_ = true; resetExposure_ = true; }

    // Adjust runtime quality settings (F5 shadows, F6 raster reflection faces/frame)
    void cycleShadowQuality();
    void cycleReflectionRate();
    const GraphicsSettings& settings() const { return settings_; }

    const std::string& gpuName() const { return vk_.gpuName(); }
    const std::string& driverVersionString() const { return vk_.driverVersionString(); }
    const std::string& presentModeName() const { return vk_.presentModeName(); }
    uint32_t width() const { return vk_.swapchainExtent().width; }
    uint32_t height() const { return vk_.swapchainExtent().height; }
    uint32_t validationErrors() const { return vk_.validationErrorCount(); }
    bool rtEnabled() const { return vk_.rtEnabled(); }
    const RtResolution& rtResolution() const { return vk_.rtResolution(); }
    RtDiagnostics rtDiagnostics() const { return vk_.rtEnabled() ? rtRefl_.diagnostics() : RtDiagnostics{}; }
    float totalGpuMs() const { return lastTotalGpuMs_; }
    uint64_t trackedDeviceBytes() const { return vk_.trackedDeviceBytes(); }

    // Render complete frame with up to 4 active cars (returns false only if minimized / waiting for swapchain)
    bool renderFrame(const Track& track,
                     int activeCarCount,
                     const std::array<VehicleRenderPose, MAX_CARS>& carPoses,
                     const RaceManager& race,
                     const GameCamera& cam,
                     EffectsSystem& fx,
                     const HudBuildContext& hudCtx,
                     float dtSec,
                     float elapsedSec);

    // Save the last presented swapchain image to a BMP file (used for visual verification)
    bool captureNextFrameToBMP(const std::string& bmpPath);

private:
    static constexpr uint32_t FRAMES = VulkanContext::MAX_FRAMES_IN_FLIGHT;
    static constexpr uint32_t CUBE_SIZE = 256;
    static constexpr uint32_t CUBE_MIPS = 5;
    static constexpr uint32_t PLANAR_W = 640;
    static constexpr uint32_t PLANAR_H = 360;
    static constexpr uint32_t BLOOM_MIPS = 5;
    static constexpr uint32_t MAX_HUD_VERTS = 98304;

    bool createSamplers();
    bool createDescriptorLayoutsAndPool();
    bool createRenderPasses();
    bool createShadowResources(uint32_t size);
    void destroyShadowResources();
    bool createCubemapResources();
    bool createPlanarResources();
    bool createDummyReflectionImages();
    bool createSwapchainDependentResources();
    void destroySwapchainDependentResources();
    bool createPipelines();
    bool uploadAssets(const Track& track,
                      std::vector<RtMeshInput>& outRtStatic,
                      std::vector<std::pair<RtMeshInput, std::vector<InstanceTransform>>>& outRtInst,
                      std::array<RtCarBuildInput, MAX_CARS>& outRtCars);
    bool createFrameSyncAndBuffers();
    void updateStaticDescriptorSets();

    GpuMesh uploadMesh(const MeshData& m) const;
    void destroyMesh(GpuMesh& m) const;
    RtMeshInput makeRtMeshInput(const GpuMesh& gm, const CarPaintPalette* palette = nullptr) const;

    void fillMaterialPushConstant(MaterialId matId, const Mat4& model,
                                  const VehicleRenderPose& carPose,
                                  const CarPaintPalette* palette,
                                  ObjectPushConstant& outPC) const;
    VkDescriptorSet materialDescSet(MaterialId matId) const;

    void computeCascades(const GameCamera& cam, const Vec3& sunDir, Mat4 outLightVP[3], Vec4& outSplits) const;
    bool findActiveWetZone(const Track& track, const GameCamera& cam, Vec3& outOrigin, Vec3& outNormal) const;
    void readFrameTimestamps(uint32_t frameIdx);

    void recordShadowPass(VkCommandBuffer cmd, const Mat4 lightVP[3],
                          int activeCarCount, const std::array<VehicleRenderPose, MAX_CARS>& carPoses);
    void recordSceneGeometry(VkCommandBuffer cmd, VkDescriptorSet sceneDesc, const Frustum& frustum,
                             bool useRtPipelines, int activeCarCount, int excludeCarIndex,
                             bool includeSkids, bool includeParticles,
                             const std::array<VehicleRenderPose, MAX_CARS>& carPoses,
                             uint32_t activeSkidQuads, uint32_t activeParticleVerts);
    void recordCubemapPass(VkCommandBuffer cmd, uint32_t frameIdx, const Vec3& probeCenter,
                           const SceneUBOData& baseUbo, int activeCarCount,
                           const std::array<VehicleRenderPose, MAX_CARS>& carPoses);
    void recordPlanarPass(VkCommandBuffer cmd, uint32_t frameIdx, const GameCamera& cam,
                          const Vec3& planeOrig, const Vec3& planeNorm,
                          const SceneUBOData& baseUbo, int activeCarCount,
                          const std::array<VehicleRenderPose, MAX_CARS>& carPoses);
    void recordPostCompute(VkCommandBuffer cmd, uint32_t frameIdx, const SceneUBOData& mainUbo, float dtSec);

    void writeSwapchainImageBMP(VkImage srcImg, uint32_t w, uint32_t h, const std::string& path);

    VulkanContext vk_;
    RtReflections rtRefl_;
    GraphicsSettings settings_;
    HudBuilder hudBuilder_;

    // Samplers
    VkSampler samplerAnisoRepeat_ = VK_NULL_HANDLE;
    VkSampler samplerLinearClamp_ = VK_NULL_HANDLE;
    VkSampler samplerWater_ = VK_NULL_HANDLE;
    VkSampler samplerShadow_ = VK_NULL_HANDLE;

    // Descriptor layouts & pool
    VkDescriptorPool descPool_ = VK_NULL_HANDLE;
    VkDescriptorSetLayout sceneSetLayout_ = VK_NULL_HANDLE;
    VkDescriptorSetLayout materialSetLayout_ = VK_NULL_HANDLE;
    VkDescriptorSetLayout particleSetLayout_ = VK_NULL_HANDLE;
    VkDescriptorSetLayout prefilterSetLayout_ = VK_NULL_HANDLE;
    VkDescriptorSetLayout adaptSetLayout_ = VK_NULL_HANDLE;
    VkDescriptorSetLayout bloomSetLayout_ = VK_NULL_HANDLE;
    VkDescriptorSetLayout postSetLayout_ = VK_NULL_HANDLE;
    VkDescriptorSetLayout hudSetLayout_ = VK_NULL_HANDLE;

    // Render passes
    VkRenderPass shadowRenderPass_ = VK_NULL_HANDLE;
    VkRenderPass hdrRenderPass_ = VK_NULL_HANDLE;
    VkRenderPass hdrRtRenderPass_ = VK_NULL_HANDLE;         // Created ONLY when vk_.rtEnabled()
    VkRenderPass particleOverlayRenderPass_ = VK_NULL_HANDLE; // Created ONLY when vk_.rtEnabled()
    VkRenderPass finalRenderPass_ = VK_NULL_HANDLE;

    // Pipelines & layouts
    VkPipelineLayout shadowPipeLayout_ = VK_NULL_HANDLE;
    VkPipeline shadowStaticPipe_ = VK_NULL_HANDLE;
    VkPipeline shadowInstPipe_ = VK_NULL_HANDLE;

    VkPipelineLayout pbrPipeLayout_ = VK_NULL_HANDLE;
    VkPipeline skyPipe_ = VK_NULL_HANDLE;
    VkPipeline pbrStaticPipe_ = VK_NULL_HANDLE;
    VkPipeline pbrInstPipe_ = VK_NULL_HANDLE;
    VkPipeline pbrGlassPipe_ = VK_NULL_HANDLE;
    VkPipeline contactShadowPipe_ = VK_NULL_HANDLE;
    VkPipeline skidPipe_ = VK_NULL_HANDLE;

    // RT MRT pipelines (strictly VK_NULL_HANDLE when --rt off!)
    VkPipeline skyRtPipe_ = VK_NULL_HANDLE;
    VkPipeline pbrRtStaticPipe_ = VK_NULL_HANDLE;
    VkPipeline pbrRtInstPipe_ = VK_NULL_HANDLE;
    VkPipeline pbrRtGlassPipe_ = VK_NULL_HANDLE;
    VkPipeline contactShadowRtPipe_ = VK_NULL_HANDLE;
    VkPipeline skidRtPipe_ = VK_NULL_HANDLE;

    VkPipelineLayout particlePipeLayout_ = VK_NULL_HANDLE;
    VkPipeline particlePipe_ = VK_NULL_HANDLE;
    VkPipeline particleOverlayPipe_ = VK_NULL_HANDLE; // Created ONLY when vk_.rtEnabled()

    VkPipelineLayout prefilterPipeLayout_ = VK_NULL_HANDLE;
    VkPipeline prefilterPipe_ = VK_NULL_HANDLE;
    VkPipelineLayout adaptPipeLayout_ = VK_NULL_HANDLE;
    VkPipeline adaptPipe_ = VK_NULL_HANDLE;
    VkPipelineLayout bloomPipeLayout_ = VK_NULL_HANDLE;
    VkPipeline bloomDownPipe_ = VK_NULL_HANDLE;
    VkPipeline bloomUpPipe_ = VK_NULL_HANDLE;
    VkPipelineLayout postPipeLayout_ = VK_NULL_HANDLE;
    VkPipeline postPipe_ = VK_NULL_HANDLE;
    VkPipelineLayout hudPipeLayout_ = VK_NULL_HANDLE;
    VkPipeline hudPipe_ = VK_NULL_HANDLE;

    // Render targets
    uint32_t shadowSize_ = 2048;
    GpuImage shadowMap_;
    std::array<VkImageView, 3> shadowLayerViews_{};
    std::array<VkFramebuffer, 3> shadowFBs_{};

    // Raster reflection targets (only envCube_ / planarColor_ created in Raster mode; dummy 1x1 always valid)
    GpuImage dummyCube_;
    GpuImage dummyPlanar_;
    GpuImage envCube_;
    GpuImage envCubeDepth_;
    std::array<VkImageView, 6> cubeFaceColorViews_{};
    std::array<VkFramebuffer, 6> cubeFaceFBs_{};
    std::array<VkImageView, CUBE_MIPS> cubeMipReadViews_{};
    std::array<VkImageView, CUBE_MIPS> cubeMipStorageViews_{};
    std::array<VkDescriptorSet, CUBE_MIPS - 1> prefilterDescSets_{};

    GpuImage planarColor_;
    GpuImage planarDepth_;
    VkFramebuffer planarFB_ = VK_NULL_HANDLE;

    // Main HDR & optional RT G-buffer targets
    GpuImage hdrColor_;
    GpuImage hdrDepth_;
    GpuImage rtNormalRough_; // Created ONLY when vk_.rtEnabled()
    GpuImage rtReflParams_;  // Created ONLY when vk_.rtEnabled()
    VkFramebuffer hdrFB_ = VK_NULL_HANDLE;
    VkFramebuffer hdrRtFB_ = VK_NULL_HANDLE;
    VkFramebuffer particleOverlayFB_ = VK_NULL_HANDLE;

    std::array<GpuImage, BLOOM_MIPS> bloomImgs_{};
    std::array<VkDescriptorSet, BLOOM_MIPS> bloomDownDescSets_{};
    std::array<VkDescriptorSet, BLOOM_MIPS - 1> bloomUpDescSets_{};
    std::vector<VkFramebuffer> swapchainFBs_;

    // GPU exposure + sun occlusion adaptation buffer
    GpuBuffer adaptStateBuf_;
    VkDescriptorSet adaptDescSet_ = VK_NULL_HANDLE;
    VkDescriptorSet postDescSet_ = VK_NULL_HANDLE;
    VkDescriptorSet hudDescSet_ = VK_NULL_HANDLE;
    VkDescriptorSet particleDescSet_ = VK_NULL_HANDLE;
    VkDescriptorSet contactShadowMatDescSet_ = VK_NULL_HANDLE;

    // Textures & Materials
    std::vector<MaterialGpu> materials_; // 0..10
    GpuImage waterDepthTex_;             // 1024x64 shared continuous water-depth LUT
    GpuImage particleTex_;
    GpuImage contactShadowTex_;
    GpuImage fontTex_;
    FontAtlas fontAtlas_;

    // Scene Meshes
    std::vector<GpuMesh> worldStaticMeshes_;
    GpuMesh seaMesh_;
    GpuMesh distantMountainsMesh_;
    std::vector<GpuInstancedBatch> worldInstancedBatches_;
    std::vector<GalleryLight> galleryLights_;
    std::array<CarGpuSet, MAX_CARS> carGpu_{};

    // Dynamic Buffers
    GpuBuffer skidVB_;
    std::array<GpuBuffer, FRAMES> particleVB_{};
    std::array<GpuBuffer, FRAMES> hudVB_{};
    std::array<GpuBuffer, FRAMES> mainUbo_{};
    std::array<GpuBuffer, FRAMES> planarUbo_{};
    std::array<std::array<GpuBuffer, 6>, FRAMES> cubeUbo_{};

    std::array<VkDescriptorSet, FRAMES> mainSceneDesc_{};
    std::array<VkDescriptorSet, FRAMES> planarSceneDesc_{};
    std::array<std::array<VkDescriptorSet, 6>, FRAMES> cubeSceneDesc_{};

    // Per-frame synchronization, command buffers & GPU timestamp pool
    std::array<VkCommandBuffer, FRAMES> cmdBufs_{};
    std::array<VkSemaphore, FRAMES> imgAvailableSem_{};
    std::vector<VkSemaphore> renderFinishedSem_;
    std::array<VkFence, FRAMES> inFlightFences_{};
    VkQueryPool timestampPool_ = VK_NULL_HANDLE;
    std::array<bool, FRAMES> timestampValid_{false, false};
    uint32_t currentFrame_ = 0;
    uint32_t frameCounter_ = 0;
    float lastAsGpuMs_ = 0.0f;
    float lastRtGpuMs_ = 0.0f;
    float lastTotalGpuMs_ = 0.0f;

    // Dynamic runtime flags
    bool framebufferResized_ = false;
    uint32_t pendingWidth_ = 1920;
    uint32_t pendingHeight_ = 1080;
    bool forceAllCubeFaces_ = true;
    bool resetExposure_ = true;
    uint32_t cubeFaceCursor_ = 0;
    std::string pendingScreenshotPath_;

    // Reusable CPU scratch buffers
    std::vector<ParticleVertex> particleVertsScratch_;
    std::vector<HudVertex> hudVertsScratch_;
};

} // namespace sc
