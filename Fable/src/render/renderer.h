// Hybrid forward renderer. Primary visibility is always rasterised:
// cascaded shadows -> reflection probes (one per car) -> mirrored puddle pass -> HDR scene ->
// bloom / exposure / flare / tone map -> FXAA -> HUD.
// Mirror reflections on paint, glass and standing water come from one of two paths:
//   ray tracing  - inline ray queries against a top-level acceleration structure that is rebuilt
//                  every frame from static bottom-level structures and the moving cars;
//   raster       - the per-car probes and the mirrored camera (complete fallback; nothing of the
//                  ray-tracing path is created, loaded or recorded when it is not active).
#pragma once
#include <string>
#include <vector>

#include "../app/effects.h"
#include "../gen/car_gen.h"
#include "../gen/textures.h"
#include "../gen/world_gen.h"
#include "gpu_types.h"
#include "vk.h"

namespace hr {

struct RenderSettings {
    int shadowRes = 2048;          // 1024 / 2048 / 4096 (F5 cycles)
    int cubeFacesPerFrame = 2;     // probe faces refreshed per frame, 1..6 (F6 cycles); shared by all cars
    int cubeSize = 384;
    RtRequest rtRequest = RtRequest::Auto;
    float rtRayLength = 260.0f;    // longest reflection ray in metres
    float rtRange = 170.0f;        // surfaces further from the camera than this use the fallback
    bool vsync = true;
    bool fxaa = true;
    bool planarReflection = true;
    float treeDistance = 1600.0f;
    // look
    float exposureKey = 0.235f;     // scene average maps to this value before the tone curve
    float exposureMin = 0.10f, exposureMax = 0.75f;
    float bloom = 0.055f;          // share of the blurred image mixed into the frame
    float flare = 1.0f;            // lens flare strength (0 = off)
    float vignette = 0.22f;
};

struct CarRender {
    int model = 0;                  // CarId: mesh, paint, lamps
    Vec4 paint{0.36f, 0.012f, 0.010f, 0.55f};   // linear rgb, w = metal flake amount
    Vec3 half{2.24f, 0.17f, 0.95f}; // half length, floor height above the ground, half width (contact shadow)
    float importance = 1.0f;        // probe refresh priority (visibility, distance)
    Mat4 body, wheel[4], caliper[4], steering;
    Vec3 groundPos, fwd{1, 0, 0}, up{0, 1, 0}, right{0, 0, 1};
    Vec3 headPos[2], tailPos[2];
    float speed = 0.0f, brake = 0.0f, reverse = 0.0f, head = 1.0f, tail = 0.4f;
    float beam = 1.0f;              // strength of the headlight beams on the road (raised in the gallery)
};

struct FrameParams {
    CameraView cam;
    CarRender cars[kMaxCars];
    int carCount = 1;
    float time = 0.0f, dt = 0.016f;
    float trackLength = 1.0f;
    float startLights = 0.0f;       // how many of the five start lights are lit
    bool resetHistory = false;      // after a teleport or restart: refresh every probe, restart the adaptation
    const std::vector<ParticleInstance>* particles = nullptr;
    const HudBatch* hud = nullptr;
    SkidMarks* skids = nullptr;
};

struct RenderStats {
    uint32_t drawCalls = 0, triangles = 0, cubeFaces = 0;
    bool planarActive = false;
    // ray tracing (zero in raster mode)
    uint32_t rtInstances = 0, rtBlas = 0;
    uint64_t rtMemoryBytes = 0;
    // GPU timings of the previous frame in milliseconds (-1 = no timestamps on this device)
    float gpuFrameMs = -1.0f, gpuAsMs = -1.0f, gpuReflectionMs = -1.0f, gpuMainMs = -1.0f;
};
struct RenderInit {
    const World* world = nullptr;
    const CarModel* cars = nullptr;     // kCarCount models
    int carCount = 0;
    const TextureSet* tex = nullptr;
    const uint8_t* water = nullptr;     // shared water-depth field, 8 bit
    int waterW = 0, waterH = 0;
    float trackLength = 1.0f, waterDMin = -6.4f, waterDMax = 6.4f;
};

class Renderer {
public:
    enum class Result { Ok, Skipped, NeedResize, Error };

    bool init(Gpu& gpu, const std::string& shaderDir, const RenderInit& scene, uint32_t width, uint32_t height, const RenderSettings& settings, std::string& error);
    void shutdown();
    bool resize(uint32_t width, uint32_t height, std::string& error);
    Result render(const FrameParams& fp);
    void setShadowResolution(int res);          // recreates the shadow maps (waits for the GPU once)
    // Off-screen mode only: the last rendered frame as tightly packed RGBA8.
    bool readPixels(std::vector<uint8_t>& rgba, uint32_t& w, uint32_t& h);

    RenderSettings settings;
    RenderStats stats;
    RtDecision rtDecision;                       // requested / effective reflection path and the reason
    bool rayTracing() const { return rtActive_; }
    uint32_t reflectionWidth() const;            // internal resolution of the mirror reflections
    uint32_t reflectionHeight() const;
    uint32_t width() const { return width_; }
    uint32_t height() const { return height_; }
    bool offscreen() const { return gpu_->surface == VK_NULL_HANDLE; }

private:
    enum Pipe {
        P_World, P_Road, P_Terrain, P_Sea, P_Tree, P_Car, P_Glass, P_Sky, P_Skid, P_Particle, P_ShadowMesh, P_ShadowTree,
        P_BloomDown, P_BloomUp, P_Adapt, P_Tonemap, P_Final, P_CubeFilter, P_Hud,
        P_RoadRt, P_CarRt, P_GlassRt,           // ray-query variants, created only when ray tracing is active
        P_Count
    };
    struct FrameRes {
        VkCommandBuffer cmd = VK_NULL_HANDLE;
        VkFence fence = VK_NULL_HANDLE;
        VkSemaphore acquired = VK_NULL_HANDLE;
        GpuBuffer frameUbo, viewUbo, hudVb, particleVb;
        VkDescriptorSet sceneAux = VK_NULL_HANDLE, sceneMain = VK_NULL_HANDLE;
        // ray tracing: this frame's instance list and top-level structure
        GpuBuffer rtInstances, rtTlasBuffer, rtScratch;
        VkAccelerationStructureKHR rtTlas = VK_NULL_HANDLE;
        VkDeviceAddress rtScratchAddress = 0;
        VkDescriptorSet rtSet = VK_NULL_HANDLE;
        bool queriesValid = false;
    };
    struct Blas {
        VkAccelerationStructureKHR handle = VK_NULL_HANDLE;
        GpuBuffer buffer;
        VkDeviceAddress address = 0;
    };
    struct DrawArgs {
        Frustum frustum;
        Vec3 eye;
        bool shadow = false, reflection = false, rayTraced = false;
        float lod0Distance = 0.0f, treeMax = 1e9f, bushMax = 1e9f, staticMax = 1e9f;
    };
    static constexpr int kFrames = 2;
    static constexpr int kViewProbe = 5, kViewPlanar = kViewProbe + 6 * kMaxCars;
    static constexpr int kViews = kViewPlanar + 1;   // 0 main, 1-4 cascades, 5-28 probe faces (6 per car), 29 mirrored puddle camera
    static constexpr int kQueries = 6;      // GPU timestamps per frame
    static constexpr int kBloomLevels = 6;
    static constexpr uint32_t kMaxHudVerts = 90000, kMaxParticles = 9000;

    bool loadShaders(std::string& error);
    void createStaticResources(const RenderInit& scene);
    // ray tracing (renderer_rt.cpp)
    bool createRayTracing(const RenderInit& scene, std::string& why);
    void destroyRayTracing();
    void updateTopLevel(VkCommandBuffer cmd, const FrameParams& fp);
    void captureProbe(VkCommandBuffer cmd, const FrameParams& fp, int probe, int firstFace, int lastFace);
    void filterProbe(VkCommandBuffer cmd, int probe);
    void createShadowResources();
    void destroyShadowResources();
    void createEnvResources();
    bool createTargets(uint32_t w, uint32_t h, std::string& error);
    void destroyTargets();
    void createPipelines();
    void destroyPipelines(bool onlyTargetDependent);
    void writeSceneSets();
    void writePostSets();
    VkDescriptorSet allocSet(VkDescriptorSetLayout layout);
    void writeImage(VkDescriptorSet set, uint32_t binding, VkImageView view, VkSampler sampler, VkImageLayout layout);

    void beginPass(VkCommandBuffer cmd, VkImageView color, VkImageView depth, uint32_t w, uint32_t h, bool clearColor, bool clearDepth, float depthClear,
                   bool depthReadOnly = false);
    void bindScene(VkCommandBuffer cmd, bool mainVariant, int view);
    void pushModel(VkCommandBuffer cmd, const Mat4& m, Vec4 params = Vec4{0, 0, 0, 0});
    void drawStatic(VkCommandBuffer cmd, const DrawArgs& a);
    void drawTrees(VkCommandBuffer cmd, const DrawArgs& a);
    void drawCars(VkCommandBuffer cmd, const FrameParams& fp, bool shadow, int skip, bool mainPass);
    void drawGlass(VkCommandBuffer cmd, const FrameParams& fp, bool mainPass);
    void fullscreen(VkCommandBuffer cmd, Pipe pipe, VkDescriptorSet set, const PostPush& pc);
    void fillUniforms(const FrameParams& fp, FrameUbo& fu, ViewUbo* views);
    void computeCascades(const FrameParams& fp, FrameUbo& fu, ViewUbo* views);
    void recordFrame(VkCommandBuffer cmd, const FrameParams& fp, GpuImage& target);

    Gpu* gpu_ = nullptr;
    std::string shaderDir_;
    const World* world_ = nullptr;
    struct CarParts { CarPart body, glass, wheel, caliper, steering; uint32_t vertexBase = 0; };
    CarParts carParts_[kCarCount];
    int carModels_ = 0;
    uint32_t width_ = 0, height_ = 0;
    VkFormat hdrFormat_ = VK_FORMAT_R16G16B16A16_SFLOAT, depthFormat_ = VK_FORMAT_D32_SFLOAT, ldrFormat_ = VK_FORMAT_R8G8B8A8_UNORM;
    VkFormat targetFormat_ = VK_FORMAT_R8G8B8A8_UNORM;
    bool targetSrgb_ = false;

    VkShaderModule sh_[32]{};
    VkShaderModule shRt_[3]{};               // road_rt, car_rt, glass_rt
    VkSampler sampRepeat_ = VK_NULL_HANDLE, sampClamp_ = VK_NULL_HANDLE, sampNearest_ = VK_NULL_HANDLE, sampShadow_ = VK_NULL_HANDLE;
    VkDescriptorSetLayout sceneSetLayout_ = VK_NULL_HANDLE, postSetLayout_ = VK_NULL_HANDLE;
    VkPipelineLayout scenePL_ = VK_NULL_HANDLE, postPL_ = VK_NULL_HANDLE;
    VkDescriptorPool descPool_ = VK_NULL_HANDLE;
    VkPipeline pipes_[P_Count]{};

    GpuBuffer worldVb_, worldIb_, treeVb_, treeIb_, treeInst_, carVb_, carIb_, skidVb_, skidIb_, readback_;
    GpuImage albedoTex_, normalTex_, noiseTex_, fontTex_, heightTex_, dummyTex_, waterTex_;
    VkSampler sampWater_ = VK_NULL_HANDLE;
    float trackLength_ = 1.0f, waterDMin_ = -6.4f, waterDMax_ = 6.4f;
    GpuImage shadow_;
    VkImageView shadowLayer_[4]{};
    GpuImage envCapture_, envDepth_, envFiltered_[kMaxCars];
    VkImageView envCaptureFace_[6]{};
    std::vector<VkImageView> envFilteredFace_[kMaxCars];   // [mip * 6 + face]
    std::vector<VkImageView> envFilteredSrc_[kMaxCars];    // cube view of one mip
    uint32_t envMips_ = 1;
    GpuImage planar_, planarDepth_;
    VkImageView planarMip0_ = VK_NULL_HANDLE;
    uint32_t planarMips_ = 1;
    GpuImage hdr_, depth_, ldr_, bloom_[kBloomLevels], adapt_[2], offscreen_;
    VkSemaphore renderDone_[16]{};

    FrameRes frames_[kFrames];
    VkDescriptorSet bloomDownSet_[kBloomLevels]{}, bloomUpSet_[kBloomLevels]{}, adaptSet_[2]{}, tonemapSet_[2]{}, finalSet_ = VK_NULL_HANDLE, hudSet_ = VK_NULL_HANDLE;
    std::vector<VkDescriptorSet> cubeFilterSet_[kMaxCars];
    uint32_t viewStride_ = 0;
    uint32_t frameIndex_ = 0, frameCounter_ = 0;
    // reflection probes: one round of six faces from a fixed origin at a time, cars take turns by importance
    int probeCur_ = 0, probeNextFace_ = 0, probeFacesThisFrame_ = 0;
    bool probeValid_[kMaxCars] = {}, probeFullRefresh_ = false;
    float probeDebt_[kMaxCars] = {};
    Vec3 probeOrigin_[kMaxCars];
    bool adaptValid_ = false, readbackValid_ = false;
    int activeWet_ = -1;
    Mat4 mainViewProj_;
    Vec3 mainRight_, mainUp_, mainFwd_;
    float mainTanX_ = 1.0f, mainTanY_ = 1.0f;
    Mat4 cascadeVP_[4], cubeVP_[kMaxCars][6], planarVP_;
    Vec3 planarEye_;
    // ---- ray tracing state (all empty in raster mode)
    bool rtActive_ = false;
    VkDescriptorSetLayout rtSetLayout_ = VK_NULL_HANDLE;
    VkPipelineLayout sceneRtPL_ = VK_NULL_HANDLE;
    VkDescriptorPool rtPool_ = VK_NULL_HANDLE;
    GpuBuffer rtVtx_, rtIdx_, rtEntries_;
    std::vector<Blas> blas_;
    std::vector<VkAccelerationStructureInstanceKHR> rtStatic_;   // world + vegetation instances (never change)
    uint32_t rtMaxInstances_ = 0;
    uint32_t rtEntryWorld_ = 0, rtEntryTree_ = 0, rtEntryCar_ = 0;   // first table entry of each group
    uint64_t rtMemory_ = 0;
    // ---- GPU timestamps
    VkQueryPool queryPool_ = VK_NULL_HANDLE;
    Vec2 sunUv_;
    float sunInFront_ = 0.0f;
    uint32_t particleCount_ = 0, hudCount_ = 0;
    uint64_t skidWritten_ = 0;
};

}  // namespace hr
