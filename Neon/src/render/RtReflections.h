#pragma once
#include "render/VulkanContext.h"
#include "core/Math.h"
#include "core/Types.h"
#include "assets/CarMeshGenerator.h"
#include "assets/WorldMeshGenerator.h"
#include "physics/VehiclePhysics.h"
#include <vector>
#include <array>

namespace sc {

// Must match GLSL RtGeoMeta in shaders/rt_reflect.comp (std430, 64 bytes)
struct alignas(16) RtGeoMetaGpu {
    uint64_t vertexAddr = 0;
    uint64_t indexAddr = 0;
    Vec4 baseColor{1.0f, 1.0f, 1.0f, 1.0f};
    Vec4 emissiveMatId{0.0f, 0.0f, 0.0f, 0.0f}; // rgb = HDR emissive, w = matId
    Vec4 params{0.5f, 0.0f, 5.0f, 0.0f};        // x = rough, y = metal, z = texGroup, w = flags (1=alphaTest)
};

struct RtMeshInput {
    VkDeviceAddress vertexAddr = 0;
    VkDeviceAddress indexAddr = 0;
    uint32_t vertexCount = 0;
    uint32_t indexCount = 0;
    MaterialId material = MaterialId::Asphalt;
    Vec4 baseColor{1.0f, 1.0f, 1.0f, 1.0f};
    Vec4 emissive{0.0f, 0.0f, 0.0f, 0.0f};
    float roughness = 0.5f;
    float metallic = 0.0f;
    int texGroup = 5;
    bool alphaTest = false;
};

struct RtCarBuildInput {
    CarArchetype archetype = CarArchetype::PlayerRed;
    std::vector<RtMeshInput> chassisParts; // Opaque + transparent glass
    std::vector<RtMeshInput> wheelParts;   // Tire + rim + rotor + caliper
};

struct RtDiagnostics {
    uint32_t staticInstanceCount = 0;
    uint32_t dynamicInstanceCount = 0;
    uint32_t totalInstanceCount = 0;
    uint32_t blasCount = 0;
    uint32_t internalWidth = 0;
    uint32_t internalHeight = 0;
    float asUpdateGpuMs = 0.0f;
    float rtReflectGpuMs = 0.0f;
};

// Manages Vulkan Hardware Ray-Query BLAS/TLAS, geometry metadata SSBO, half-res RT reflection trace,
// and edge-aware bilateral denoise & energy-conserving composite.
// NEVER instantiated or invoked when --rt off!
class RtReflections {
public:
    static constexpr uint32_t FRAMES = VulkanContext::MAX_FRAMES_IN_FLIGHT;
    static constexpr int MAX_CARS = 4;

    RtReflections() = default;
    ~RtReflections();

    bool init(const VulkanContext& vk,
              VkDescriptorPool pool,
              VkSampler samplerRepeat,
              VkSampler samplerClamp,
              const std::vector<VkImageView>& albedoViews11,
              const std::vector<RtMeshInput>& staticWorldMeshes,
              const std::vector<std::pair<RtMeshInput, std::vector<InstanceTransform>>>& instancedProps,
              const std::array<RtCarBuildInput, MAX_CARS>& carInputs);

    bool createSwapchainTargets(uint32_t fullW, uint32_t fullH,
                                VkImageView hdrColorView,
                                VkImageView hdrDepthView,
                                VkImageView rtNormalRoughView,
                                VkImageView rtReflParamsView,
                                const std::array<VkBuffer, FRAMES>& mainUboBuffers);

    void destroySwapchainTargets();
    void shutdown();

    // Update dynamic car transforms & live brake/reverse emissive metadata, then rebuild TLAS for frameIdx
    void recordUpdateTlas(VkCommandBuffer cmd,
                          uint32_t frameIdx,
                          int activeCarCount,
                          const std::array<VehicleRenderPose, MAX_CARS>& carPoses);

    // Dispatch half-res rayQueryEXT reflection trace + full-res edge-aware bilateral composite into hdrColor
    void recordTraceAndComposite(VkCommandBuffer cmd,
                                 uint32_t frameIdx,
                                 VkImage hdrColorImage,
                                 uint32_t fullW,
                                 uint32_t fullH,
                                 uint32_t frameCounter);

    bool isReady() const { return ready_; }
    const RtDiagnostics& diagnostics() const { return diag_; }
    void setMeasuredGpuTimes(float asMs, float reflMs) {
        diag_.asUpdateGpuMs = asMs;
        diag_.rtReflectGpuMs = reflMs;
    }

private:
    struct BlasEntry {
        VkAccelerationStructureKHR handle = VK_NULL_HANDLE;
        GpuBuffer buffer;
        VkDeviceAddress address = 0;
        uint32_t baseMetaIndex = 0;
        uint32_t geometryCount = 0;
    };

    bool buildBlas(const std::vector<RtMeshInput>& geos, BlasEntry& outBlas);
    void destroyBlas(BlasEntry& b);
    static VkTransformMatrixKHR toVkTransform(const Mat4& m);

    const VulkanContext* vk_ = nullptr;
    bool ready_ = false;

    VkSampler samplerRepeat_ = VK_NULL_HANDLE;
    VkSampler samplerClamp_ = VK_NULL_HANDLE;
    std::vector<VkImageView> albedoViews11_;

    // BLASes: static world, instanced vegetation prototypes, 4 car chassis, 4 car wheels
    BlasEntry worldStaticBlas_{};
    std::vector<BlasEntry> instPropBlases_;
    std::array<BlasEntry, MAX_CARS> carChassisBlas_{};
    std::array<BlasEntry, MAX_CARS> carWheelBlas_{};

    // Static TLAS instances built once; dynamic car instances appended each frame
    std::vector<VkAccelerationStructureInstanceKHR> staticInstances_;
    uint32_t maxInstances_ = 0;

    // Geometry metadata (static + car dynamic copies per frame-in-flight so live taillights never race)
    std::vector<RtGeoMetaGpu> baseMeta_;
    std::array<int, MAX_CARS> carTaillightMetaIdx_{-1, -1, -1, -1};
    std::array<int, MAX_CARS> carReverseMetaIdx_{-1, -1, -1, -1};
    std::array<GpuBuffer, FRAMES> metaBuf_{};

    // Per-frame-in-flight TLAS + instance + scratch buffers (zero CPU/GPU stall!)
    std::array<VkAccelerationStructureKHR, FRAMES> tlas_{};
    std::array<GpuBuffer, FRAMES> tlasBuf_{};
    std::array<GpuBuffer, FRAMES> tlasInstanceBuf_{};
    std::array<GpuBuffer, FRAMES> tlasScratchBuf_{};

    // Half-resolution RT reflection buffer + compute pipelines
    GpuImage rtRawImg_;
    VkDescriptorSetLayout reflectDSL_ = VK_NULL_HANDLE;
    VkDescriptorSetLayout compositeDSL_ = VK_NULL_HANDLE;
    VkPipelineLayout reflectPipeLayout_ = VK_NULL_HANDLE;
    VkPipelineLayout compositePipeLayout_ = VK_NULL_HANDLE;
    VkPipeline reflectPipe_ = VK_NULL_HANDLE;
    VkPipeline compositePipe_ = VK_NULL_HANDLE;
    std::array<VkDescriptorSet, FRAMES> reflectDescSets_{};
    VkDescriptorSet compositeDescSet_ = VK_NULL_HANDLE;

    RtDiagnostics diag_{};
};

} // namespace sc
