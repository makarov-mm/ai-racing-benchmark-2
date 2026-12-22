// Single-bounce reflections by hardware ray queries (VK_KHR_ray_query). The object exists only while this mode is active.
// Its constructor may fail at any point: whatever it had created until then is released, and the renderer continues with raster reflections.
#pragma once

#include <array>
#include <span>
#include <vector>

#include "gfx/pipeline.hpp"
#include "gfx/scene_textures.hpp"
#include "world/world.hpp"

namespace kromka::gfx {

class RayTracer {
public:
    static constexpr std::uint32_t kFrames = 2;            // frames in flight, each with its own instance list and top level
    static constexpr std::uint32_t kLevels = 7;            // the sharp picture and six blurred levels
    static constexpr std::uint32_t kMaxInstances = 12288;
    static constexpr float kPlantReach = 400;              // m, farther trees are left out of reflections
    static constexpr float kCarReach = 160, kWaterReach = 260;  // m, farther surfaces mirror only the sky
    static constexpr VkFormat kRadianceFormat = VK_FORMAT_R16G16B16A16_SFLOAT, kGuideFormat = VK_FORMAT_R16G16B16A16_SFLOAT, kDepthFormat = VK_FORMAT_D32_SFLOAT;

    enum class Fault : std::uint8_t { None, Shaders, Build };  // simulated failures in the middle of the setup

    // Geometry shared with the raster passes.
    struct Scene {
        const WorldData& world;
        VkBuffer vertices{}, indices{}, plants{};
        VkDeviceAddress vertexAddress{}, indexAddress{};
    };
    struct CarPlace {
        std::uint32_t model{};
        bool detailed{};  // the same level of detail as in the picture, otherwise panels would shadow themselves
        Mat4 body;
        std::array<Mat4, 4> wheels, hubs;
    };

    RayTracer(Device& device, PipelineLibrary& pipelines, const Samplers& samplers, const Scene& scene, Fault fault);
    ~RayTracer() { release(); }
    RayTracer(const RayTracer&) = delete;
    RayTracer& operator=(const RayTracer&) = delete;

    // Targets for the given picture size; quality is 0 for half, 1 for three quarters, 2 for full resolution.
    // Curved panels get up to 1, 2 or 4 rays per pixel.
    void resize(VkExtent2D picture, int quality);

    // Writes the instances of this frame: the world, the plants around the eye, the cars.
    void place(std::uint32_t frame, const Vec3& eye, std::span<const CarPlace> cars);
    void recordStructure(VkCommandBuffer cmd, std::uint32_t frame) const;
    // The caller draws the reflecting surfaces between begin and end; sets 0 and 1 stay as in the raster passes.
    void begin(VkCommandBuffer cmd, std::uint32_t frame) const;
    void end(VkCommandBuffer cmd) const;

    VkPipeline carPipeline() const { return car_; }
    VkPipeline glassPipeline() const { return glass_; }
    VkPipeline waterPipeline() const { return water_; }
    VkExtent2D extent() const { return radiance_.extent(); }
    VkImageView radiance() const { return radiance_.view; }
    VkImageView guide() const { return guide_.view; }
    std::uint32_t instanceCount() const { return instanceCount_; }
    float raysPerPixel() const { return raysPerPixel_; }

private:
    enum class HitKind : std::uint32_t { Ground, Terrain, Prop, Plant, Car, Glass };  // see shaders/trace.glsl
    struct Geometry {
        MeshRange range;
        HitKind kind{};
        bool opaque{true};
    };
    struct Structure {
        VkAccelerationStructureKHR handle{};
        Buffer buffer;
        VkDeviceAddress address{};
    };
    // Position of a bottom-level structure in the lists.
    struct Shape {
        std::uint32_t structure{}, firstRecord{};
    };
    struct PlantShapes {
        Shape near, middle;
    };
    struct CarShapes {
        Shape body, glass, farBody;
        std::array<Shape, 2> wheel, farWheel;
        std::array<Shape, 4> hub;
    };
    struct Frame {
        Structure top;
        Buffer instances, scratch;
        VkDescriptorSet set{};
        std::uint32_t count{};
    };

    Shape plan(std::vector<Geometry> parts);
    void planWorld(const WorldData& world);
    void buildBottomLevel(const Scene& scene, Fault fault);
    void createTopLevel(const Scene& scene);
    void createPipelines(Fault fault);
    Structure createStructure(VkAccelerationStructureTypeKHR type, VkDeviceSize size);
    void destroy(Structure& structure);
    void destroyTargets();
    void release();
    VkAccelerationStructureInstanceKHR instance(const Shape& shape, const Mat4& place, std::uint32_t object, std::uint32_t mask) const;

    Device& device_;
    PipelineLibrary& pipelines_;
    const Samplers& samplers_;
    const RayTracingApi& api_;
    const WorldData& world_;

    std::vector<std::vector<Geometry>> plans_;
    std::vector<std::array<std::uint32_t, 2>> recordTable_;  // first index and kind of every geometry
    std::vector<Structure> bottom_, uncompacted_;
    VkQueryPool sizes_{};
    std::vector<std::pair<Shape, std::uint32_t>> statics_;   // world structures with their masks
    std::vector<PlantShapes> plantShapes_;
    std::array<CarShapes, kCarCount> carShapes_;
    std::vector<std::pair<float, const PlantCell*>> nearCells_;

    Buffer records_;
    VkDescriptorSetLayout setLayout_{};
    VkPipelineLayout layout_{};
    VkDescriptorPool pool_{};
    std::array<Frame, kFrames> frames_;
    std::uint32_t instanceCount_{};

    VkPipeline car_{}, glass_{}, water_{}, blur_{};
    Image radiance_, guide_, depth_;
    VkImageView sharp_{};
    std::uint32_t levels_{};
    float raysPerPixel_{1};
    std::array<VkDescriptorSet, kLevels - 1> blurSets_{};
};

}  // namespace kromka::gfx
