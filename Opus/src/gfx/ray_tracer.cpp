#include "gfx/ray_tracer.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <format>
#include <utility>

#include "core/log.hpp"

namespace kromka::gfx {
namespace {

// Visibility masks of the instances. Every reflection ray sees all of them; the classes stay separate for selective rays.
enum Mask : std::uint32_t { kWorldMask = 1, kCutoutMask = 2, kPlantMask = 4, kCarMask = 8, kGlassMask = 16 };

constexpr VkDeviceSize kScratchBudget = 96ull << 20;          // scratch memory of one batch of builds
constexpr std::uint32_t kTrianglesPerRegion = 260'000;        // of the static world in one structure
constexpr VkBufferUsageFlags kAddress = VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT;

constexpr VkDeviceSize alignUp(VkDeviceSize v, VkDeviceSize a) { return (v + a - 1) / a * a; }

// Interleaved bits of the position: neighbours in the list are neighbours in the world.
std::uint64_t mortonCode(const Vec3& p) {
    const auto spread = [](std::uint64_t v) {
        v = (v | v << 16) & 0x0000FFFF0000FFFFull;
        v = (v | v << 8) & 0x00FF00FF00FF00FFull;
        v = (v | v << 4) & 0x0F0F0F0F0F0F0F0Full;
        v = (v | v << 2) & 0x3333333333333333ull;
        return (v | v << 1) & 0x5555555555555555ull;
    };
    const auto cell = [](float v) { return std::uint64_t(std::clamp((v + 4096.0f) * 8.0f, 0.0f, 65535.0f)); };
    return spread(cell(p.x)) | spread(cell(p.z)) << 1;
}

VkAccelerationStructureGeometryKHR instanceGeometry(VkDeviceAddress list) {
    VkAccelerationStructureGeometryKHR g{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR};
    g.geometryType = VK_GEOMETRY_TYPE_INSTANCES_KHR;
    g.geometry.instances = {VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_INSTANCES_DATA_KHR, nullptr, VK_FALSE, {}};
    g.geometry.instances.data.deviceAddress = list;
    return g;
}

VkAccelerationStructureBuildGeometryInfoKHR topLevelInfo(const VkAccelerationStructureGeometryKHR& geometry) {
    VkAccelerationStructureBuildGeometryInfoKHR info{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR};
    info.type = VK_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL_KHR;
    info.flags = VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_TRACE_BIT_KHR;
    info.mode = VK_BUILD_ACCELERATION_STRUCTURE_MODE_BUILD_KHR;
    info.geometryCount = 1;
    info.pGeometries = &geometry;
    return info;
}

}  // namespace

// ---------------------------------------------------------------- creation

RayTracer::RayTracer(Device& device, PipelineLibrary& pipelines, const Samplers& samplers, const Scene& scene, Fault fault)
    : device_(device), pipelines_(pipelines), samplers_(samplers), api_(*device.rayTracing()), world_(scene.world) {
    try {
        planWorld(scene.world);
        buildBottomLevel(scene, fault);
        createTopLevel(scene);
        createPipelines(fault);
    } catch (...) {
        release();  // the destructor of a half-built object does not run
        throw;
    }
}

void RayTracer::release() {
    destroyTargets();
    for (VkPipeline* p : {&car_, &glass_, &water_, &blur_}) pipelines_.destroy(*p);
    const VkDevice d = device_.handle();
    for (Frame& f : frames_) {
        destroy(f.top);
        device_.destroy(f.instances);
        device_.destroy(f.scratch);
    }
    if (pool_) vkDestroyDescriptorPool(d, pool_, nullptr);
    if (layout_) vkDestroyPipelineLayout(d, layout_, nullptr);
    if (setLayout_) vkDestroyDescriptorSetLayout(d, setLayout_, nullptr);
    if (sizes_) vkDestroyQueryPool(d, sizes_, nullptr);
    for (std::vector<Structure>* list : {&bottom_, &uncompacted_}) {
        for (Structure& s : *list) destroy(s);
        list->clear();
    }
    device_.destroy(records_);
    pool_ = {};
    layout_ = {};
    setLayout_ = {};
    sizes_ = {};
}

RayTracer::Structure RayTracer::createStructure(VkAccelerationStructureTypeKHR type, VkDeviceSize size) {
    Structure s;
    s.buffer = device_.createBuffer(size, VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_STORAGE_BIT_KHR | kAddress, false, "Acceleration structure memory");
    VkAccelerationStructureCreateInfoKHR info{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_CREATE_INFO_KHR};
    info.buffer = s.buffer.handle;
    info.size = size;
    info.type = type;
    if (const VkResult result = api_.create(device_.handle(), &info, nullptr, &s.handle); result != VK_SUCCESS) {
        device_.destroy(s.buffer);
        check(result, "Creating an acceleration structure");
    }
    const VkAccelerationStructureDeviceAddressInfoKHR address{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_DEVICE_ADDRESS_INFO_KHR, nullptr, s.handle};
    s.address = api_.address(device_.handle(), &address);
    return s;
}

void RayTracer::destroy(Structure& s) {
    if (s.handle) api_.destroy(device_.handle(), s.handle, nullptr);
    device_.destroy(s.buffer);
    s = {};
}

// Remembers what has to be built and returns the place of the future structure.
RayTracer::Shape RayTracer::plan(std::vector<Geometry> parts) {
    const Shape shape{std::uint32_t(plans_.size()), std::uint32_t(recordTable_.size())};
    for (const Geometry& g : parts) recordTable_.push_back({g.range.firstIndex, std::uint32_t(g.kind)});
    plans_.push_back(std::move(parts));
    return shape;
}

void RayTracer::planWorld(const WorldData& world) {
    // Road, terrain, buildings and barriers: neighbouring chunks share a structure, so the boxes of separate structures hardly overlap.
    std::vector<const DrawChunk*> solid;
    std::vector<Geometry> cutouts;
    for (const DrawChunk& c : world.chunks) {
        if (c.lods[0].indexCount == 0) continue;
        if (c.kind == ChunkKind::Cutout) cutouts.push_back({c.lods[0], HitKind::Prop, false});
        else solid.push_back(&c);
    }
    std::ranges::sort(solid, {}, [](const DrawChunk* c) { return mortonCode(c->bounds.center()); });
    std::vector<Geometry> region;
    std::uint32_t triangles = 0;
    const auto close = [&] {
        if (!region.empty()) statics_.emplace_back(plan(std::exchange(region, {})), kWorldMask);
        triangles = 0;
    };
    for (const DrawChunk* c : solid) {
        const HitKind kind = c->kind == ChunkKind::Ground ? HitKind::Ground : c->kind == ChunkKind::Terrain ? HitKind::Terrain : HitKind::Prop;
        region.push_back({c->lods[0], kind, true});
        triangles += c->lods[0].indexCount / 3;
        if (triangles >= kTrianglesPerRegion) close();
    }
    close();
    if (!cutouts.empty()) statics_.emplace_back(plan(std::move(cutouts)), kCutoutMask);

    // Trees and shrubs: one structure per species and level of detail, shared by all plants. Grass is too low to matter in reflections.
    for (const PlantSpecies& s : world.species) {
        PlantShapes shapes;
        if (!s.grass) {
            shapes.near = plan({{s.near, HitKind::Plant, false}});
            shapes.middle = s.middle.indexCount > 0 ? plan({{s.middle, HitKind::Plant, false}}) : shapes.near;
        }
        plantShapes_.push_back(shapes);
    }
    for (std::size_t i = 0; i < world.cars.size(); ++i) {
        const CarModel& car = world.cars[i];
        CarShapes& shapes = carShapes_[i];
        shapes.body = plan({{car.body, HitKind::Car, true}});
        shapes.farBody = plan({{car.farBody, HitKind::Car, true}});
        shapes.glass = plan({{car.glass, HitKind::Glass, false}});  // the shader tells windows from lamp covers
        for (std::size_t k = 0; k < 2; ++k) {
            shapes.wheel[k] = plan({{car.wheel[k], HitKind::Car, true}});
            shapes.farWheel[k] = plan({{car.farWheel[k], HitKind::Car, true}});
        }
        for (std::size_t k = 0; k < 4; ++k) shapes.hub[k] = plan({{car.hub[k], HitKind::Car, true}});
    }
}

void RayTracer::buildBottomLevel(const Scene& scene, Fault fault) {
    const auto start = std::chrono::steady_clock::now();
    records_ = device_.createBuffer(bytesOf(recordTable_).size(), VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, false, "Geometry records");
    device_.upload(records_, 0, bytesOf(recordTable_));

    struct Job {
        std::vector<VkAccelerationStructureGeometryKHR> geometries;
        std::vector<VkAccelerationStructureBuildRangeInfoKHR> ranges;
        VkAccelerationStructureBuildGeometryInfoKHR info{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR};
        VkAccelerationStructureBuildSizesInfoKHR sizes{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_SIZES_INFO_KHR};
        VkDeviceSize scratch{};
    };
    std::vector<Job> jobs(plans_.size());
    VkDeviceSize triangles = 0;
    for (std::size_t i = 0; i < plans_.size(); ++i) {
        Job& job = jobs[i];
        std::vector<std::uint32_t> counts;
        for (const Geometry& part : plans_[i]) {
            VkAccelerationStructureGeometryKHR g{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR};
            g.geometryType = VK_GEOMETRY_TYPE_TRIANGLES_KHR;
            g.flags = part.opaque ? VK_GEOMETRY_OPAQUE_BIT_KHR : VK_GEOMETRY_NO_DUPLICATE_ANY_HIT_INVOCATION_BIT_KHR;
            auto& t = g.geometry.triangles = {VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_TRIANGLES_DATA_KHR};
            t.vertexFormat = VK_FORMAT_R32G32B32_SFLOAT;
            t.vertexData.deviceAddress = scene.vertexAddress;
            t.vertexStride = sizeof(Vertex);
            t.maxVertex = std::uint32_t(scene.world.mesh.vertices.size() - 1);
            t.indexType = VK_INDEX_TYPE_UINT32;
            t.indexData.deviceAddress = scene.indexAddress;
            job.geometries.push_back(g);
            const std::uint32_t count = part.range.indexCount / 3;
            job.ranges.push_back({count, part.range.firstIndex * std::uint32_t(sizeof(std::uint32_t)), 0, 0});
            counts.push_back(count);
            triangles += count;
        }
        job.info.type = VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR;
        job.info.flags = VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_TRACE_BIT_KHR | VK_BUILD_ACCELERATION_STRUCTURE_ALLOW_COMPACTION_BIT_KHR;
        job.info.mode = VK_BUILD_ACCELERATION_STRUCTURE_MODE_BUILD_KHR;
        job.info.geometryCount = std::uint32_t(job.geometries.size());
        job.info.pGeometries = job.geometries.data();
        api_.buildSizes(device_.handle(), VK_ACCELERATION_STRUCTURE_BUILD_TYPE_DEVICE_KHR, &job.info, counts.data(), &job.sizes);
    }

    VkQueryPoolCreateInfo queries{VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO};
    queries.queryType = VK_QUERY_TYPE_ACCELERATION_STRUCTURE_COMPACTED_SIZE_KHR;
    queries.queryCount = std::uint32_t(jobs.size());
    check(vkCreateQueryPool(device_.handle(), &queries, nullptr, &sizes_), "Queries for compacted sizes");

    // Batches share one scratch buffer; after each batch the structures are compacted and the large originals go away.
    bottom_.resize(jobs.size());
    VkDeviceSize before = 0, after = 0;
    for (std::size_t first = 0; first < jobs.size();) {
        std::size_t last = first;
        VkDeviceSize scratchSize = 0;
        while (last < jobs.size()) {
            const VkDeviceSize need = alignUp(jobs[last].sizes.buildScratchSize, api_.scratchAlignment);
            if (last > first && scratchSize + need > kScratchBudget) break;
            jobs[last].scratch = scratchSize;
            scratchSize += need;
            ++last;
        }
        const auto count = std::uint32_t(last - first);
        // The address of the buffer itself is not necessarily aligned.
        Buffer scratch = device_.createBuffer(scratchSize + api_.scratchAlignment, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | kAddress, false, "Scratch memory");
        try {
            const VkDeviceAddress base = alignUp(device_.address(scratch), api_.scratchAlignment);
            std::vector<VkAccelerationStructureBuildGeometryInfoKHR> infos;
            std::vector<const VkAccelerationStructureBuildRangeInfoKHR*> ranges;
            std::vector<VkAccelerationStructureKHR> handles;
            for (std::size_t i = first; i < last; ++i) {
                uncompacted_.push_back(createStructure(VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR, jobs[i].sizes.accelerationStructureSize));
                before += jobs[i].sizes.accelerationStructureSize;
                jobs[i].info.dstAccelerationStructure = uncompacted_.back().handle;
                jobs[i].info.scratchData.deviceAddress = base + jobs[i].scratch;
                infos.push_back(jobs[i].info);
                ranges.push_back(jobs[i].ranges.data());
                handles.push_back(uncompacted_.back().handle);
            }
            device_.immediate([&](VkCommandBuffer cmd) {
                vkCmdResetQueryPool(cmd, sizes_, 0, count);
                api_.build(cmd, count, infos.data(), ranges.data());
                memoryBarrier(cmd, VK_PIPELINE_STAGE_2_ACCELERATION_STRUCTURE_BUILD_BIT_KHR, VK_ACCESS_2_ACCELERATION_STRUCTURE_WRITE_BIT_KHR,
                              VK_PIPELINE_STAGE_2_ACCELERATION_STRUCTURE_BUILD_BIT_KHR, VK_ACCESS_2_ACCELERATION_STRUCTURE_READ_BIT_KHR);
                api_.writeProperties(cmd, count, handles.data(), VK_QUERY_TYPE_ACCELERATION_STRUCTURE_COMPACTED_SIZE_KHR, sizes_, 0);
            });
            if (fault == Fault::Build) throw GfxError("simulated failure while the acceleration structures are being built");
            std::vector<VkDeviceSize> compacted(count);
            check(vkGetQueryPoolResults(device_.handle(), sizes_, 0, count, compacted.size() * sizeof(VkDeviceSize), compacted.data(), sizeof(VkDeviceSize),
                                        VK_QUERY_RESULT_64_BIT | VK_QUERY_RESULT_WAIT_BIT),
                  "Reading compacted sizes");
            for (std::size_t i = first; i < last; ++i) {
                bottom_[i] = createStructure(VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR, compacted[i - first]);
                after += compacted[i - first];
            }
            device_.immediate([&](VkCommandBuffer cmd) {
                for (std::size_t i = first; i < last; ++i) {
                    VkCopyAccelerationStructureInfoKHR copy{VK_STRUCTURE_TYPE_COPY_ACCELERATION_STRUCTURE_INFO_KHR};
                    copy.src = handles[i - first];
                    copy.dst = bottom_[i].handle;
                    copy.mode = VK_COPY_ACCELERATION_STRUCTURE_MODE_COMPACT_KHR;
                    api_.copy(cmd, &copy);
                }
                memoryBarrier(cmd, VK_PIPELINE_STAGE_2_ACCELERATION_STRUCTURE_BUILD_BIT_KHR, VK_ACCESS_2_ACCELERATION_STRUCTURE_WRITE_BIT_KHR,
                              VK_PIPELINE_STAGE_2_ACCELERATION_STRUCTURE_BUILD_BIT_KHR | VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT, VK_ACCESS_2_ACCELERATION_STRUCTURE_READ_BIT_KHR);
            });
        } catch (...) {
            device_.destroy(scratch);
            throw;
        }
        device_.destroy(scratch);
        for (Structure& s : uncompacted_) destroy(s);
        uncompacted_.clear();
        first = last;
    }
    vkDestroyQueryPool(device_.handle(), sizes_, nullptr);
    sizes_ = {};
    plans_.clear();
    log::info("Ray tracing: {} bottom-level structures, {} geometries, {:.2f} M triangles, {} MB ({} MB before compaction), built in {:.0f} ms", bottom_.size(), recordTable_.size(),
              double(triangles) * 1e-6, after >> 20, before >> 20, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count());
}

void RayTracer::createTopLevel(const Scene& scene) {
    const VkDevice d = device_.handle();
    std::vector<VkDescriptorSetLayoutBinding> bindings{{0, VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr}};
    for (std::uint32_t i = 1; i <= 4; ++i) bindings.push_back({i, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr});
    VkDescriptorSetLayoutCreateInfo setInfo{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    setInfo.bindingCount = std::uint32_t(bindings.size());
    setInfo.pBindings = bindings.data();
    check(vkCreateDescriptorSetLayout(d, &setInfo, nullptr, &setLayout_), "Layout of the ray tracing set");

    // Sets 0 and 1 and the push constants match the raster layout: whatever the renderer has bound stays valid.
    const std::array layouts{pipelines_.sceneSetLayout(), pipelines_.passSetLayout(), setLayout_};
    const VkPushConstantRange push = PipelineLibrary::pushRange();
    VkPipelineLayoutCreateInfo layoutInfo{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    layoutInfo.setLayoutCount = std::uint32_t(layouts.size());
    layoutInfo.pSetLayouts = layouts.data();
    layoutInfo.pushConstantRangeCount = 1;
    layoutInfo.pPushConstantRanges = &push;
    check(vkCreatePipelineLayout(d, &layoutInfo, nullptr, &layout_), "Pipeline layout of ray tracing");

    const std::array poolSizes{VkDescriptorPoolSize{VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR, kFrames}, VkDescriptorPoolSize{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 4 * kFrames}};
    VkDescriptorPoolCreateInfo poolInfo{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    poolInfo.maxSets = kFrames;
    poolInfo.poolSizeCount = std::uint32_t(poolSizes.size());
    poolInfo.pPoolSizes = poolSizes.data();
    check(vkCreateDescriptorPool(d, &poolInfo, nullptr, &pool_), "Descriptor pool of ray tracing");

    const VkAccelerationStructureGeometryKHR geometry = instanceGeometry(0);
    const VkAccelerationStructureBuildGeometryInfoKHR info = topLevelInfo(geometry);
    VkAccelerationStructureBuildSizesInfoKHR sizes{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_SIZES_INFO_KHR};
    constexpr std::uint32_t most = kMaxInstances;
    api_.buildSizes(d, VK_ACCELERATION_STRUCTURE_BUILD_TYPE_DEVICE_KHR, &info, &most, &sizes);
    for (Frame& f : frames_) {
        f.instances = device_.createBuffer(VkDeviceSize(kMaxInstances) * sizeof(VkAccelerationStructureInstanceKHR), VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_BIT_KHR | kAddress,
                                           true, "Instance list");
        f.scratch = device_.createBuffer(sizes.buildScratchSize + api_.scratchAlignment, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | kAddress, false, "Scratch memory of the top level");
        f.top = createStructure(VK_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL_KHR, sizes.accelerationStructureSize);
        VkDescriptorSetAllocateInfo allocate{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
        allocate.descriptorPool = pool_;
        allocate.descriptorSetCount = 1;
        allocate.pSetLayouts = &setLayout_;
        check(vkAllocateDescriptorSets(d, &allocate, &f.set), "Ray tracing set");

        const VkWriteDescriptorSetAccelerationStructureKHR structure{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET_ACCELERATION_STRUCTURE_KHR, nullptr, 1, &f.top.handle};
        const std::array<VkDescriptorBufferInfo, 4> buffers{
            {{scene.vertices, 0, VK_WHOLE_SIZE}, {scene.indices, 0, VK_WHOLE_SIZE}, {records_.handle, 0, VK_WHOLE_SIZE}, {scene.plants, 0, VK_WHOLE_SIZE}}};
        std::array<VkWriteDescriptorSet, 5> writes{};
        for (std::uint32_t i = 0; i < writes.size(); ++i) {
            writes[i] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
            writes[i].dstSet = f.set;
            writes[i].dstBinding = i;
            writes[i].descriptorCount = 1;
            writes[i].descriptorType = i == 0 ? VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR : VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
            if (i == 0) writes[i].pNext = &structure;
            else writes[i].pBufferInfo = &buffers[i - 1];
        }
        vkUpdateDescriptorSets(d, std::uint32_t(writes.size()), writes.data(), 0, nullptr);
    }
}

void RayTracer::createPipelines(Fault fault) {
    GraphicsDesc desc;
    desc.vertex = "mesh.vert";
    desc.colors = {kRadianceFormat, kGuideFormat};
    desc.depth = kDepthFormat;
    desc.pipelineLayout = layout_;
    const std::string_view folder = fault == Fault::Shaders ? "missing/" : "";
    const auto build = [&](std::string_view name, VkCullModeFlags cull) {
        const std::string fragment = std::format("{}{}.frag", folder, name);
        desc.fragment = fragment;
        desc.cull = cull;
        return pipelines_.graphics(desc);
    };
    car_ = build("trace_car", VK_CULL_MODE_NONE);
    glass_ = build("trace_glass", VK_CULL_MODE_BACK_BIT);
    water_ = build("trace_water", VK_CULL_MODE_BACK_BIT);
    blur_ = pipelines_.compute("trace_blur.comp");
}

// ---------------------------------------------------------------- targets

void RayTracer::destroyTargets() {
    for (Image* image : {&radiance_, &guide_, &depth_}) device_.destroy(*image);
    for (VkDescriptorSet& set : blurSets_) {
        pipelines_.freePassSet(set);
        set = {};
    }
}

void RayTracer::resize(VkExtent2D picture, int quality) {
    destroyTargets();
    if (picture.width == 0 || picture.height == 0) return;
    constexpr std::array<std::uint32_t, 3> quarters{2, 3, 4}, rays{1, 2, 4};
    const auto step = std::size_t(std::clamp(quality, 0, 2));
    const std::uint32_t scale = quarters[step];
    raysPerPixel_ = float(rays[step]);
    const VkExtent2D size{std::max(picture.width * scale / 4, 1u), std::max(picture.height * scale / 4, 1u)};
    levels_ = std::min(kLevels, mipCount(size.width, size.height));
    constexpr VkImageUsageFlags color = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
    radiance_ = device_.createImage({kRadianceFormat, size.width, size.height, levels_, 1, VK_SAMPLE_COUNT_1_BIT, color | VK_IMAGE_USAGE_STORAGE_BIT, false, false, VK_FORMAT_UNDEFINED, "Traced radiance"});
    guide_ = device_.createImage({kGuideFormat, size.width, size.height, 1, 1, VK_SAMPLE_COUNT_1_BIT, color, false, false, VK_FORMAT_UNDEFINED, "Traced surfaces"});
    depth_ = device_.createImage({kDepthFormat, size.width, size.height, 1, 1, VK_SAMPLE_COUNT_1_BIT, VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT, false, false, VK_FORMAT_UNDEFINED, "Depth of traced surfaces"});
    sharp_ = device_.createView(radiance_, VK_IMAGE_VIEW_TYPE_2D, {0, 1});
    VkImageView source = sharp_;
    for (std::uint32_t i = 1; i < levels_; ++i) {
        const VkImageView target = device_.createView(radiance_, VK_IMAGE_VIEW_TYPE_2D, {i, 1});
        blurSets_[i - 1] = pipelines_.allocatePassSet();
        pipelines_.writePass(blurSets_[i - 1], std::array{PassInput::sampled(0, source, samplers_.clamp), PassInput::storage(6, target)});
        source = target;
    }
}

// ---------------------------------------------------------------- frame

VkAccelerationStructureInstanceKHR RayTracer::instance(const Shape& shape, const Mat4& place, std::uint32_t object, std::uint32_t mask) const {
    VkAccelerationStructureInstanceKHR i{};
    for (std::size_t column = 0; column < 4; ++column) {
        const Vec4& c = place.col[column];
        i.transform.matrix[0][column] = c.x;
        i.transform.matrix[1][column] = c.y;
        i.transform.matrix[2][column] = c.z;
    }
    i.instanceCustomIndex = object & 0xFFFFFFu;
    i.mask = mask & 0xFFu;
    i.instanceShaderBindingTableRecordOffset = shape.firstRecord & 0xFFFFFFu;
    i.accelerationStructureReference = bottom_[shape.structure].address;
    return i;
}

void RayTracer::place(std::uint32_t frame, const Vec3& eye, std::span<const CarPlace> cars) {
    Frame& f = frames_[frame];
    auto* out = f.instances.as<VkAccelerationStructureInstanceKHR>();
    std::uint32_t count = 0;
    const auto add = [&](const Shape& shape, const Mat4& at, std::uint32_t object, std::uint32_t mask) {
        if (count < kMaxInstances) out[count++] = instance(shape, at, object, mask);
    };
    for (const auto& [shape, mask] : statics_) add(shape, Mat4{}, 0, mask);
    for (std::uint32_t i = 0; i < cars.size(); ++i) {
        const CarPlace& car = cars[i];
        const CarShapes& shapes = carShapes_[car.model];
        add(car.detailed ? shapes.body : shapes.farBody, car.body, i, kCarMask);
        add(shapes.glass, car.body, i, kGlassMask);
        for (std::size_t w = 0; w < 4; ++w) {
            add((car.detailed ? shapes.wheel : shapes.farWheel)[w / 2], car.wheels[w], i, kCarMask);
            if (car.detailed) add(shapes.hub[w], car.hubs[w], i, kCarMask);
        }
    }
    // Plants from the nearest cell to the farthest: if the list ever fills up, only the most distant trees are missing.
    nearCells_.clear();
    for (const PlantCell& cell : world_.cells) {
        if (world_.species[cell.species].grass) continue;
        const float away = std::max(distance(cell.bounds.center(), eye) - length(cell.bounds.extent()) * 0.5f, 0.0f);
        if (away < kPlantReach) nearCells_.emplace_back(away, &cell);
    }
    std::ranges::sort(nearCells_, {}, &std::pair<float, const PlantCell*>::first);
    for (const auto& [away, cell] : nearCells_) {
        const PlantSpecies& species = world_.species[cell->species];
        const PlantShapes& shapes = plantShapes_[cell->species];
        const Shape& shape = away < species.middleDistance * 0.5f ? shapes.near : shapes.middle;
        for (std::uint32_t i = cell->firstInstance; i < cell->firstInstance + cell->count; ++i) {
            const Instance& plant = world_.instances[i];
            const float s = plant.position.w, c = plant.rotation.x * s, n = plant.rotation.y * s;
            add(shape, {{Vec4{c, 0, n, 0}, Vec4{0, s, 0, 0}, Vec4{-n, 0, c, 0}, Vec4{plant.position.xyz(), 1}}}, i, kPlantMask);
        }
    }
    f.count = instanceCount_ = count;
}

void RayTracer::recordStructure(VkCommandBuffer cmd, std::uint32_t frame) const {
    const Frame& f = frames_[frame];
    const VkAccelerationStructureGeometryKHR geometry = instanceGeometry(device_.address(f.instances));
    VkAccelerationStructureBuildGeometryInfoKHR info = topLevelInfo(geometry);
    info.dstAccelerationStructure = f.top.handle;
    info.scratchData.deviceAddress = alignUp(device_.address(f.scratch), api_.scratchAlignment);
    const VkAccelerationStructureBuildRangeInfoKHR range{f.count, 0, 0, 0};
    const VkAccelerationStructureBuildRangeInfoKHR* ranges = &range;
    // The fence of this frame slot has already proved that nobody reads the previous structure. The host has written the list before the submission.
    api_.build(cmd, 1, &info, &ranges);
    memoryBarrier(cmd, VK_PIPELINE_STAGE_2_ACCELERATION_STRUCTURE_BUILD_BIT_KHR, VK_ACCESS_2_ACCELERATION_STRUCTURE_WRITE_BIT_KHR, VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
                  VK_ACCESS_2_ACCELERATION_STRUCTURE_READ_BIT_KHR);
}

void RayTracer::begin(VkCommandBuffer cmd, std::uint32_t frame) const {
    barrier(cmd, radiance_, use::kDiscard, use::kColorWrite, {0, 1});
    barrier(cmd, guide_, use::kDiscard, use::kColorWrite);
    barrier(cmd, depth_, use::kDiscard, use::kDepthWrite);
    std::array<VkRenderingAttachmentInfo, 2> colors{};
    for (std::size_t i = 0; i < colors.size(); ++i) {
        colors[i] = {VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
        colors[i].imageView = i == 0 ? sharp_ : guide_.view;
        colors[i].imageLayout = use::kColorWrite.layout;
        colors[i].loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
        colors[i].storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    }
    VkRenderingAttachmentInfo depth{VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
    depth.imageView = depth_.view;
    depth.imageLayout = use::kDepthWrite.layout;
    depth.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
    depth.storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
    VkRenderingInfo info{VK_STRUCTURE_TYPE_RENDERING_INFO};
    info.renderArea = {{0, 0}, extent()};
    info.layerCount = 1;
    info.colorAttachmentCount = std::uint32_t(colors.size());
    info.pColorAttachments = colors.data();
    info.pDepthAttachment = &depth;
    vkCmdBeginRendering(cmd, &info);
    const VkViewport viewport{0, 0, float(extent().width), float(extent().height), 0, 1};
    vkCmdSetViewport(cmd, 0, 1, &viewport);
    vkCmdSetScissor(cmd, 0, 1, &info.renderArea);
    vkCmdSetFrontFace(cmd, VK_FRONT_FACE_COUNTER_CLOCKWISE);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout_, 2, 1, &frames_[frame].set, 0, nullptr);
}

void RayTracer::end(VkCommandBuffer cmd) const {
    vkCmdEndRendering(cmd);
    barrier(cmd, radiance_, use::kColorWrite, use::kSampled, {0, 1});
    barrier(cmd, guide_, use::kColorWrite, use::kSampled);
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, blur_);
    for (std::uint32_t i = 1; i < levels_; ++i) {
        barrier(cmd, radiance_, use::kDiscard, use::kStorage, {i, 1});
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pipelines_.layout(), 1, 1, &blurSets_[i - 1], 0, nullptr);
        const Vec4 options{i == 1 ? 1.0f : 0.0f, 0, 0, 0};
        const VkPushConstantRange push = PipelineLibrary::pushRange();
        vkCmdPushConstants(cmd, pipelines_.layout(), push.stageFlags, 0, sizeof(options), &options);
        vkCmdDispatch(cmd, (std::max(extent().width >> i, 1u) + 7) / 8, (std::max(extent().height >> i, 1u) + 7) / 8, 1);
        barrier(cmd, radiance_, use::kStorage, use::kSampled, {i, 1});
    }
}

}  // namespace kromka::gfx
