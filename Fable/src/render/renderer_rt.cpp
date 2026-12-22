// Renderer: hardware ray tracing. Bottom-level structures for the static world, the vegetation
// types and the car parts are built once; the top-level structure is rebuilt every frame from the
// static instances and the current transforms of the cars. None of this exists in raster mode.
#include <algorithm>
#include <cstring>

#include "../core/log.h"
#include "renderer.h"

namespace hr {
namespace {

const uint32_t kMaskWorld = 1, kMaskTrees = 2, kMaskCars = 4, kMaskGlass = 8;
const char* kRtShaders[3] = {"road_rt.frag", "car_rt.frag", "glass_rt.frag"};

VkTransformMatrixKHR toVk(const Mat4& m) {
    VkTransformMatrixKHR t;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 4; ++c) t.matrix[r][c] = m.at(r, c);
    return t;
}

VkDeviceSize alignUp(VkDeviceSize v, VkDeviceSize a) { return a > 1 ? (v + a - 1) / a * a : v; }

}  // namespace

bool Renderer::createRayTracing(const RenderInit& scene, std::string& why) {
    Gpu& g = *gpu_;
    VkDevice dev = g.dev;
    const World& world = *scene.world;
    RtCaps caps = g.rtCaps;

    // ---- shader binaries (the raster path never needs them and runs without the files)
    caps.shadersPresent = true;
    for (int i = 0; i < 3; ++i) {
        std::string err;
        shRt_[i] = g.loadShader(shaderDir_ + "/" + kRtShaders[i] + ".spv", err);
        if (!shRt_[i]) caps.shadersPresent = false;
    }
    if (g.rtSimulateMissing == "shaders") caps.shadersPresent = false;

    // ---- geometry: one vertex array and one index array for everything the rays can hit
    std::vector<Vertex> verts;
    std::vector<uint32_t> idx;
    std::vector<RtEntryGpu> entries;
    struct BlasInput {
        uint32_t vertexBase = 0, vertexCount = 0;
        uint32_t indexBase[3] = {0, 0, 0}, triangles[3] = {0, 0, 0};
        int geometries = 1;
    };
    std::vector<BlasInput> inputs;
    {   // static world: geometry 0 = barriers / buildings / gallery, 1 = road surfaces, 2 = terrain
        BlasInput in;
        in.vertexBase = 0;
        in.vertexCount = static_cast<uint32_t>(world.mesh.v.size());
        in.geometries = 3;
        verts.insert(verts.end(), world.mesh.v.begin(), world.mesh.v.end());
        for (int geo = 0; geo < 3; ++geo) {
            in.indexBase[geo] = static_cast<uint32_t>(idx.size());
            for (const StaticBatch& b : world.batches) {
                if (!b.inReflections) continue;
                const int pass = static_cast<int>(b.pass);
                if (pass != geo) continue;                     // (the sea, pass 3, is left to the sky fallback)
                for (uint32_t k = 0; k + 2 < b.indexCount; k += 3) {
                    const uint32_t i0 = world.mesh.i[b.firstIndex + k];
                    if (geo == 0 && world.mesh.v[i0].m0 == 4) continue;   // chain-link fences are alpha-tested cut-outs: not in the structure
                    idx.push_back(i0);
                    idx.push_back(world.mesh.i[b.firstIndex + k + 1]);
                    idx.push_back(world.mesh.i[b.firstIndex + k + 2]);
                }
            }
            in.triangles[geo] = (static_cast<uint32_t>(idx.size()) - in.indexBase[geo]) / 3;
        }
        rtEntryWorld_ = static_cast<uint32_t>(entries.size());
        entries.push_back({{in.indexBase[0], in.indexBase[1], in.indexBase[2], 0}, in.vertexBase, 0, 0, 0});
        inputs.push_back(in);
    }
    const uint32_t treeVertexBase = static_cast<uint32_t>(verts.size());
    const uint32_t treeIndexBase = static_cast<uint32_t>(idx.size());
    verts.insert(verts.end(), world.treeMesh.v.begin(), world.treeMesh.v.end());
    idx.insert(idx.end(), world.treeMesh.i.begin(), world.treeMesh.i.end());
    rtEntryTree_ = static_cast<uint32_t>(entries.size());
    for (const TreeType& t : world.treeTypes) {     // the low-detail mesh of every vegetation type, shared by its instances
        BlasInput in;
        in.vertexBase = treeVertexBase;
        in.vertexCount = static_cast<uint32_t>(world.treeMesh.v.size());
        in.indexBase[0] = treeIndexBase + t.firstIndex[1];
        in.triangles[0] = t.indexCount[1] / 3;
        entries.push_back({{in.indexBase[0], 0, 0, 0}, in.vertexBase, 1, 0, 0});
        inputs.push_back(in);
    }
    rtEntryCar_ = static_cast<uint32_t>(entries.size());
    for (int c = 0; c < scene.carCount; ++c) {      // every car: body (with interior and details), glazing, one wheel
        const CarModel& m = scene.cars[c];
        const uint32_t vb = static_cast<uint32_t>(verts.size()), ib = static_cast<uint32_t>(idx.size());
        verts.insert(verts.end(), m.mesh.v.begin(), m.mesh.v.end());
        idx.insert(idx.end(), m.mesh.i.begin(), m.mesh.i.end());
        const CarPart* parts[3] = {&m.body, &m.glass, &m.wheel};
        for (int k = 0; k < 3; ++k) {
            BlasInput in;
            in.vertexBase = vb;
            in.vertexCount = static_cast<uint32_t>(m.mesh.v.size());
            in.indexBase[0] = ib + parts[k]->firstIndex;
            in.triangles[0] = parts[k]->indexCount / 3;
            entries.push_back({{in.indexBase[0], 0, 0, 0}, vb, k == 1 ? 3u : 2u, static_cast<uint32_t>(c), 0});
            inputs.push_back(in);
        }
    }

    // ---- instances that never move: the world and the vegetation near the road
    std::vector<int> treeType(world.trees.size(), 0);
    for (const TreeBatch& b : world.treeBatches)
        for (uint32_t k = 0; k < b.count; ++k) treeType[b.first + k] = b.type;
    rtStatic_.clear();
    auto instance = [&](const VkTransformMatrixKHR& t, uint32_t custom, uint32_t mask, size_t blasIndex) {
        VkAccelerationStructureInstanceKHR in{};
        in.transform = t;
        in.instanceCustomIndex = custom & 0xFFFFFFu;
        in.mask = mask & 0xFFu;
        in.flags = VK_GEOMETRY_INSTANCE_TRIANGLE_FACING_CULL_DISABLE_BIT_KHR;
        in.accelerationStructureReference = blasIndex;        // replaced by the device address once the structures exist
        return in;
    };
    rtStatic_.push_back(instance(toVk(Mat4{}), rtEntryWorld_, kMaskWorld, 0));
    for (uint32_t ti : world.reflectTrees) {
        const TreeInstance& t = world.trees[ti];
        const int type = treeType[ti];
        if (inputs[static_cast<size_t>(rtEntryTree_) + static_cast<size_t>(type)].triangles[0] == 0) continue;
        const float c = std::cos(t.yaw), s = std::sin(t.yaw), sc = t.scale;
        VkTransformMatrixKHR m{};   // the same yaw, scale and lean as shaders/tree.vert (without the wind sway)
        m.matrix[0][0] = c * sc; m.matrix[0][1] = t.tiltX * sc; m.matrix[0][2] = s * sc; m.matrix[0][3] = t.x;
        m.matrix[1][0] = 0.0f; m.matrix[1][1] = sc; m.matrix[1][2] = 0.0f; m.matrix[1][3] = t.y;
        m.matrix[2][0] = -s * sc; m.matrix[2][1] = t.tiltZ * sc; m.matrix[2][2] = c * sc; m.matrix[2][3] = t.z;
        const uint32_t hue = static_cast<uint32_t>(clampf(t.hue, 0.0f, 1.0f) * 255.0f + 0.5f);
        rtStatic_.push_back(instance(m, (rtEntryTree_ + static_cast<uint32_t>(type)) | (hue << 8), kMaskTrees, static_cast<size_t>(rtEntryTree_) + static_cast<size_t>(type)));
    }
    rtMaxInstances_ = static_cast<uint32_t>(rtStatic_.size()) + static_cast<uint32_t>(kMaxCars) * 6u;

    // ---- sizes first: the decision needs the memory the structures will take
    const VkBuildAccelerationStructureFlagsKHR staticFlags = VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_TRACE_BIT_KHR;
    const VkBuildAccelerationStructureFlagsKHR tlasFlags = VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_BUILD_BIT_KHR;
    struct BlasBuild {
        VkAccelerationStructureGeometryKHR geo[3];
        uint32_t counts[3];
        VkAccelerationStructureBuildGeometryInfoKHR info;
        VkAccelerationStructureBuildSizesInfoKHR sizes;
    };
    std::vector<BlasBuild> builds(inputs.size());
    VkDeviceSize asBytes = 0, maxScratch = 0;
    uint64_t largest = 0;
    if (caps.deviceProcedures) {
        for (size_t i = 0; i < inputs.size(); ++i) {
            const BlasInput& in = inputs[i];
            BlasBuild& b = builds[i];
            for (int k = 0; k < in.geometries; ++k) {
                b.geo[k] = VkAccelerationStructureGeometryKHR{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR};
                b.geo[k].geometryType = VK_GEOMETRY_TYPE_TRIANGLES_KHR;
                b.geo[k].flags = VK_GEOMETRY_OPAQUE_BIT_KHR;
                auto& tr = b.geo[k].geometry.triangles;
                tr.sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_TRIANGLES_DATA_KHR;
                tr.vertexFormat = VK_FORMAT_R32G32B32_SFLOAT;
                tr.vertexStride = sizeof(Vertex);
                tr.maxVertex = in.vertexCount > 0 ? in.vertexCount - 1 : 0;
                tr.indexType = VK_INDEX_TYPE_UINT32;
                b.counts[k] = in.triangles[k];
                largest = std::max<uint64_t>(largest, in.triangles[k]);
            }
            b.info = VkAccelerationStructureBuildGeometryInfoKHR{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR};
            b.info.type = VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR;
            b.info.flags = staticFlags;
            b.info.mode = VK_BUILD_ACCELERATION_STRUCTURE_MODE_BUILD_KHR;
            b.info.geometryCount = static_cast<uint32_t>(in.geometries);
            b.info.pGeometries = b.geo;
            b.sizes = VkAccelerationStructureBuildSizesInfoKHR{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_SIZES_INFO_KHR};
            g.rt.buildSizes(dev, VK_ACCELERATION_STRUCTURE_BUILD_TYPE_DEVICE_KHR, &b.info, b.counts, &b.sizes);
            asBytes += b.sizes.accelerationStructureSize;
            maxScratch = std::max(maxScratch, b.sizes.buildScratchSize);
        }
    }
    VkAccelerationStructureGeometryKHR tlasGeo{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR};
    tlasGeo.geometryType = VK_GEOMETRY_TYPE_INSTANCES_KHR;
    tlasGeo.flags = VK_GEOMETRY_OPAQUE_BIT_KHR;
    tlasGeo.geometry.instances.sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_INSTANCES_DATA_KHR;
    VkAccelerationStructureBuildGeometryInfoKHR tlasInfo{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR};
    tlasInfo.type = VK_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL_KHR;
    tlasInfo.flags = tlasFlags;
    tlasInfo.mode = VK_BUILD_ACCELERATION_STRUCTURE_MODE_BUILD_KHR;
    tlasInfo.geometryCount = 1;
    tlasInfo.pGeometries = &tlasGeo;
    VkAccelerationStructureBuildSizesInfoKHR tlasSizes{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_SIZES_INFO_KHR};
    if (caps.deviceProcedures) {
        g.rt.buildSizes(dev, VK_ACCELERATION_STRUCTURE_BUILD_TYPE_DEVICE_KHR, &tlasInfo, &rtMaxInstances_, &tlasSizes);
        asBytes += (tlasSizes.accelerationStructureSize + tlasSizes.buildScratchSize + rtMaxInstances_ * sizeof(VkAccelerationStructureInstanceKHR)) * kFrames;
    }
    RtNeeds needs;
    needs.instances = rtMaxInstances_;
    needs.geometriesPerBlas = 3;
    needs.largestBlasPrimitives = largest;
    needs.memoryBytes = asBytes + maxScratch + verts.size() * sizeof(Vertex) + idx.size() * sizeof(uint32_t);
    caps.memoryBudgetBytes = g.deviceLocalBudget();
    if (g.rtSimulateMissing == "memory") caps.memoryBudgetBytes = 8ull << 20;
    RtDecision d = decideRt(settings.rtRequest, caps, needs, 1);
    if (d.effective != RtPath::RayQuery) {
        const size_t colon = d.reason.find(": ");
        why = colon == std::string::npos ? d.reason : d.reason.substr(colon + 2);
        return false;
    }

    // ---- buffers
    const VkBufferUsageFlags geoUsage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_BIT_KHR | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT;
    rtVtx_ = g.uploadBuffer(verts.data(), verts.size() * sizeof(Vertex), geoUsage);
    rtIdx_ = g.uploadBuffer(idx.data(), idx.size() * sizeof(uint32_t), geoUsage);
    rtEntries_ = g.uploadBuffer(entries.data(), entries.size() * sizeof(RtEntryGpu), VK_BUFFER_USAGE_STORAGE_BUFFER_BIT);
    if (!rtVtx_.buffer || !rtIdx_.buffer || !rtEntries_.buffer || !rtVtx_.memory || !rtIdx_.memory) {
        why = "out of GPU memory for the ray-tracing geometry";
        return false;
    }
    const VkDeviceAddress vtxAddr = g.bufferAddress(rtVtx_), idxAddr = g.bufferAddress(rtIdx_);
    rtMemory_ = rtVtx_.size + rtIdx_.size;

    // ---- bottom-level structures (built once; scratch memory aligned as the device asks)
    const VkDeviceSize scratchAlign = std::max<VkDeviceSize>(caps.minScratchAlignment, 1);
    GpuBuffer scratch = g.createBuffer(maxScratch + scratchAlign, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT, false);
    if (!scratch.memory) { why = "out of GPU memory for the build scratch buffer"; g.destroyBuffer(scratch); return false; }
    const VkDeviceAddress scratchAddr = alignUp(g.bufferAddress(scratch), scratchAlign);
    blas_.assign(inputs.size(), Blas{});
    for (size_t i = 0; i < inputs.size(); ++i) {
        const BlasInput& in = inputs[i];
        BlasBuild& b = builds[i];
        Blas& out = blas_[i];
        out.buffer = g.createBuffer(b.sizes.accelerationStructureSize, VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_STORAGE_BIT_KHR | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT, false);
        if (!out.buffer.memory) { why = "out of GPU memory for an acceleration structure"; g.destroyBuffer(scratch); return false; }
        VkAccelerationStructureCreateInfoKHR ci{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_CREATE_INFO_KHR};
        ci.buffer = out.buffer.buffer;
        ci.size = b.sizes.accelerationStructureSize;
        ci.type = VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR;
        if (g.rt.create(dev, &ci, nullptr, &out.handle) != VK_SUCCESS) { why = "vkCreateAccelerationStructureKHR failed"; g.destroyBuffer(scratch); return false; }
        VkAccelerationStructureBuildRangeInfoKHR ranges[3]{};
        for (int k = 0; k < in.geometries; ++k) {
            auto& tr = b.geo[k].geometry.triangles;
            tr.vertexData.deviceAddress = vtxAddr + static_cast<VkDeviceAddress>(in.vertexBase) * sizeof(Vertex);
            tr.indexData.deviceAddress = idxAddr + static_cast<VkDeviceAddress>(in.indexBase[k]) * sizeof(uint32_t);
            ranges[k].primitiveCount = in.triangles[k];
        }
        b.info.dstAccelerationStructure = out.handle;
        b.info.scratchData.deviceAddress = scratchAddr;
        const VkAccelerationStructureBuildRangeInfoKHR* pRanges = ranges;
        VkCommandBuffer cmd = g.beginOneTime();
        g.rt.cmdBuild(cmd, 1, &b.info, &pRanges);
        g.endOneTime(cmd);                               // waits: the shared scratch buffer is free again for the next build
        VkAccelerationStructureDeviceAddressInfoKHR ai{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_DEVICE_ADDRESS_INFO_KHR};
        ai.accelerationStructure = out.handle;
        out.address = g.rt.address(dev, &ai);
        rtMemory_ += out.buffer.size;
    }
    g.destroyBuffer(scratch);
    for (VkAccelerationStructureInstanceKHR& in : rtStatic_) in.accelerationStructureReference = blas_[static_cast<size_t>(in.accelerationStructureReference)].address;

    // ---- descriptor layout, pipeline layout and per-frame top-level structures
    {
        std::vector<VkDescriptorSetLayoutBinding> b;
        b.push_back({0, VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr});
        for (uint32_t i = 1; i <= 3; ++i) b.push_back({i, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr});
        rtSetLayout_ = g.createSetLayout(b);
        VkDescriptorSetLayout sets[2] = {sceneSetLayout_, rtSetLayout_};
        VkPushConstantRange pr{VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(ScenePush)};
        VkPipelineLayoutCreateInfo pl{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
        pl.setLayoutCount = 2;
        pl.pSetLayouts = sets;
        pl.pushConstantRangeCount = 1;
        pl.pPushConstantRanges = &pr;
        vkCreatePipelineLayout(dev, &pl, nullptr, &sceneRtPL_);
        VkDescriptorPoolSize sizes[2] = {{VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR, kFrames}, {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 3 * kFrames}};
        VkDescriptorPoolCreateInfo dp{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
        dp.maxSets = kFrames;
        dp.poolSizeCount = 2;
        dp.pPoolSizes = sizes;
        vkCreateDescriptorPool(dev, &dp, nullptr, &rtPool_);
    }
    for (FrameRes& f : frames_) {
        f.rtInstances = g.createBuffer(static_cast<VkDeviceSize>(rtMaxInstances_) * sizeof(VkAccelerationStructureInstanceKHR),
                                       VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_BIT_KHR | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT, true);
        f.rtTlasBuffer = g.createBuffer(tlasSizes.accelerationStructureSize, VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_STORAGE_BIT_KHR | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT, false);
        f.rtScratch = g.createBuffer(tlasSizes.buildScratchSize + scratchAlign, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT, false);
        if (!f.rtInstances.mapped || !f.rtTlasBuffer.memory || !f.rtScratch.memory) { why = "out of GPU memory for the top-level structure"; return false; }
        f.rtScratchAddress = alignUp(g.bufferAddress(f.rtScratch), scratchAlign);
        std::memcpy(f.rtInstances.mapped, rtStatic_.data(), rtStatic_.size() * sizeof(VkAccelerationStructureInstanceKHR));
        VkAccelerationStructureCreateInfoKHR ci{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_CREATE_INFO_KHR};
        ci.buffer = f.rtTlasBuffer.buffer;
        ci.size = tlasSizes.accelerationStructureSize;
        ci.type = VK_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL_KHR;
        if (g.rt.create(dev, &ci, nullptr, &f.rtTlas) != VK_SUCCESS) { why = "vkCreateAccelerationStructureKHR failed for the top level"; return false; }
        rtMemory_ += f.rtInstances.size + f.rtTlasBuffer.size + f.rtScratch.size;
        VkDescriptorSetAllocateInfo ai{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
        ai.descriptorPool = rtPool_;
        ai.descriptorSetCount = 1;
        ai.pSetLayouts = &rtSetLayout_;
        vkAllocateDescriptorSets(dev, &ai, &f.rtSet);
        VkWriteDescriptorSetAccelerationStructureKHR was{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET_ACCELERATION_STRUCTURE_KHR};
        was.accelerationStructureCount = 1;
        was.pAccelerationStructures = &f.rtTlas;
        VkDescriptorBufferInfo bi[3] = {{rtEntries_.buffer, 0, VK_WHOLE_SIZE}, {rtIdx_.buffer, 0, VK_WHOLE_SIZE}, {rtVtx_.buffer, 0, VK_WHOLE_SIZE}};
        VkWriteDescriptorSet w[4]{};
        w[0].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        w[0].pNext = &was;
        w[0].dstSet = f.rtSet;
        w[0].dstBinding = 0;
        w[0].descriptorCount = 1;
        w[0].descriptorType = VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR;
        for (uint32_t k = 0; k < 3; ++k) {
            w[k + 1].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
            w[k + 1].dstSet = f.rtSet;
            w[k + 1].dstBinding = k + 1;
            w[k + 1].descriptorCount = 1;
            w[k + 1].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
            w[k + 1].pBufferInfo = &bi[k];
        }
        vkUpdateDescriptorSets(dev, 4, w, 0, nullptr);
    }
    uint64_t tris = 0;
    for (const BlasInput& in : inputs) tris += in.triangles[0] + in.triangles[1] + in.triangles[2];
    logf("Ray tracing: %zu bottom-level structures (%llu triangles), %zu static instances (%zu trees), up to %u instances per frame, %.1f MB.", blas_.size(),
         static_cast<unsigned long long>(tris), rtStatic_.size(), rtStatic_.size() - 1, rtMaxInstances_, static_cast<double>(rtMemory_) / (1024.0 * 1024.0));
    return true;
}

void Renderer::destroyRayTracing() {
    if (!gpu_ || !gpu_->dev) return;
    Gpu& g = *gpu_;
    VkDevice dev = g.dev;
    for (FrameRes& f : frames_) {
        if (f.rtTlas && g.rt.destroy) g.rt.destroy(dev, f.rtTlas, nullptr);
        f.rtTlas = VK_NULL_HANDLE;
        g.destroyBuffer(f.rtInstances);
        g.destroyBuffer(f.rtTlasBuffer);
        g.destroyBuffer(f.rtScratch);
        f.rtSet = VK_NULL_HANDLE;
    }
    for (Blas& b : blas_) {
        if (b.handle && g.rt.destroy) g.rt.destroy(dev, b.handle, nullptr);
        g.destroyBuffer(b.buffer);
    }
    blas_.clear();
    rtStatic_.clear();
    g.destroyBuffer(rtVtx_);
    g.destroyBuffer(rtIdx_);
    g.destroyBuffer(rtEntries_);
    if (rtPool_) vkDestroyDescriptorPool(dev, rtPool_, nullptr);
    if (sceneRtPL_) vkDestroyPipelineLayout(dev, sceneRtPL_, nullptr);
    if (rtSetLayout_) vkDestroyDescriptorSetLayout(dev, rtSetLayout_, nullptr);
    rtPool_ = VK_NULL_HANDLE;
    sceneRtPL_ = VK_NULL_HANDLE;
    rtSetLayout_ = VK_NULL_HANDLE;
    for (VkShaderModule& m : shRt_) {
        if (m) vkDestroyShaderModule(dev, m, nullptr);
        m = VK_NULL_HANDLE;
    }
    rtActive_ = false;
    rtMemory_ = 0;
}

// Rebuilds this frame's top-level structure: the static instances are already in the buffer, the
// cars are written behind them with their current transforms (body, glazing, four wheels each).
void Renderer::updateTopLevel(VkCommandBuffer cmd, const FrameParams& fp) {
    Gpu& g = *gpu_;
    FrameRes& f = frames_[frameIndex_];
    VkAccelerationStructureInstanceKHR* out = static_cast<VkAccelerationStructureInstanceKHR*>(f.rtInstances.mapped) + rtStatic_.size();
    uint32_t count = static_cast<uint32_t>(rtStatic_.size());
    for (int c = 0; c < fp.carCount; ++c) {
        const CarRender& car = fp.cars[c];
        const uint32_t entry = rtEntryCar_ + static_cast<uint32_t>(std::clamp(car.model, 0, carModels_ - 1)) * 3u;
        auto put = [&](const Mat4& m, uint32_t e, uint32_t mask) {
            VkAccelerationStructureInstanceKHR in{};
            in.transform = toVk(m);
            in.instanceCustomIndex = e & 0xFFFFFFu;
            in.mask = mask & 0xFFu;
            in.flags = VK_GEOMETRY_INSTANCE_TRIANGLE_FACING_CULL_DISABLE_BIT_KHR;
            in.accelerationStructureReference = blas_[e].address;
            *out++ = in;
            ++count;
        };
        put(car.body, entry, kMaskCars);
        put(car.body, entry + 1, kMaskGlass);
        for (int w = 0; w < 4; ++w) put(car.wheel[w], entry + 2, kMaskCars);
    }
    VkAccelerationStructureGeometryKHR geo{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR};
    geo.geometryType = VK_GEOMETRY_TYPE_INSTANCES_KHR;
    geo.flags = VK_GEOMETRY_OPAQUE_BIT_KHR;
    geo.geometry.instances.sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_INSTANCES_DATA_KHR;
    geo.geometry.instances.data.deviceAddress = g.bufferAddress(f.rtInstances);
    VkAccelerationStructureBuildGeometryInfoKHR info{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR};
    info.type = VK_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL_KHR;
    info.flags = VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_BUILD_BIT_KHR;
    info.mode = VK_BUILD_ACCELERATION_STRUCTURE_MODE_BUILD_KHR;
    info.geometryCount = 1;
    info.pGeometries = &geo;
    info.dstAccelerationStructure = f.rtTlas;
    info.scratchData.deviceAddress = f.rtScratchAddress;
    VkAccelerationStructureBuildRangeInfoKHR range{};
    range.primitiveCount = count;
    const VkAccelerationStructureBuildRangeInfoKHR* pRange = &range;
    g.rt.cmdBuild(cmd, 1, &info, &pRange);
    // the fragment shaders of this frame read the structure that was just written
    VkMemoryBarrier2 mb{VK_STRUCTURE_TYPE_MEMORY_BARRIER_2};
    mb.srcStageMask = VK_PIPELINE_STAGE_2_ACCELERATION_STRUCTURE_BUILD_BIT_KHR;
    mb.srcAccessMask = VK_ACCESS_2_ACCELERATION_STRUCTURE_WRITE_BIT_KHR;
    mb.dstStageMask = VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT;
    mb.dstAccessMask = VK_ACCESS_2_ACCELERATION_STRUCTURE_READ_BIT_KHR;
    VkDependencyInfo di{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
    di.memoryBarrierCount = 1;
    di.pMemoryBarriers = &mb;
    vkCmdPipelineBarrier2(cmd, &di);
}

}  // namespace hr
