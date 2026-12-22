#include "render/RtReflections.h"
#include <iostream>
#include <cstring>
#include <algorithm>

namespace sc {

RtReflections::~RtReflections() {
    shutdown();
}

VkTransformMatrixKHR RtReflections::toVkTransform(const Mat4& m) {
    // VkTransformMatrixKHR is 3x4 row-major; Mat4 is column-major col[c][row]
    VkTransformMatrixKHR t{};
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 4; ++c) {
            t.matrix[r][c] = m.col[c][r];
        }
    }
    return t;
}

bool RtReflections::buildBlas(const std::vector<RtMeshInput>& geos, BlasEntry& outBlas) {
    if (!vk_ || geos.empty()) return false;
    const auto& rp = vk_->rtProcs();
    VkDevice dev = vk_->device();

    outBlas.baseMetaIndex = static_cast<uint32_t>(baseMeta_.size());
    outBlas.geometryCount = static_cast<uint32_t>(geos.size());

    std::vector<VkAccelerationStructureGeometryKHR> vkGeos;
    std::vector<VkAccelerationStructureBuildRangeInfoKHR> ranges;
    std::vector<uint32_t> maxPrims;
    vkGeos.reserve(geos.size());
    ranges.reserve(geos.size());
    maxPrims.reserve(geos.size());

    for (const auto& g : geos) {
        RtGeoMetaGpu meta{};
        meta.vertexAddr = g.vertexAddr;
        meta.indexAddr = g.indexAddr;
        meta.baseColor = g.baseColor;
        meta.emissiveMatId = {g.emissive.x, g.emissive.y, g.emissive.z, static_cast<float>(g.material)};
        meta.params = {g.roughness, g.metallic, static_cast<float>(g.texGroup), g.alphaTest ? 1.0f : 0.0f};
        baseMeta_.push_back(meta);

        VkAccelerationStructureGeometryKHR ag{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR};
        ag.geometryType = VK_GEOMETRY_TYPE_TRIANGLES_KHR;
        ag.flags = g.alphaTest ? 0u : VK_GEOMETRY_OPAQUE_BIT_KHR;
        ag.geometry.triangles.sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_TRIANGLES_DATA_KHR;
        ag.geometry.triangles.vertexFormat = VK_FORMAT_R32G32B32_SFLOAT;
        ag.geometry.triangles.vertexData.deviceAddress = g.vertexAddr;
        ag.geometry.triangles.vertexStride = sizeof(Vertex);
        ag.geometry.triangles.maxVertex = std::max(1u, g.vertexCount) - 1u;
        ag.geometry.triangles.indexType = VK_INDEX_TYPE_UINT32;
        ag.geometry.triangles.indexData.deviceAddress = g.indexAddr;
        vkGeos.push_back(ag);

        uint32_t primCount = g.indexCount / 3u;
        VkAccelerationStructureBuildRangeInfoKHR r{};
        r.primitiveCount = primCount;
        ranges.push_back(r);
        maxPrims.push_back(primCount);
    }

    VkAccelerationStructureBuildGeometryInfoKHR bgi{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR};
    bgi.type = VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR;
    bgi.flags = VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_TRACE_BIT_KHR;
    bgi.mode = VK_BUILD_ACCELERATION_STRUCTURE_MODE_BUILD_KHR;
    bgi.geometryCount = static_cast<uint32_t>(vkGeos.size());
    bgi.pGeometries = vkGeos.data();

    VkAccelerationStructureBuildSizesInfoKHR sizes{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_SIZES_INFO_KHR};
    rp.vkGetAccelerationStructureBuildSizesKHR(dev, VK_ACCELERATION_STRUCTURE_BUILD_TYPE_DEVICE_KHR, &bgi, maxPrims.data(), &sizes);

    outBlas.buffer = vk_->createBuffer(
        sizes.accelerationStructureSize,
        VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_STORAGE_BIT_KHR | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT,
        VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);

    VkAccelerationStructureCreateInfoKHR asci{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_CREATE_INFO_KHR};
    asci.buffer = outBlas.buffer.buffer;
    asci.size = sizes.accelerationStructureSize;
    asci.type = VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR;
    if (rp.vkCreateAccelerationStructureKHR(dev, &asci, nullptr, &outBlas.handle) != VK_SUCCESS) {
        return false;
    }

    uint64_t align = std::max<uint64_t>(128ull, vk_->rtCapabilities().minScratchAlignment);
    GpuBuffer scratch = vk_->createBuffer(
        sizes.buildScratchSize + align,
        VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT,
        VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    VkDeviceAddress scratchAddr = (scratch.deviceAddress + align - 1ull) & ~(align - 1ull);

    bgi.dstAccelerationStructure = outBlas.handle;
    bgi.scratchData.deviceAddress = scratchAddr;

    const VkAccelerationStructureBuildRangeInfoKHR* pRanges = ranges.data();
    vk_->immediateSubmit([&](VkCommandBuffer cmd) {
        rp.vkCmdBuildAccelerationStructuresKHR(cmd, 1, &bgi, &pRanges);
    });
    vk_->destroyBuffer(scratch);

    VkAccelerationStructureDeviceAddressInfoKHR dai{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_DEVICE_ADDRESS_INFO_KHR};
    dai.accelerationStructure = outBlas.handle;
    outBlas.address = rp.vkGetAccelerationStructureDeviceAddressKHR(dev, &dai);
    return outBlas.address != 0;
}

void RtReflections::destroyBlas(BlasEntry& b) {
    if (!vk_) return;
    if (b.handle != VK_NULL_HANDLE && vk_->rtProcs().vkDestroyAccelerationStructureKHR) {
        vk_->rtProcs().vkDestroyAccelerationStructureKHR(vk_->device(), b.handle, nullptr);
        b.handle = VK_NULL_HANDLE;
    }
    vk_->destroyBuffer(b.buffer);
    b.address = 0;
}

bool RtReflections::init(const VulkanContext& vk,
                         VkDescriptorPool pool,
                         VkSampler samplerRepeat,
                         VkSampler samplerClamp,
                         const std::vector<VkImageView>& albedoViews11,
                         const std::vector<RtMeshInput>& staticWorldMeshes,
                         const std::vector<std::pair<RtMeshInput, std::vector<InstanceTransform>>>& instancedProps,
                         const std::array<RtCarBuildInput, MAX_CARS>& carInputs)
{
    if (!vk.rtEnabled()) return false;
    vk_ = &vk;
    samplerRepeat_ = samplerRepeat;
    samplerClamp_ = samplerClamp;
    albedoViews11_ = albedoViews11;
    baseMeta_.clear();
    staticInstances_.clear();

    // 1. Build single unified Static World BLAS (road, curbs, gallery, arch, signs, cliffs, villas, sea!)
    if (!staticWorldMeshes.empty()) {
        if (!buildBlas(staticWorldMeshes, worldStaticBlas_)) {
            std::cerr << "[RT] Failed to build static world BLAS.\n";
            return false;
        }
        VkAccelerationStructureInstanceKHR inst{};
        inst.transform = toVkTransform(Mat4::identity());
        inst.instanceCustomIndex = worldStaticBlas_.baseMetaIndex;
        inst.mask = 0xFF;
        inst.instanceShaderBindingTableRecordOffset = 0;
        inst.flags = VK_GEOMETRY_INSTANCE_TRIANGLE_FACING_CULL_DISABLE_BIT_KHR;
        inst.accelerationStructureReference = worldStaticBlas_.address;
        staticInstances_.push_back(inst);
    }

    // 2. Build shared Prototype BLASes for instanced Mediterranean pines, cypresses, shrubs & limestone boulders!
    instPropBlases_.resize(instancedProps.size());
    for (size_t b = 0; b < instancedProps.size(); ++b) {
        const auto& proto = instancedProps[b].first;
        const auto& xforms = instancedProps[b].second;
        if (proto.indexCount == 0 || xforms.empty()) continue;
        if (!buildBlas({proto}, instPropBlases_[b])) continue;

        for (const auto& xf : xforms) {
            VkAccelerationStructureInstanceKHR inst{};
            inst.transform = toVkTransform(xf.model);
            inst.instanceCustomIndex = instPropBlases_[b].baseMetaIndex;
            inst.mask = 0xFF;
            inst.flags = VK_GEOMETRY_INSTANCE_TRIANGLE_FACING_CULL_DISABLE_BIT_KHR;
            inst.accelerationStructureReference = instPropBlases_[b].address;
            staticInstances_.push_back(inst);
        }
    }

    // 3. Build 4 Distinct Dynamic Car Chassis BLASes + 4 Wheel BLASes (built ONCE, only transforms update per frame!)
    for (int c = 0; c < MAX_CARS; ++c) {
        const auto& ci = carInputs[static_cast<size_t>(c)];
        if (!buildBlas(ci.chassisParts, carChassisBlas_[static_cast<size_t>(c)])) return false;
        // Record metadata indices of taillight & reverse light so braking/reversing reflects live in RT!
        for (size_t g = 0; g < ci.chassisParts.size(); ++g) {
            if (ci.chassisParts[g].material == MaterialId::CarTaillight) {
                carTaillightMetaIdx_[static_cast<size_t>(c)] = static_cast<int>(carChassisBlas_[static_cast<size_t>(c)].baseMetaIndex + g);
            } else if (ci.chassisParts[g].material == MaterialId::CarReverseLight) {
                carReverseMetaIdx_[static_cast<size_t>(c)] = static_cast<int>(carChassisBlas_[static_cast<size_t>(c)].baseMetaIndex + g);
            }
        }
        if (!buildBlas(ci.wheelParts, carWheelBlas_[static_cast<size_t>(c)])) return false;
    }

    diag_.staticInstanceCount = static_cast<uint32_t>(staticInstances_.size());
    diag_.dynamicInstanceCount = static_cast<uint32_t>(MAX_CARS * 5); // 4 chassis + 16 wheels
    maxInstances_ = diag_.staticInstanceCount + diag_.dynamicInstanceCount;
    diag_.totalInstanceCount = maxInstances_;
    diag_.blasCount = 1u + static_cast<uint32_t>(instPropBlases_.size()) + static_cast<uint32_t>(MAX_CARS * 2);

    // 4. Allocate per-frame-in-flight TLAS, instance buffers, scratch buffers, and geometry metadata SSBOs
    const auto& rp = vk_->rtProcs();
    VkDevice dev = vk_->device();

    VkAccelerationStructureGeometryKHR tlasGeo{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR};
    tlasGeo.geometryType = VK_GEOMETRY_TYPE_INSTANCES_KHR;
    tlasGeo.flags = VK_GEOMETRY_OPAQUE_BIT_KHR;
    tlasGeo.geometry.instances.sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_INSTANCES_DATA_KHR;

    VkAccelerationStructureBuildGeometryInfoKHR tlasBgi{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR};
    tlasBgi.type = VK_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL_KHR;
    tlasBgi.flags = VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_TRACE_BIT_KHR;
    tlasBgi.mode = VK_BUILD_ACCELERATION_STRUCTURE_MODE_BUILD_KHR;
    tlasBgi.geometryCount = 1;
    tlasBgi.pGeometries = &tlasGeo;

    VkAccelerationStructureBuildSizesInfoKHR tlasSizes{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_SIZES_INFO_KHR};
    rp.vkGetAccelerationStructureBuildSizesKHR(dev, VK_ACCELERATION_STRUCTURE_BUILD_TYPE_DEVICE_KHR, &tlasBgi, &maxInstances_, &tlasSizes);
    uint64_t align = std::max<uint64_t>(128ull, vk_->rtCapabilities().minScratchAlignment);

    VkDeviceSize metaBytes = std::max<VkDeviceSize>(baseMeta_.size() * sizeof(RtGeoMetaGpu), 64);

    for (uint32_t f = 0; f < FRAMES; ++f) {
        metaBuf_[f] = vk_->createBuffer(metaBytes, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
                                        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, true);
        std::memcpy(metaBuf_[f].mapped, baseMeta_.data(), baseMeta_.size() * sizeof(RtGeoMetaGpu));

        tlasInstanceBuf_[f] = vk_->createBuffer(
            static_cast<VkDeviceSize>(maxInstances_) * sizeof(VkAccelerationStructureInstanceKHR),
            VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_BIT_KHR | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT,
            VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, true);
        if (!staticInstances_.empty()) {
            std::memcpy(tlasInstanceBuf_[f].mapped, staticInstances_.data(),
                        staticInstances_.size() * sizeof(VkAccelerationStructureInstanceKHR));
        }

        tlasBuf_[f] = vk_->createBuffer(
            tlasSizes.accelerationStructureSize,
            VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_STORAGE_BIT_KHR | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT,
            VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);

        tlasScratchBuf_[f] = vk_->createBuffer(
            tlasSizes.buildScratchSize + align,
            VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT,
            VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);

        VkAccelerationStructureCreateInfoKHR asci{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_CREATE_INFO_KHR};
        asci.buffer = tlasBuf_[f].buffer;
        asci.size = tlasSizes.accelerationStructureSize;
        asci.type = VK_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL_KHR;
        if (rp.vkCreateAccelerationStructureKHR(dev, &asci, nullptr, &tlas_[f]) != VK_SUCCESS) return false;
    }

    // 5. Create RT Compute Descriptor Set Layouts & Pipelines (ONLY loaded when RT is enabled!)
    auto makeDSL = [&](const std::vector<VkDescriptorSetLayoutBinding>& b, VkDescriptorSetLayout& out) {
        VkDescriptorSetLayoutCreateInfo ci{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
        ci.bindingCount = static_cast<uint32_t>(b.size());
        ci.pBindings = b.data();
        return vkCreateDescriptorSetLayout(dev, &ci, nullptr, &out) == VK_SUCCESS;
    };

    if (!makeDSL({
        {0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
        {1, VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
        {2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
        {3, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
        {4, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
        {5, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
        {6, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 11, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
        {7, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
    }, reflectDSL_)) return false;

    if (!makeDSL({
        {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
        {1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
        {2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
        {3, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
        {4, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
    }, compositeDSL_)) return false;

    // Allocate descriptor sets
    for (uint32_t f = 0; f < FRAMES; ++f) {
        VkDescriptorSetAllocateInfo ai{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
        ai.descriptorPool = pool; ai.descriptorSetCount = 1; ai.pSetLayouts = &reflectDSL_;
        if (vkAllocateDescriptorSets(dev, &ai, &reflectDescSets_[f]) != VK_SUCCESS) return false;
    }
    {
        VkDescriptorSetAllocateInfo ai{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
        ai.descriptorPool = pool; ai.descriptorSetCount = 1; ai.pSetLayouts = &compositeDSL_;
        if (vkAllocateDescriptorSets(dev, &ai, &compositeDescSet_) != VK_SUCCESS) return false;
    }

    // Build rt_reflect.comp & rt_composite.comp compute pipelines
    auto buildComp = [&](VkDescriptorSetLayout dsl, uint32_t pcSize, const char* spv,
                         VkPipelineLayout& outL, VkPipeline& outP) -> bool {
        VkPushConstantRange pcr{VK_SHADER_STAGE_COMPUTE_BIT, 0, pcSize};
        VkPipelineLayoutCreateInfo lci{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
        lci.setLayoutCount = 1; lci.pSetLayouts = &dsl;
        lci.pushConstantRangeCount = pcSize ? 1u : 0u;
        lci.pPushConstantRanges = pcSize ? &pcr : nullptr;
        if (vkCreatePipelineLayout(dev, &lci, nullptr, &outL) != VK_SUCCESS) return false;

        VkShaderModule cs = vk_->loadShaderModule(spv);
        if (!cs) return false;
        VkComputePipelineCreateInfo ci{VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
        ci.stage = {VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, nullptr, 0, VK_SHADER_STAGE_COMPUTE_BIT, cs, "main", nullptr};
        ci.layout = outL;
        bool ok = vkCreateComputePipelines(dev, VK_NULL_HANDLE, 1, &ci, nullptr, &outP) == VK_SUCCESS;
        vkDestroyShaderModule(dev, cs, nullptr);
        return ok;
    };

    if (!buildComp(reflectDSL_, 16, "shaders/rt_reflect.comp.spv", reflectPipeLayout_, reflectPipe_)) return false;
    if (!buildComp(compositeDSL_, 16, "shaders/rt_composite.comp.spv", compositePipeLayout_, compositePipe_)) return false;

    ready_ = true;
    return true;
}

bool RtReflections::createSwapchainTargets(uint32_t fullW, uint32_t fullH,
                                           VkImageView hdrColorView,
                                           VkImageView hdrDepthView,
                                           VkImageView rtNormalRoughView,
                                           VkImageView rtReflParamsView,
                                           const std::array<VkBuffer, FRAMES>& mainUboBuffers)
{
    if (!ready_ || !vk_) return false;
    destroySwapchainTargets();

    uint32_t rw = std::max(1u, fullW / 2);
    uint32_t rh = std::max(1u, fullH / 2);
    diag_.internalWidth = rw;
    diag_.internalHeight = rh;

    rtRawImg_ = vk_->createImage(rw, rh, VK_FORMAT_R16G16B16A16_SFLOAT,
                                 VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
                                 VK_IMAGE_ASPECT_COLOR_BIT, 1, 1);

    vk_->immediateSubmit([&](VkCommandBuffer cmd) {
        VulkanContext::transitionImageLayout(cmd, rtRawImg_.image, VK_IMAGE_LAYOUT_UNDEFINED,
                                             VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
    });

    VkDevice dev = vk_->device();
    std::array<VkDescriptorImageInfo, 11> texInfos{};
    for (size_t i = 0; i < 11; ++i) {
        VkImageView iv = (i < albedoViews11_.size()) ? albedoViews11_[i] : albedoViews11_[0];
        texInfos[i] = {samplerRepeat_, iv, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    }

    VkDescriptorImageInfo depthInfo{samplerClamp_, hdrDepthView, VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL};
    VkDescriptorImageInfo nrInfo{samplerClamp_, rtNormalRoughView, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    VkDescriptorImageInfo rpInfo{samplerClamp_, rtReflParamsView, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    VkDescriptorImageInfo rawOutInfo{VK_NULL_HANDLE, rtRawImg_.view, VK_IMAGE_LAYOUT_GENERAL};

    for (uint32_t f = 0; f < FRAMES; ++f) {
        VkDescriptorBufferInfo uboInfo{mainUboBuffers[f], 0, VK_WHOLE_SIZE};
        VkDescriptorBufferInfo metaInfo{metaBuf_[f].buffer, 0, VK_WHOLE_SIZE};
        VkWriteDescriptorSetAccelerationStructureKHR asWrite{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET_ACCELERATION_STRUCTURE_KHR};
        asWrite.accelerationStructureCount = 1;
        asWrite.pAccelerationStructures = &tlas_[f];

        VkWriteDescriptorSet w[8]{};
        w[0] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, reflectDescSets_[f], 0, 0, 1, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, nullptr, &uboInfo, nullptr};
        w[1] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, &asWrite, reflectDescSets_[f], 1, 0, 1, VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR, nullptr, nullptr, nullptr};
        w[2] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, reflectDescSets_[f], 2, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &depthInfo, nullptr, nullptr};
        w[3] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, reflectDescSets_[f], 3, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &nrInfo, nullptr, nullptr};
        w[4] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, reflectDescSets_[f], 4, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &rpInfo, nullptr, nullptr};
        w[5] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, reflectDescSets_[f], 5, 0, 1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, nullptr, &metaInfo, nullptr};
        w[6] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, reflectDescSets_[f], 6, 0, 11, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, texInfos.data(), nullptr, nullptr};
        w[7] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, reflectDescSets_[f], 7, 0, 1, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, &rawOutInfo, nullptr, nullptr};
        vkUpdateDescriptorSets(dev, 8, w, 0, nullptr);
    }

    VkDescriptorImageInfo rawReadInfo{samplerClamp_, rtRawImg_.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    VkDescriptorImageInfo hdrIOInfo{VK_NULL_HANDLE, hdrColorView, VK_IMAGE_LAYOUT_GENERAL};
    VkWriteDescriptorSet cw[5]{};
    cw[0] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, compositeDescSet_, 0, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &rawReadInfo, nullptr, nullptr};
    cw[1] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, compositeDescSet_, 1, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &depthInfo, nullptr, nullptr};
    cw[2] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, compositeDescSet_, 2, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &nrInfo, nullptr, nullptr};
    cw[3] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, compositeDescSet_, 3, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &rpInfo, nullptr, nullptr};
    cw[4] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, compositeDescSet_, 4, 0, 1, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, &hdrIOInfo, nullptr, nullptr};
    vkUpdateDescriptorSets(dev, 5, cw, 0, nullptr);

    return true;
}

void RtReflections::destroySwapchainTargets() {
    if (!vk_) return;
    vk_->destroyImage(rtRawImg_);
}

void RtReflections::shutdown() {
    if (!vk_) return;
    VkDevice dev = vk_->device();
    const auto& rp = vk_->rtProcs();

    destroySwapchainTargets();

    if (reflectPipe_) { vkDestroyPipeline(dev, reflectPipe_, nullptr); reflectPipe_ = VK_NULL_HANDLE; }
    if (compositePipe_) { vkDestroyPipeline(dev, compositePipe_, nullptr); compositePipe_ = VK_NULL_HANDLE; }
    if (reflectPipeLayout_) { vkDestroyPipelineLayout(dev, reflectPipeLayout_, nullptr); reflectPipeLayout_ = VK_NULL_HANDLE; }
    if (compositePipeLayout_) { vkDestroyPipelineLayout(dev, compositePipeLayout_, nullptr); compositePipeLayout_ = VK_NULL_HANDLE; }
    if (reflectDSL_) { vkDestroyDescriptorSetLayout(dev, reflectDSL_, nullptr); reflectDSL_ = VK_NULL_HANDLE; }
    if (compositeDSL_) { vkDestroyDescriptorSetLayout(dev, compositeDSL_, nullptr); compositeDSL_ = VK_NULL_HANDLE; }

    for (uint32_t f = 0; f < FRAMES; ++f) {
        if (tlas_[f] != VK_NULL_HANDLE && rp.vkDestroyAccelerationStructureKHR) {
            rp.vkDestroyAccelerationStructureKHR(dev, tlas_[f], nullptr);
            tlas_[f] = VK_NULL_HANDLE;
        }
        vk_->destroyBuffer(tlasBuf_[f]);
        vk_->destroyBuffer(tlasInstanceBuf_[f]);
        vk_->destroyBuffer(tlasScratchBuf_[f]);
        vk_->destroyBuffer(metaBuf_[f]);
    }

    destroyBlas(worldStaticBlas_);
    for (auto& b : instPropBlases_) destroyBlas(b);
    instPropBlases_.clear();
    for (auto& b : carChassisBlas_) destroyBlas(b);
    for (auto& b : carWheelBlas_) destroyBlas(b);

    ready_ = false;
    vk_ = nullptr;
}

void RtReflections::recordUpdateTlas(VkCommandBuffer cmd,
                                     uint32_t frameIdx,
                                     int activeCarCount,
                                     const std::array<VehicleRenderPose, MAX_CARS>& carPoses)
{
    if (!ready_ || !vk_) return;
    const auto& rp = vk_->rtProcs();

    // Update live per-car brake/reverse emissive metadata in this frame's coherent SSBO
    auto* metaDst = static_cast<RtGeoMetaGpu*>(metaBuf_[frameIdx].mapped);
    for (int c = 0; c < std::min(activeCarCount, MAX_CARS); ++c) {
        const auto& pose = carPoses[static_cast<size_t>(c)];
        int tlIdx = carTaillightMetaIdx_[static_cast<size_t>(c)];
        if (tlIdx >= 0) {
            float brk = pose.brakeLightsOn ? 7.8f : 2.1f;
            metaDst[tlIdx].emissiveMatId.x = brk;
            metaDst[tlIdx].emissiveMatId.y = brk * 0.05f;
            metaDst[tlIdx].emissiveMatId.z = brk * 0.03f;
        }
        int rlIdx = carReverseMetaIdx_[static_cast<size_t>(c)];
        if (rlIdx >= 0) {
            float rev = pose.reverseLightsOn ? 6.5f : 0.08f;
            metaDst[rlIdx].emissiveMatId.x = rev;
            metaDst[rlIdx].emissiveMatId.y = rev * 0.98f;
            metaDst[rlIdx].emissiveMatId.z = rev * 0.92f;
        }
    }

    // Write dynamic car chassis & wheel instances right after the static instances
    auto* instDst = static_cast<VkAccelerationStructureInstanceKHR*>(tlasInstanceBuf_[frameIdx].mapped);
    uint32_t writeIdx = static_cast<uint32_t>(staticInstances_.size());
    int nCars = std::clamp(activeCarCount, 1, MAX_CARS);

    for (int c = 0; c < nCars; ++c) {
        const auto& pose = carPoses[static_cast<size_t>(c)];
        const auto& cb = carChassisBlas_[static_cast<size_t>(c)];
        const auto& wb = carWheelBlas_[static_cast<size_t>(c)];

        VkAccelerationStructureInstanceKHR chInst{};
        chInst.transform = toVkTransform(Mat4::fromTRS(pose.position, pose.orientation));
        chInst.instanceCustomIndex = cb.baseMetaIndex;
        chInst.mask = 0xFF;
        chInst.flags = VK_GEOMETRY_INSTANCE_TRIANGLE_FACING_CULL_DISABLE_BIT_KHR;
        chInst.accelerationStructureReference = cb.address;
        instDst[writeIdx++] = chInst;

        for (int w = 0; w < 4; ++w) {
            bool isRight = (w == 1 || w == 3);
            Quat flipQ  = isRight ? Quat::fromAxisAngle({0, 1, 0}, PI) : Quat::identity();
            Quat steerQ = Quat::fromAxisAngle({0, 1, 0}, -pose.wheelSteerAngle[static_cast<size_t>(w)]);
            Quat spinQ  = Quat::fromAxisAngle({1, 0, 0}, isRight ? -pose.wheelSpinAngle[static_cast<size_t>(w)] : pose.wheelSpinAngle[static_cast<size_t>(w)]);
            Mat4 wm = Mat4::fromTRS(pose.wheelWorldPos[static_cast<size_t>(w)], pose.orientation * steerQ * flipQ * spinQ);

            VkAccelerationStructureInstanceKHR wInst{};
            wInst.transform = toVkTransform(wm);
            wInst.instanceCustomIndex = wb.baseMetaIndex;
            wInst.mask = 0xFF;
            wInst.flags = VK_GEOMETRY_INSTANCE_TRIANGLE_FACING_CULL_DISABLE_BIT_KHR;
            wInst.accelerationStructureReference = wb.address;
            instDst[writeIdx++] = wInst;
        }
    }

    diag_.dynamicInstanceCount = writeIdx - static_cast<uint32_t>(staticInstances_.size());
    diag_.totalInstanceCount = writeIdx;

    VkAccelerationStructureGeometryKHR tlasGeo{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR};
    tlasGeo.geometryType = VK_GEOMETRY_TYPE_INSTANCES_KHR;
    tlasGeo.flags = VK_GEOMETRY_OPAQUE_BIT_KHR;
    tlasGeo.geometry.instances.sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_INSTANCES_DATA_KHR;
    tlasGeo.geometry.instances.arrayOfPointers = VK_FALSE;
    tlasGeo.geometry.instances.data.deviceAddress = tlasInstanceBuf_[frameIdx].deviceAddress;

    uint64_t align = std::max<uint64_t>(128ull, vk_->rtCapabilities().minScratchAlignment);
    VkDeviceAddress scratchAddr = (tlasScratchBuf_[frameIdx].deviceAddress + align - 1ull) & ~(align - 1ull);

    VkAccelerationStructureBuildGeometryInfoKHR bgi{VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR};
    bgi.type = VK_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL_KHR;
    bgi.flags = VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_TRACE_BIT_KHR;
    bgi.mode = VK_BUILD_ACCELERATION_STRUCTURE_MODE_BUILD_KHR;
    bgi.dstAccelerationStructure = tlas_[frameIdx];
    bgi.geometryCount = 1;
    bgi.pGeometries = &tlasGeo;
    bgi.scratchData.deviceAddress = scratchAddr;

    VkAccelerationStructureBuildRangeInfoKHR range{};
    range.primitiveCount = writeIdx;
    const VkAccelerationStructureBuildRangeInfoKHR* pRange = &range;

    rp.vkCmdBuildAccelerationStructuresKHR(cmd, 1, &bgi, &pRange);

    VkMemoryBarrier mb{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
    mb.srcAccessMask = VK_ACCESS_ACCELERATION_STRUCTURE_WRITE_BIT_KHR;
    mb.dstAccessMask = VK_ACCESS_ACCELERATION_STRUCTURE_READ_BIT_KHR;
    vkCmdPipelineBarrier(cmd,
                         VK_PIPELINE_STAGE_ACCELERATION_STRUCTURE_BUILD_BIT_KHR,
                         VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                         0, 1, &mb, 0, nullptr, 0, nullptr);
}

void RtReflections::recordTraceAndComposite(VkCommandBuffer cmd,
                                            uint32_t frameIdx,
                                            VkImage hdrColorImage,
                                            uint32_t fullW,
                                            uint32_t fullH,
                                            uint32_t frameCounter)
{
    if (!ready_ || !vk_) return;

    // 1. Half-Resolution Hardware Ray-Query Reflection Pass
    VulkanContext::transitionImageLayout(cmd, rtRawImg_.image, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_GENERAL);

    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, reflectPipe_);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, reflectPipeLayout_, 0, 1, &reflectDescSets_[frameIdx], 0, nullptr);

    struct TracePC { uint32_t rtW, rtH, fullW, frameCnt; } tpc{
        diag_.internalWidth, diag_.internalHeight, fullW, frameCounter
    };
    vkCmdPushConstants(cmd, reflectPipeLayout_, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(tpc), &tpc);
    vkCmdDispatch(cmd, (diag_.internalWidth + 7u) / 8u, (diag_.internalHeight + 7u) / 8u, 1u);

    VulkanContext::transitionImageLayout(cmd, rtRawImg_.image, VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);

    // 2. Full-Resolution Edge-Stopping Bilateral Filter & Energy-Conserving Composite into HDR Scene
    VulkanContext::transitionImageLayout(cmd, hdrColorImage, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_IMAGE_LAYOUT_GENERAL);

    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, compositePipe_);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, compositePipeLayout_, 0, 1, &compositeDescSet_, 0, nullptr);

    struct CompPC { uint32_t fullW, fullH, rtW, rtH; } cpc{
        fullW, fullH, diag_.internalWidth, diag_.internalHeight
    };
    vkCmdPushConstants(cmd, compositePipeLayout_, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(cpc), &cpc);
    vkCmdDispatch(cmd, (fullW + 7u) / 8u, (fullH + 7u) / 8u, 1u);

    VulkanContext::transitionImageLayout(cmd, hdrColorImage, VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
}

} // namespace sc
