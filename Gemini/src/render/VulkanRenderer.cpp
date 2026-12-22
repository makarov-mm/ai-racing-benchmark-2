#include "render/VulkanRenderer.h"
#include <fstream>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <algorithm>

namespace cv {

namespace {

// Must match `layout(set = 0, binding = 0, std140) uniform GlobalFrameUBO` in shaders/common.glsl byte-for-byte!
struct alignas(16) GlobalFrameUBOData {
    Mat4    uView;
    Mat4    uProj;
    Mat4    uViewProj;
    Mat4    uInvViewProj;
    Mat4    uShadowViewProj[3];
    Vec4    uShadowSplits;
    Mat4    uPlanarReflViewProj;
    Vec4    uClipPlane;

    Vec4    uCameraPosTime;
    Vec4    uSunDirIntensity;
    Vec4    uSunColor;
    Vec4    uSkyAmbient;
    Vec4    uGroundAmbient;
    Vec4    uFogColorParams;

    int32_t uActiveCarInfo[4];    // x = carCount, y = rtReflectionsActive, z = probeOwnerIdx, w = reserved
    Vec4    uCarPosBrake[4];
    Vec4    uCarRightRev[4];
    Vec4    uCarFwdHeadlight[4];

    Vec4    uHeadlightPosL;
    Vec4    uHeadlightPosR;
    Vec4    uHeadlightDir;
    Vec4    uProbeOriginRadius;

    int32_t uLightCounts[4];
    Vec4    uPointLightPosRad[16];
    Vec4    uPointLightColInt[16];
};
static_assert(sizeof(GlobalFrameUBOData) == 1440, "GlobalFrameUBOData std140 layout mismatch with common.glsl");

struct ScenePushConstants {
    Mat4 model;
    Vec4 params; // x = useInstancing, y = cascadeIdx, z = carIndex (-1 world, 0..3 car), w = alphaMul
};

struct PrefilterPushConstants {
    float   roughness;
    float   srcMip;
    int32_t dstSize;
    int32_t faceMask;
};

struct ExposurePushConstants {
    Vec4 sunScreenParams;
    Vec4 timeParams;
};

struct BloomPushConstants {
    int32_t dstW;
    int32_t dstH;
    int32_t mode;
    float   threshold;
};

struct PostPushConstants {
    Vec4 sunScreenAndAspect;
    Vec4 postParams;
};

struct UiPushConstants {
    Vec2 invScreenSize;
    Vec2 srgbFlag;
};

struct alignas(16) RtVertexPacked {
    float px, py, pz;
    float materialIdF;
    float nx, ny, nz;
    float u;
    float cr, cg, cb;
    float v;
};
static_assert(sizeof(RtVertexPacked) == 48, "RtVertexPacked layout mismatch");

struct RtInstanceMeta {
    uint32_t vertexOffset;
    uint32_t indexOffset;
    uint32_t carIdxPlusOne; // 0 = static world/foliage, 1..4 = car 0..3
    uint32_t packedRgbTint;
};
static_assert(sizeof(RtInstanceMeta) == 16, "RtInstanceMeta layout mismatch");

struct RtTracePushConstants {
    int32_t  resParams[4]; // fullW, fullH, halfW, halfH
    uint32_t frameInfo[4]; // frameCounter, maxRayDistInt, 0, 0
};

struct RtReconstructPushConstants {
    Mat4    invViewProj;
    Mat4    prevViewProj;
    Vec4    camPosAndReset; // xyz = cameraPos, w = resetFlag
    int32_t resParams[4];   // fullW, fullH, halfW, halfH
};

VkTransformMatrixKHR toVkTransformMatrix(const Mat4& m) {
    VkTransformMatrixKHR out{};
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 4; ++col) {
            out.matrix[row][col] = m.c[col][row];
        }
    }
    return out;
}

uint32_t packRgbTint8(const Vec3& c) {
    uint32_t r = static_cast<uint32_t>( std::clamp(c.x, 0.0f, 1.0f) * 255.0f + 0.5f );
    uint32_t g = static_cast<uint32_t>( std::clamp(c.y, 0.0f, 1.0f) * 255.0f + 0.5f );
    uint32_t b = static_cast<uint32_t>( std::clamp(c.z, 0.0f, 1.0f) * 255.0f + 0.5f );
    return (r & 0xFFu) | ((g & 0xFFu) << 8u) | ((b & 0xFFu) << 16u);
}

void cmdImageBarrier(
    VkCommandBuffer cmd, VkImage image,
    VkImageAspectFlags aspect,
    VkImageLayout oldLayout, VkImageLayout newLayout,
    VkPipelineStageFlags2 srcStage, VkAccessFlags2 srcAccess,
    VkPipelineStageFlags2 dstStage, VkAccessFlags2 dstAccess,
    uint32_t baseMip = 0, uint32_t levelCount = 1,
    uint32_t baseLayer = 0, uint32_t layerCount = 1)
{
    VkImageMemoryBarrier2 b{};
    b.sType                           = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2;
    b.srcStageMask                    = srcStage;
    b.srcAccessMask                   = srcAccess;
    b.dstStageMask                    = dstStage;
    b.dstAccessMask                   = dstAccess;
    b.oldLayout                       = oldLayout;
    b.newLayout                       = newLayout;
    b.srcQueueFamilyIndex             = VK_QUEUE_FAMILY_IGNORED;
    b.dstQueueFamilyIndex             = VK_QUEUE_FAMILY_IGNORED;
    b.image                           = image;
    b.subresourceRange.aspectMask     = aspect;
    b.subresourceRange.baseMipLevel   = baseMip;
    b.subresourceRange.levelCount     = levelCount;
    b.subresourceRange.baseArrayLayer = baseLayer;
    b.subresourceRange.layerCount     = layerCount;

    VkDependencyInfo dep{};
    dep.sType                   = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
    dep.imageMemoryBarrierCount = 1;
    dep.pImageMemoryBarriers    = &b;
    vkCmdPipelineBarrier2(cmd, &dep);
}

void cmdMemoryBarrier(
    VkCommandBuffer cmd,
    VkPipelineStageFlags2 srcStage, VkAccessFlags2 srcAccess,
    VkPipelineStageFlags2 dstStage, VkAccessFlags2 dstAccess)
{
    VkMemoryBarrier2 mb{};
    mb.sType         = VK_STRUCTURE_TYPE_MEMORY_BARRIER_2;
    mb.srcStageMask  = srcStage;
    mb.srcAccessMask = srcAccess;
    mb.dstStageMask  = dstStage;
    mb.dstAccessMask = dstAccess;
    VkDependencyInfo dep{};
    dep.sType              = VK_STRUCTURE_TYPE_DEPENDENCY_INFO;
    dep.memoryBarrierCount = 1;
    dep.pMemoryBarriers    = &mb;
    vkCmdPipelineBarrier2(cmd, &dep);
}

void formatRaceTime(float sec, char* outBuf, size_t bufSize) {
    if (sec < 0.0f) sec = 0.0f;
    int totalMs = static_cast<int>(sec * 1000.0f + 0.5f);
    int mins    = totalMs / 60000;
    int secs    = (totalMs / 1000) % 60;
    int ms      = totalMs % 1000;
    std::snprintf(outBuf, bufSize, "%02d:%02d.%03d", mins, secs, ms);
}

// Self-contained RFC-2083 lossless PNG writer (stored DEFLATE blocks + Adler32 + CRC32, zero dependencies)
uint32_t computeCrc32(const uint8_t* data, size_t len, uint32_t crc = 0xFFFFFFFFu) {
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 1u) ? ((crc >> 1u) ^ 0xEDB88320u) : (crc >> 1u);
        }
    }
    return crc;
}

void appendBe32(std::vector<uint8_t>& dst, uint32_t v) {
    dst.push_back(static_cast<uint8_t>((v >> 24u) & 0xFFu));
    dst.push_back(static_cast<uint8_t>((v >> 16u) & 0xFFu));
    dst.push_back(static_cast<uint8_t>((v >>  8u) & 0xFFu));
    dst.push_back(static_cast<uint8_t>( v         & 0xFFu));
}

void writePngChunk(std::ofstream& out, const char type[4], const uint8_t* payload, uint32_t len) {
    uint8_t lenBe[4] = {
        static_cast<uint8_t>((len >> 24u) & 0xFFu),
        static_cast<uint8_t>((len >> 16u) & 0xFFu),
        static_cast<uint8_t>((len >>  8u) & 0xFFu),
        static_cast<uint8_t>( len         & 0xFFu)
    };
    out.write(reinterpret_cast<const char*>(lenBe), 4);
    out.write(type, 4);
    if (len > 0 && payload) {
        out.write(reinterpret_cast<const char*>(payload), len);
    }
    uint32_t crc = computeCrc32(reinterpret_cast<const uint8_t*>(type), 4, 0xFFFFFFFFu);
    if (len > 0 && payload) {
        crc = computeCrc32(payload, len, crc);
    }
    crc ^= 0xFFFFFFFFu;
    uint8_t crcBe[4] = {
        static_cast<uint8_t>((crc >> 24u) & 0xFFu),
        static_cast<uint8_t>((crc >> 16u) & 0xFFu),
        static_cast<uint8_t>((crc >>  8u) & 0xFFu),
        static_cast<uint8_t>( crc         & 0xFFu)
    };
    out.write(reinterpret_cast<const char*>(crcBe), 4);
}

bool writeRgbPngFile(const std::wstring& path, uint32_t width, uint32_t height,
                     const uint8_t* srcPx, bool isBgra)
{
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    if (!out.is_open()) return false;

    const uint8_t sig[8] = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};
    out.write(reinterpret_cast<const char*>(sig), 8);

    std::vector<uint8_t> ihdr;
    ihdr.reserve(13);
    appendBe32(ihdr, width);
    appendBe32(ihdr, height);
    ihdr.push_back(8); // bit depth
    ihdr.push_back(2); // truecolor RGB
    ihdr.push_back(0); // compression
    ihdr.push_back(0); // filter
    ihdr.push_back(0); // interlace
    writePngChunk(out, "IHDR", ihdr.data(), static_cast<uint32_t>(ihdr.size()));

    const size_t scanStride = 1u + static_cast<size_t>(width) * 3u;
    std::vector<uint8_t> raw(scanStride * height);
    for (uint32_t y = 0; y < height; ++y) {
        uint8_t* dstRow = raw.data() + static_cast<size_t>(y) * scanStride;
        dstRow[0] = 0; // Filter type 0 (None)
        for (uint32_t x = 0; x < width; ++x) {
            size_t s = (static_cast<size_t>(y) * width + x) * 4u;
            uint8_t r = isBgra ? srcPx[s + 2] : srcPx[s + 0];
            uint8_t g = srcPx[s + 1];
            uint8_t b = isBgra ? srcPx[s + 0] : srcPx[s + 2];
            dstRow[1 + x * 3 + 0] = r;
            dstRow[1 + x * 3 + 1] = g;
            dstRow[1 + x * 3 + 2] = b;
        }
    }

    // Build zlib wrapper + stored uncompressed DEFLATE blocks + Adler-32 checksum
    std::vector<uint8_t> zstream;
    zstream.reserve(raw.size() + (raw.size() / 65535u + 2u) * 5u + 8u);
    zstream.push_back(0x78);
    zstream.push_back(0x01);

    uint32_t s1 = 1u;
    uint32_t s2 = 0u;
    size_t pos = 0;
    while (pos < raw.size()) {
        size_t chunk = std::min<size_t>(65535u, raw.size() - pos);
        bool isLast  = (pos + chunk >= raw.size());
        zstream.push_back(isLast ? 0x01u : 0x00u);
        uint16_t len16  = static_cast<uint16_t>(chunk);
        uint16_t nlen16 = static_cast<uint16_t>(~len16);
        zstream.push_back(static_cast<uint8_t>(len16 & 0xFFu));
        zstream.push_back(static_cast<uint8_t>((len16 >> 8u) & 0xFFu));
        zstream.push_back(static_cast<uint8_t>(nlen16 & 0xFFu));
        zstream.push_back(static_cast<uint8_t>((nlen16 >> 8u) & 0xFFu));
        zstream.insert(zstream.end(), raw.begin() + static_cast<std::ptrdiff_t>(pos),
                       raw.begin() + static_cast<std::ptrdiff_t>(pos + chunk));

        // Update Adler-32 in 5552-byte sub-chunks to avoid 32-bit overflow before % 65521
        size_t rem = chunk;
        const uint8_t* p = raw.data() + pos;
        while (rem > 0) {
            size_t step = std::min<size_t>(5552u, rem);
            for (size_t k = 0; k < step; ++k) {
                s1 += p[k];
                s2 += s1;
            }
            s1 %= 65521u;
            s2 %= 65521u;
            p   += step;
            rem -= step;
        }
        pos += chunk;
    }
    uint32_t adler = (s2 << 16u) | s1;
    appendBe32(zstream, adler);

    writePngChunk(out, "IDAT", zstream.data(), static_cast<uint32_t>(zstream.size()));
    writePngChunk(out, "IEND", nullptr, 0);
    out.close();
    return true;
}

} // namespace

VulkanRenderer::~VulkanRenderer() {
    shutdown();
}

bool VulkanRenderer::effectiveRtActive() const {
    if (settings_.requestedRtMode == RtMode::Off) return false;
    return ctx_ && ctx_->rtDeviceReady() && rtSubsystemReady_;
}

const char* VulkanRenderer::activeReflectionPathLabel() const {
    return effectiveRtActive() ? "Hardware KHR Ray Query" : "Raster Probe + Planar";
}

std::string VulkanRenderer::currentRtFallbackReason() const {
    if (settings_.requestedRtMode == RtMode::Off) {
        return "Disabled by user setting (OFF)";
    }
    if (effectiveRtActive()) {
        return "";
    }
    if (ctx_ && !ctx_->rtDeviceReady()) {
        if (!ctx_->rtDeviceFallbackReason().empty()) {
            return ctx_->rtDeviceFallbackReason();
        }
        if (ctx_->startupRtRequest() == RtMode::Off) {
            return "Launched with --rt off (KHR ray-tracing extensions not loaded; restart without --rt off)";
        }
        return "GPU does not support KHR ray query / acceleration structures";
    }
    if (!rtRuntimeFallbackReason_.empty()) {
        return rtRuntimeFallbackReason_;
    }
    return "Ray-tracing pipeline unavailable; using raster reflections";
}

VkExtent2D VulkanRenderer::internalRtExtent() const {
    if (!effectiveRtActive()) return {0, 0};
    return {rtRawHalfImg_.width, rtRawHalfImg_.height};
}

void VulkanRenderer::setRequestedRtMode(RtMode mode) {
    if (settings_.requestedRtMode == mode) return;
    bool wasActive = effectiveRtActive();
    settings_.requestedRtMode = mode;
    bool nowActive = effectiveRtActive();
    if (wasActive != nowActive) {
        rtResetHistory_      = true;
        forceFullEnvRefresh_ = true;
    }
    if ((mode == RtMode::On || mode == RtMode::Auto) && !nowActive) {
        startupFallbackBannerTimerS_ = 6.0f;
    }
}

void VulkanRenderer::cycleRtMode(int direction) {
    int cur = static_cast<int>(settings_.requestedRtMode);
    int nxt = (cur + (direction >= 0 ? 1 : 2)) % 3;
    setRequestedRtMode(static_cast<RtMode>(nxt));
}

bool VulkanRenderer::uploadStaticMesh(const MeshData& src, StaticGpuMesh& outGpu) {
    destroyStaticMesh(outGpu);
    if (src.vertices.empty() || src.indices.empty()) return true;

    if (!ctx_->uploadToDeviceBuffer(src.vertices.data(),
                                    src.vertices.size() * sizeof(SceneVertex),
                                    VK_BUFFER_USAGE_VERTEX_BUFFER_BIT,
                                    outGpu.vbo))
    {
        return false;
    }
    if (!ctx_->uploadToDeviceBuffer(src.indices.data(),
                                    src.indices.size() * sizeof(uint32_t),
                                    VK_BUFFER_USAGE_INDEX_BUFFER_BIT,
                                    outGpu.ibo))
    {
        return false;
    }
    outGpu.indexCount = static_cast<uint32_t>(src.indices.size());
    outGpu.bounds     = src.bounds;
    return true;
}

void VulkanRenderer::destroyStaticMesh(StaticGpuMesh& m) {
    if (!ctx_) return;
    ctx_->destroyBuffer(m.vbo);
    ctx_->destroyBuffer(m.ibo);
    m.indexCount = 0;
}

bool VulkanRenderer::uploadProceduralTexture(const ProceduralTexture2D& src, GpuImage& outImg) {
    if (src.mips.empty()) return false;
    uint32_t mipCount = static_cast<uint32_t>(src.mips.size());
    VkFormat fmt = src.isSrgb ? VK_FORMAT_R8G8B8A8_SRGB : VK_FORMAT_R8G8B8A8_UNORM;

    if (!ctx_->createImage(src.mips[0].width, src.mips[0].height, mipCount, 1,
                           VK_SAMPLE_COUNT_1_BIT, fmt, VK_IMAGE_TILING_OPTIMAL,
                           VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_SAMPLED_BIT, 0,
                           VK_IMAGE_ASPECT_COLOR_BIT, VK_IMAGE_VIEW_TYPE_2D, outImg))
    {
        return false;
    }

    VkDeviceSize totalBytes = 0;
    for (const auto& m : src.mips) totalBytes += m.pixelsRGBA8.size();

    GpuBuffer staging;
    if (!ctx_->createBuffer(totalBytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                            VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                            staging, true))
    {
        return false;
    }

    std::vector<VkBufferImageCopy> regions;
    regions.reserve(mipCount);
    VkDeviceSize offset = 0;
    for (uint32_t mip = 0; mip < mipCount; ++mip) {
        const auto& md = src.mips[mip];
        std::memcpy(static_cast<uint8_t*>(staging.mappedPtr) + offset,
                    md.pixelsRGBA8.data(), md.pixelsRGBA8.size());

        VkBufferImageCopy reg{};
        reg.bufferOffset                    = offset;
        reg.imageSubresource.aspectMask     = VK_IMAGE_ASPECT_COLOR_BIT;
        reg.imageSubresource.mipLevel       = mip;
        reg.imageSubresource.baseArrayLayer = 0;
        reg.imageSubresource.layerCount     = 1;
        reg.imageExtent                     = {md.width, md.height, 1};
        regions.push_back(reg);

        offset += md.pixelsRGBA8.size();
    }

    VkCommandBuffer cmd = ctx_->beginSingleTimeCommands();
    cmdImageBarrier(cmd, outImg.image, VK_IMAGE_ASPECT_COLOR_BIT,
                    VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                    VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT, 0,
                    VK_PIPELINE_STAGE_2_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT,
                    0, mipCount, 0, 1);

    vkCmdCopyBufferToImage(cmd, staging.buffer, outImg.image,
                           VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                           static_cast<uint32_t>(regions.size()), regions.data());

    cmdImageBarrier(cmd, outImg.image, VK_IMAGE_ASPECT_COLOR_BIT,
                    VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                    VK_PIPELINE_STAGE_2_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT,
                    VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                    VK_ACCESS_2_SHADER_SAMPLED_READ_BIT,
                    0, mipCount, 0, 1);
    ctx_->endSingleTimeCommands(cmd);
    ctx_->destroyBuffer(staging);
    return true;
}

bool VulkanRenderer::uploadFontTexture() {
    font_.generateAtlas();
    const auto& px = font_.atlasPixelsRG8();

    if (!ctx_->createImage(VectorFont::kAtlasWidth, VectorFont::kAtlasHeight, 1, 1,
                           VK_SAMPLE_COUNT_1_BIT, VK_FORMAT_R8G8_UNORM, VK_IMAGE_TILING_OPTIMAL,
                           VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_SAMPLED_BIT, 0,
                           VK_IMAGE_ASPECT_COLOR_BIT, VK_IMAGE_VIEW_TYPE_2D, fontTexture_))
    {
        return false;
    }

    GpuBuffer staging;
    if (!ctx_->createBuffer(px.size(), VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                            VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                            staging, true))
    {
        return false;
    }
    std::memcpy(staging.mappedPtr, px.data(), px.size());

    VkCommandBuffer cmd = ctx_->beginSingleTimeCommands();
    cmdImageBarrier(cmd, fontTexture_.image, VK_IMAGE_ASPECT_COLOR_BIT,
                    VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                    VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT, 0,
                    VK_PIPELINE_STAGE_2_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT);

    VkBufferImageCopy reg{};
    reg.imageSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    reg.imageSubresource.layerCount = 1;
    reg.imageExtent = {static_cast<uint32_t>(VectorFont::kAtlasWidth),
                       static_cast<uint32_t>(VectorFont::kAtlasHeight), 1};
    vkCmdCopyBufferToImage(cmd, staging.buffer, fontTexture_.image,
                           VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &reg);

    cmdImageBarrier(cmd, fontTexture_.image, VK_IMAGE_ASPECT_COLOR_BIT,
                    VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                    VK_PIPELINE_STAGE_2_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT,
                    VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    ctx_->endSingleTimeCommands(cmd);
    ctx_->destroyBuffer(staging);
    return true;
}

bool VulkanRenderer::createSamplers() {
    VkSamplerCreateInfo sInfo{};
    sInfo.sType            = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
    sInfo.magFilter        = VK_FILTER_LINEAR;
    sInfo.minFilter        = VK_FILTER_LINEAR;
    sInfo.mipmapMode       = VK_SAMPLER_MIPMAP_MODE_LINEAR;
    sInfo.addressModeU     = VK_SAMPLER_ADDRESS_MODE_REPEAT;
    sInfo.addressModeV     = VK_SAMPLER_ADDRESS_MODE_REPEAT;
    sInfo.addressModeW     = VK_SAMPLER_ADDRESS_MODE_REPEAT;
    sInfo.anisotropyEnable = (ctx_->maxSamplerAnisotropy() > 1.0f) ? VK_TRUE : VK_FALSE;
    sInfo.maxAnisotropy    = ctx_->maxSamplerAnisotropy();
    sInfo.maxLod           = 12.0f;
    if (vkCreateSampler(ctx_->device(), &sInfo, nullptr, &anisoRepeatSampler_) != VK_SUCCESS) return false;

    sInfo.addressModeU     = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sInfo.addressModeV     = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sInfo.addressModeW     = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sInfo.anisotropyEnable = VK_FALSE;
    sInfo.maxAnisotropy    = 1.0f;
    sInfo.maxLod           = 1.0f;
    if (vkCreateSampler(ctx_->device(), &sInfo, nullptr, &linearClampSampler_) != VK_SUCCESS) return false;

    sInfo.maxLod           = static_cast<float>(kCubemapMipLevels);
    if (vkCreateSampler(ctx_->device(), &sInfo, nullptr, &cubemapMipSampler_) != VK_SUCCESS) return false;

    sInfo.magFilter        = VK_FILTER_NEAREST;
    sInfo.minFilter        = VK_FILTER_NEAREST;
    sInfo.mipmapMode       = VK_SAMPLER_MIPMAP_MODE_NEAREST;
    sInfo.addressModeU     = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_BORDER;
    sInfo.addressModeV     = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_BORDER;
    sInfo.borderColor      = VK_BORDER_COLOR_FLOAT_OPAQUE_WHITE;
    sInfo.maxLod           = 0.0f;
    if (vkCreateSampler(ctx_->device(), &sInfo, nullptr, &shadowClampSampler_) != VK_SUCCESS) return false;

    return true;
}

bool VulkanRenderer::createShadowResources() {
    for (int i = 0; i < 3; ++i) {
        if (shadowLayerViews_[i]) {
            vkDestroyImageView(ctx_->device(), shadowLayerViews_[i], nullptr);
            shadowLayerViews_[i] = VK_NULL_HANDLE;
        }
    }
    ctx_->destroyImage(shadowCascadesImg_);

    const uint32_t sz = settings_.shadowMapSize;
    if (!ctx_->createImage(sz, sz, 1, 3, VK_SAMPLE_COUNT_1_BIT,
                           VK_FORMAT_D32_SFLOAT, VK_IMAGE_TILING_OPTIMAL,
                           VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT, 0,
                           VK_IMAGE_ASPECT_DEPTH_BIT, VK_IMAGE_VIEW_TYPE_2D_ARRAY,
                           shadowCascadesImg_))
    {
        return false;
    }

    for (uint32_t layer = 0; layer < 3; ++layer) {
        VkImageViewCreateInfo vi{};
        vi.sType                           = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
        vi.image                           = shadowCascadesImg_.image;
        vi.viewType                        = VK_IMAGE_VIEW_TYPE_2D;
        vi.format                          = VK_FORMAT_D32_SFLOAT;
        vi.subresourceRange.aspectMask     = VK_IMAGE_ASPECT_DEPTH_BIT;
        vi.subresourceRange.baseMipLevel   = 0;
        vi.subresourceRange.levelCount     = 1;
        vi.subresourceRange.baseArrayLayer = layer;
        vi.subresourceRange.layerCount     = 1;
        if (vkCreateImageView(ctx_->device(), &vi, nullptr, &shadowLayerViews_[layer]) != VK_SUCCESS) {
            return false;
        }
    }

    VkCommandBuffer cmd = ctx_->beginSingleTimeCommands();
    cmdImageBarrier(cmd, shadowCascadesImg_.image, VK_IMAGE_ASPECT_DEPTH_BIT,
                    VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                    VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT, 0,
                    VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                    VK_ACCESS_2_SHADER_SAMPLED_READ_BIT,
                    0, 1, 0, 3);
    ctx_->endSingleTimeCommands(cmd);
    return true;
}

bool VulkanRenderer::createCubemapResources() {
    if (!ctx_->createImage(kCubemapSize, kCubemapSize, kCubemapMipLevels, 6,
                           VK_SAMPLE_COUNT_1_BIT, VK_FORMAT_R16G16B16A16_SFLOAT, VK_IMAGE_TILING_OPTIMAL,
                           VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_STORAGE_BIT,
                           VK_IMAGE_CREATE_CUBE_COMPATIBLE_BIT,
                           VK_IMAGE_ASPECT_COLOR_BIT, VK_IMAGE_VIEW_TYPE_CUBE,
                           carEnvCubeImg_))
    {
        return false;
    }

    for (uint32_t face = 0; face < 6; ++face) {
        VkImageViewCreateInfo vi{};
        vi.sType                           = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
        vi.image                           = carEnvCubeImg_.image;
        vi.viewType                        = VK_IMAGE_VIEW_TYPE_2D;
        vi.format                          = VK_FORMAT_R16G16B16A16_SFLOAT;
        vi.subresourceRange.aspectMask     = VK_IMAGE_ASPECT_COLOR_BIT;
        vi.subresourceRange.baseMipLevel   = 0;
        vi.subresourceRange.levelCount     = 1;
        vi.subresourceRange.baseArrayLayer = face;
        vi.subresourceRange.layerCount     = 1;
        if (vkCreateImageView(ctx_->device(), &vi, nullptr, &carEnvFaceViews_[face]) != VK_SUCCESS) {
            return false;
        }
    }

    for (uint32_t mip = 0; mip < kCubemapMipLevels; ++mip) {
        VkImageViewCreateInfo vi{};
        vi.sType                           = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
        vi.image                           = carEnvCubeImg_.image;
        vi.viewType                        = VK_IMAGE_VIEW_TYPE_2D_ARRAY;
        vi.format                          = VK_FORMAT_R16G16B16A16_SFLOAT;
        vi.subresourceRange.aspectMask     = VK_IMAGE_ASPECT_COLOR_BIT;
        vi.subresourceRange.baseMipLevel   = mip;
        vi.subresourceRange.levelCount     = 1;
        vi.subresourceRange.baseArrayLayer = 0;
        vi.subresourceRange.layerCount     = 6;
        if (vkCreateImageView(ctx_->device(), &vi, nullptr, &carEnvMipArrayViews_[mip]) != VK_SUCCESS) {
            return false;
        }
    }

    {
        VkImageViewCreateInfo vi{};
        vi.sType                           = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
        vi.image                           = carEnvCubeImg_.image;
        vi.viewType                        = VK_IMAGE_VIEW_TYPE_CUBE;
        vi.format                          = VK_FORMAT_R16G16B16A16_SFLOAT;
        vi.subresourceRange.aspectMask     = VK_IMAGE_ASPECT_COLOR_BIT;
        vi.subresourceRange.baseMipLevel   = 0;
        vi.subresourceRange.levelCount     = 1;
        vi.subresourceRange.baseArrayLayer = 0;
        vi.subresourceRange.layerCount     = 6;
        if (vkCreateImageView(ctx_->device(), &vi, nullptr, &carEnvMip0CubeView_) != VK_SUCCESS) {
            return false;
        }
    }

    if (!ctx_->createImage(1, 1, 1, 6, VK_SAMPLE_COUNT_1_BIT,
                           VK_FORMAT_R16G16B16A16_SFLOAT, VK_IMAGE_TILING_OPTIMAL,
                           VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT,
                           VK_IMAGE_CREATE_CUBE_COMPATIBLE_BIT,
                           VK_IMAGE_ASPECT_COLOR_BIT, VK_IMAGE_VIEW_TYPE_CUBE,
                           dummyCubeImg_))
    {
        return false;
    }

    if (!ctx_->createImage(kCubemapSize, kCubemapSize, 1, 1,
                           VK_SAMPLE_COUNT_1_BIT, VK_FORMAT_D32_SFLOAT, VK_IMAGE_TILING_OPTIMAL,
                           VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT, 0,
                           VK_IMAGE_ASPECT_DEPTH_BIT, VK_IMAGE_VIEW_TYPE_2D, carEnvDepthImg_))
    {
        return false;
    }

    VkCommandBuffer cmd = ctx_->beginSingleTimeCommands();
    cmdImageBarrier(cmd, carEnvCubeImg_.image, VK_IMAGE_ASPECT_COLOR_BIT,
                    VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                    VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT, 0,
                    VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT,
                    0, kCubemapMipLevels, 0, 6);
    cmdImageBarrier(cmd, dummyCubeImg_.image, VK_IMAGE_ASPECT_COLOR_BIT,
                    VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                    VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT, 0,
                    VK_PIPELINE_STAGE_2_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT,
                    0, 1, 0, 6);
    VkClearColorValue clearZero{{0.0f, 0.0f, 0.0f, 1.0f}};
    VkImageSubresourceRange dummyRange{VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 6};
    vkCmdClearColorImage(cmd, dummyCubeImg_.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, &clearZero, 1, &dummyRange);
    cmdImageBarrier(cmd, dummyCubeImg_.image, VK_IMAGE_ASPECT_COLOR_BIT,
                    VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                    VK_PIPELINE_STAGE_2_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT,
                    VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT,
                    0, 1, 0, 6);
    ctx_->endSingleTimeCommands(cmd);
    forceFullEnvRefresh_ = true;
    return true;
}

void VulkanRenderer::destroyRtResolutionTargets() {
    if (!ctx_) return;
    ctx_->destroyImage(rtRawHalfImg_);
    ctx_->destroyImage(rtHistoryImgs_[0]);
    ctx_->destroyImage(rtHistoryImgs_[1]);
}

bool VulkanRenderer::createRtResolutionTargets() {
    destroyRtResolutionTargets();
    if (!ctx_ || !ctx_->rtDeviceReady()) return true;

    const uint32_t w     = std::max(2u, ctx_->swapchainExtent().width);
    const uint32_t h     = std::max(2u, ctx_->swapchainExtent().height);
    const uint32_t halfW = std::max(1u, (w + 1u) / 2u);
    const uint32_t halfH = std::max(1u, (h + 1u) / 2u);

    if (!ctx_->createImage(halfW, halfH, 1, 1, VK_SAMPLE_COUNT_1_BIT,
                           VK_FORMAT_R16G16B16A16_SFLOAT, VK_IMAGE_TILING_OPTIMAL,
                           VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT, 0,
                           VK_IMAGE_ASPECT_COLOR_BIT, VK_IMAGE_VIEW_TYPE_2D, rtRawHalfImg_))
        return false;

    for (int i = 0; i < 2; ++i) {
        if (!ctx_->createImage(w, h, 1, 1, VK_SAMPLE_COUNT_1_BIT,
                               VK_FORMAT_R16G16B16A16_SFLOAT, VK_IMAGE_TILING_OPTIMAL,
                               VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT, 0,
                               VK_IMAGE_ASPECT_COLOR_BIT, VK_IMAGE_VIEW_TYPE_2D, rtHistoryImgs_[i]))
            return false;
    }

    VkCommandBuffer cmd = ctx_->beginSingleTimeCommands();
    cmdImageBarrier(cmd, rtRawHalfImg_.image, VK_IMAGE_ASPECT_COLOR_BIT,
                    VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                    VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT, 0,
                    VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);

    VkClearColorValue zeroClear{{0.0f, 0.0f, 0.0f, 0.0f}};
    VkImageSubresourceRange range{VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
    for (int i = 0; i < 2; ++i) {
        cmdImageBarrier(cmd, rtHistoryImgs_[i].image, VK_IMAGE_ASPECT_COLOR_BIT,
                        VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                        VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT, 0,
                        VK_PIPELINE_STAGE_2_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT);
        vkCmdClearColorImage(cmd, rtHistoryImgs_[i].image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, &zeroClear, 1, &range);
        cmdImageBarrier(cmd, rtHistoryImgs_[i].image, VK_IMAGE_ASPECT_COLOR_BIT,
                        VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                        VK_PIPELINE_STAGE_2_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT,
                        VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    }
    ctx_->endSingleTimeCommands(cmd);
    rtResetHistory_ = true;
    return true;
}

void VulkanRenderer::destroyResolutionDependentTargets() {
    if (!ctx_) return;
    ctx_->destroyImage(planarReflColorImg_);
    ctx_->destroyImage(planarReflDepthImg_);
    ctx_->destroyImage(msaaColorImg_);
    ctx_->destroyImage(msaaReflGuideImg_);
    ctx_->destroyImage(msaaDepthImg_);
    ctx_->destroyImage(hdrResolvedImg_);
    ctx_->destroyImage(reflGuideResolvedImg_);
    ctx_->destroyImage(depthResolvedImg_);
    for (auto& b : bloomImgs_) ctx_->destroyImage(b);
    destroyRtResolutionTargets();
}

bool VulkanRenderer::createResolutionDependentTargets() {
    destroyResolutionDependentTargets();

    const uint32_t w = std::max(2u, ctx_->swapchainExtent().width);
    const uint32_t h = std::max(2u, ctx_->swapchainExtent().height);
    const uint32_t reflW = std::max(2u, w / 2u);
    const uint32_t reflH = std::max(2u, h / 2u);

    // 1. Wet Asphalt Planar Reflection Half-Res Targets (used in raster mode)
    if (!ctx_->createImage(reflW, reflH, 1, 1, VK_SAMPLE_COUNT_1_BIT,
                           VK_FORMAT_R16G16B16A16_SFLOAT, VK_IMAGE_TILING_OPTIMAL,
                           VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT, 0,
                           VK_IMAGE_ASPECT_COLOR_BIT, VK_IMAGE_VIEW_TYPE_2D, planarReflColorImg_))
        return false;

    if (!ctx_->createImage(reflW, reflH, 1, 1, VK_SAMPLE_COUNT_1_BIT,
                           VK_FORMAT_D32_SFLOAT, VK_IMAGE_TILING_OPTIMAL,
                           VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT, 0,
                           VK_IMAGE_ASPECT_DEPTH_BIT, VK_IMAGE_VIEW_TYPE_2D, planarReflDepthImg_))
        return false;

    // 2. Main MSAA (if 4x) + 1x Resolved HDR Color, Reflection Guide & Depth Targets
    if (ctx_->msaaSamples() > VK_SAMPLE_COUNT_1_BIT) {
        if (!ctx_->createImage(w, h, 1, 1, ctx_->msaaSamples(),
                               VK_FORMAT_R16G16B16A16_SFLOAT, VK_IMAGE_TILING_OPTIMAL,
                               VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT, 0,
                               VK_IMAGE_ASPECT_COLOR_BIT, VK_IMAGE_VIEW_TYPE_2D, msaaColorImg_))
            return false;

        if (!ctx_->createImage(w, h, 1, 1, ctx_->msaaSamples(),
                               VK_FORMAT_R16G16B16A16_SFLOAT, VK_IMAGE_TILING_OPTIMAL,
                               VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT, 0,
                               VK_IMAGE_ASPECT_COLOR_BIT, VK_IMAGE_VIEW_TYPE_2D, msaaReflGuideImg_))
            return false;

        if (!ctx_->createImage(w, h, 1, 1, ctx_->msaaSamples(),
                               VK_FORMAT_D32_SFLOAT, VK_IMAGE_TILING_OPTIMAL,
                               VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT, 0,
                               VK_IMAGE_ASPECT_DEPTH_BIT, VK_IMAGE_VIEW_TYPE_2D, msaaDepthImg_))
            return false;
    }

    VkImageUsageFlags hdrUsage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
    if (ctx_->rtDeviceReady()) {
        hdrUsage |= VK_IMAGE_USAGE_STORAGE_BIT;
    }
    if (!ctx_->createImage(w, h, 1, 1, VK_SAMPLE_COUNT_1_BIT,
                           VK_FORMAT_R16G16B16A16_SFLOAT, VK_IMAGE_TILING_OPTIMAL,
                           hdrUsage, 0,
                           VK_IMAGE_ASPECT_COLOR_BIT, VK_IMAGE_VIEW_TYPE_2D, hdrResolvedImg_))
        return false;

    if (!ctx_->createImage(w, h, 1, 1, VK_SAMPLE_COUNT_1_BIT,
                           VK_FORMAT_R16G16B16A16_SFLOAT, VK_IMAGE_TILING_OPTIMAL,
                           VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT, 0,
                           VK_IMAGE_ASPECT_COLOR_BIT, VK_IMAGE_VIEW_TYPE_2D, reflGuideResolvedImg_))
        return false;

    if (!ctx_->createImage(w, h, 1, 1, VK_SAMPLE_COUNT_1_BIT,
                           VK_FORMAT_D32_SFLOAT, VK_IMAGE_TILING_OPTIMAL,
                           VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT, 0,
                           VK_IMAGE_ASPECT_DEPTH_BIT, VK_IMAGE_VIEW_TYPE_2D, depthResolvedImg_))
        return false;

    // 3. Multi-Scale Bloom Pyramid (1/2, 1/4, 1/8 resolution)
    uint32_t bw = w, bh = h;
    for (int i = 0; i < 3; ++i) {
        bw = std::max(1u, bw / 2u);
        bh = std::max(1u, bh / 2u);
        if (!ctx_->createImage(bw, bh, 1, 1, VK_SAMPLE_COUNT_1_BIT,
                               VK_FORMAT_R16G16B16A16_SFLOAT, VK_IMAGE_TILING_OPTIMAL,
                               VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT, 0,
                               VK_IMAGE_ASPECT_COLOR_BIT, VK_IMAGE_VIEW_TYPE_2D, bloomImgs_[i]))
            return false;
    }

    VkCommandBuffer cmd = ctx_->beginSingleTimeCommands();
    cmdImageBarrier(cmd, planarReflColorImg_.image, VK_IMAGE_ASPECT_COLOR_BIT,
                    VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                    VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT, 0,
                    VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    cmdImageBarrier(cmd, hdrResolvedImg_.image, VK_IMAGE_ASPECT_COLOR_BIT,
                    VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                    VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT, 0,
                    VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    cmdImageBarrier(cmd, reflGuideResolvedImg_.image, VK_IMAGE_ASPECT_COLOR_BIT,
                    VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                    VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT, 0,
                    VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    cmdImageBarrier(cmd, depthResolvedImg_.image, VK_IMAGE_ASPECT_DEPTH_BIT,
                    VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                    VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT, 0,
                    VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    for (int i = 0; i < 3; ++i) {
        cmdImageBarrier(cmd, bloomImgs_[i].image, VK_IMAGE_ASPECT_COLOR_BIT,
                        VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                        VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT, 0,
                        VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    }
    ctx_->endSingleTimeCommands(cmd);

    if (ctx_->rtDeviceReady()) {
        if (!createRtResolutionTargets()) return false;
    }
    return true;
}

bool VulkanRenderer::createDescriptors() {
    VkDevice dev = ctx_->device();

    // 1. Global Scene Descriptor Set Layout (Set 0 — shared by graphics & optional RT compute)
    const VkShaderStageFlags globalImgStages = ctx_->rtDeviceReady()
        ? (VK_SHADER_STAGE_FRAGMENT_BIT | VK_SHADER_STAGE_COMPUTE_BIT)
        : VK_SHADER_STAGE_FRAGMENT_BIT;
    const VkShaderStageFlags globalUboStages = VK_SHADER_STAGE_VERTEX_BIT | globalImgStages;

    VkDescriptorSetLayoutBinding globalBindings[5]{};
    globalBindings[0] = {0, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC, 1, globalUboStages, nullptr};
    globalBindings[1] = {1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, globalImgStages, nullptr};
    globalBindings[2] = {2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, globalImgStages, nullptr};
    globalBindings[3] = {3, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, globalImgStages, nullptr};
    globalBindings[4] = {4, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 8, globalImgStages, nullptr};

    VkDescriptorSetLayoutCreateInfo dslInfo{};
    dslInfo.sType        = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    dslInfo.bindingCount = 5;
    dslInfo.pBindings    = globalBindings;
    if (vkCreateDescriptorSetLayout(dev, &dslInfo, nullptr, &globalSetLayout_) != VK_SUCCESS) return false;

    // 2. Cubemap Prefilter Compute Layout
    VkDescriptorSetLayoutBinding prefBindings[2] = {
        {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
        {1, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE,          1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr}
    };
    dslInfo.bindingCount = 2;
    dslInfo.pBindings    = prefBindings;
    if (vkCreateDescriptorSetLayout(dev, &dslInfo, nullptr, &prefilterSetLayout_) != VK_SUCCESS) return false;

    // 3. Auto-Exposure & Depth Sun Flare Compute Layout
    VkDescriptorSetLayoutBinding expBindings[3] = {
        {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
        {1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
        {2, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,         1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr}
    };
    dslInfo.bindingCount = 3;
    dslInfo.pBindings    = expBindings;
    if (vkCreateDescriptorSetLayout(dev, &dslInfo, nullptr, &exposureSetLayout_) != VK_SUCCESS) return false;

    // 4. Bloom Compute Layout
    VkDescriptorSetLayoutBinding bloomBindings[2] = {
        {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
        {1, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE,          1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr}
    };
    dslInfo.bindingCount = 2;
    dslInfo.pBindings    = bloomBindings;
    if (vkCreateDescriptorSetLayout(dev, &dslInfo, nullptr, &bloomSetLayout_) != VK_SUCCESS) return false;

    // 5. Post-Process Composite Layout
    VkDescriptorSetLayoutBinding postBindings[4] = {
        {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr},
        {1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr},
        {2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr},
        {3, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,         1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr}
    };
    dslInfo.bindingCount = 4;
    dslInfo.pBindings    = postBindings;
    if (vkCreateDescriptorSetLayout(dev, &dslInfo, nullptr, &postSetLayout_) != VK_SUCCESS) return false;

    // 6. UI / Vector Font Layout
    VkDescriptorSetLayoutBinding uiBinding = {0, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_FRAGMENT_BIT, nullptr};
    dslInfo.bindingCount = 1;
    dslInfo.pBindings    = &uiBinding;
    if (vkCreateDescriptorSetLayout(dev, &dslInfo, nullptr, &uiSetLayout_) != VK_SUCCESS) return false;

    // Descriptor Pool (strictly skips VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR when !ctx_->rtDeviceReady()!)
    std::vector<VkDescriptorPoolSize> poolSizes = {
        {VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC, 16},
        {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 128},
        {VK_DESCRIPTOR_TYPE_STORAGE_IMAGE,          24},
        {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,         24}
    };
    if (ctx_->rtDeviceReady()) {
        poolSizes.push_back({VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR, 4});
    }

    VkDescriptorPoolCreateInfo poolInfo{};
    poolInfo.sType         = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    poolInfo.maxSets       = 44;
    poolInfo.poolSizeCount = static_cast<uint32_t>(poolSizes.size());
    poolInfo.pPoolSizes    = poolSizes.data();
    if (vkCreateDescriptorPool(dev, &poolInfo, nullptr, &descPool_) != VK_SUCCESS) return false;

    auto allocSet = [&](VkDescriptorSetLayout layout, VkDescriptorSet& outSet) -> bool {
        VkDescriptorSetAllocateInfo ai{};
        ai.sType              = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
        ai.descriptorPool     = descPool_;
        ai.descriptorSetCount = 1;
        ai.pSetLayouts        = &layout;
        return vkAllocateDescriptorSets(dev, &ai, &outSet) == VK_SUCCESS;
    };

    for (uint32_t f = 0; f < kMaxFramesInFlight; ++f) {
        if (!allocSet(globalSetLayout_, globalSets_[f])) return false;
        if (!allocSet(globalSetLayout_, reflGlobalSets_[f])) return false;
    }
    for (uint32_t m = 0; m < kCubemapMipLevels - 1; ++m) {
        if (!allocSet(prefilterSetLayout_, prefilterSets_[m])) return false;
    }
    if (!allocSet(exposureSetLayout_, exposureSet_)) return false;
    for (int b = 0; b < 3; ++b) {
        if (!allocSet(bloomSetLayout_, bloomSets_[b])) return false;
    }
    if (!allocSet(postSetLayout_, postSet_)) return false;
    if (!allocSet(uiSetLayout_, uiSet_)) return false;

    {
        VkDescriptorImageInfo fontImgInfo{linearClampSampler_, fontTexture_.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        VkWriteDescriptorSet w{};
        w.sType           = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        w.dstSet          = uiSet_;
        w.dstBinding      = 0;
        w.descriptorCount = 1;
        w.descriptorType  = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        w.pImageInfo      = &fontImgInfo;
        vkUpdateDescriptorSets(dev, 1, &w, 0, nullptr);
    }

    for (uint32_t m = 0; m < kCubemapMipLevels - 1; ++m) {
        VkDescriptorImageInfo srcCube{cubemapMipSampler_, carEnvMip0CubeView_, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        VkDescriptorImageInfo dstMip {VK_NULL_HANDLE, carEnvMipArrayViews_[m + 1], VK_IMAGE_LAYOUT_GENERAL};
        VkWriteDescriptorSet writes[2]{};
        writes[0].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        writes[0].dstSet = prefilterSets_[m];
        writes[0].dstBinding = 0;
        writes[0].descriptorCount = 1;
        writes[0].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        writes[0].pImageInfo = &srcCube;

        writes[1].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        writes[1].dstSet = prefilterSets_[m];
        writes[1].dstBinding = 1;
        writes[1].descriptorCount = 1;
        writes[1].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
        writes[1].pImageInfo = &dstMip;
        vkUpdateDescriptorSets(dev, 2, writes, 0, nullptr);
    }

    updateDynamicTargetDescriptors();
    return true;
}

void VulkanRenderer::updateDynamicTargetDescriptors() {
    VkDevice dev = ctx_->device();

    VkDescriptorImageInfo texInfos[8]{};
    for (int t = 0; t < 8; ++t) {
        texInfos[t].sampler     = (t == 6) ? linearClampSampler_ : anisoRepeatSampler_;
        texInfos[t].imageView   = materialTextures_[t].view;
        texInfos[t].imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    }
    VkDescriptorImageInfo shadowInfo{shadowClampSampler_, shadowCascadesImg_.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    VkDescriptorImageInfo cubeInfo  {cubemapMipSampler_,  carEnvCubeImg_.view,     VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    VkDescriptorImageInfo planarInfo{linearClampSampler_, planarReflColorImg_.view,VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    VkDescriptorImageInfo dummyCube {cubemapMipSampler_,  dummyCubeImg_.view,      VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    VkDescriptorImageInfo dummy2D   {linearClampSampler_, materialTextures_[0].view,VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};

    for (uint32_t f = 0; f < kMaxFramesInFlight; ++f) {
        VkDescriptorBufferInfo uboInfo{frames_[f].uboRing.buffer, 0, sizeof(GlobalFrameUBOData)};
        VkWriteDescriptorSet writes[5]{};
        writes[0] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, globalSets_[f], 0, 0, 1, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC, nullptr, &uboInfo, nullptr};
        writes[1] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, globalSets_[f], 1, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &shadowInfo, nullptr, nullptr};
        writes[2] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, globalSets_[f], 2, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &cubeInfo,   nullptr, nullptr};
        writes[3] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, globalSets_[f], 3, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &planarInfo, nullptr, nullptr};
        writes[4] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, globalSets_[f], 4, 0, 8, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, texInfos,    nullptr, nullptr};
        vkUpdateDescriptorSets(dev, 5, writes, 0, nullptr);

        VkWriteDescriptorSet rWrites[5]{};
        rWrites[0] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, reflGlobalSets_[f], 0, 0, 1, VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC, nullptr, &uboInfo, nullptr};
        rWrites[1] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, reflGlobalSets_[f], 1, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &shadowInfo, nullptr, nullptr};
        rWrites[2] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, reflGlobalSets_[f], 2, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &dummyCube,  nullptr, nullptr};
        rWrites[3] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, reflGlobalSets_[f], 3, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &dummy2D,    nullptr, nullptr};
        rWrites[4] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, reflGlobalSets_[f], 4, 0, 8, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, texInfos,    nullptr, nullptr};
        vkUpdateDescriptorSets(dev, 5, rWrites, 0, nullptr);
    }

    {
        VkDescriptorImageInfo hdrInfo  {linearClampSampler_, hdrResolvedImg_.view,   VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        VkDescriptorImageInfo depthInfo{linearClampSampler_, depthResolvedImg_.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        VkDescriptorBufferInfo ssboInfo{exposureFlareStateBuf_.buffer, 0, exposureFlareStateBuf_.size};

        VkWriteDescriptorSet writes[3] = {
            {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, exposureSet_, 0, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &hdrInfo,   nullptr, nullptr},
            {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, exposureSet_, 1, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &depthInfo, nullptr, nullptr},
            {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, exposureSet_, 2, 0, 1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,         nullptr,    &ssboInfo, nullptr}
        };
        vkUpdateDescriptorSets(dev, 3, writes, 0, nullptr);
    }

    for (int b = 0; b < 3; ++b) {
        VkImageView srcView = (b == 0) ? hdrResolvedImg_.view : bloomImgs_[b - 1].view;
        VkDescriptorImageInfo srcInfo{linearClampSampler_, srcView, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        VkDescriptorImageInfo dstInfo{VK_NULL_HANDLE, bloomImgs_[b].view, VK_IMAGE_LAYOUT_GENERAL};
        VkWriteDescriptorSet writes[2] = {
            {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, bloomSets_[b], 0, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &srcInfo, nullptr, nullptr},
            {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, bloomSets_[b], 1, 0, 1, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE,          &dstInfo, nullptr, nullptr}
        };
        vkUpdateDescriptorSets(dev, 2, writes, 0, nullptr);
    }

    {
        VkDescriptorImageInfo hdrInfo {linearClampSampler_, hdrResolvedImg_.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        VkDescriptorImageInfo bMidInfo{linearClampSampler_, bloomImgs_[1].view,   VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        VkDescriptorImageInfo bWidInfo{linearClampSampler_, bloomImgs_[2].view,   VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        VkDescriptorBufferInfo ssboInfo{exposureFlareStateBuf_.buffer, 0, exposureFlareStateBuf_.size};

        VkWriteDescriptorSet writes[4] = {
            {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, postSet_, 0, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &hdrInfo,  nullptr, nullptr},
            {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, postSet_, 1, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &bMidInfo, nullptr, nullptr},
            {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, postSet_, 2, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &bWidInfo, nullptr, nullptr},
            {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, postSet_, 3, 0, 1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,         nullptr,   &ssboInfo, nullptr}
        };
        vkUpdateDescriptorSets(dev, 4, writes, 0, nullptr);
    }

    if (rtSubsystemReady_) {
        updateRtDescriptors();
    }
}

void VulkanRenderer::updateRtDescriptors() {
    if (!ctx_ || !ctx_->rtDeviceReady() || !rtSubsystemReady_) return;
    VkDevice dev = ctx_->device();

    VkDescriptorImageInfo depthInfo{linearClampSampler_, depthResolvedImg_.view,     VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    VkDescriptorImageInfo guideInfo{linearClampSampler_, reflGuideResolvedImg_.view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    VkDescriptorImageInfo rawWrite {VK_NULL_HANDLE,      rtRawHalfImg_.view,         VK_IMAGE_LAYOUT_GENERAL};
    VkDescriptorImageInfo rawRead  {linearClampSampler_, rtRawHalfImg_.view,         VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    VkDescriptorImageInfo hdrRw    {VK_NULL_HANDLE,      hdrResolvedImg_.view,       VK_IMAGE_LAYOUT_GENERAL};
    VkDescriptorBufferInfo vBufInfo{rtGlobalVertexBuf_.buffer, 0, rtGlobalVertexBuf_.size};
    VkDescriptorBufferInfo iBufInfo{rtGlobalIndexBuf_.buffer,  0, rtGlobalIndexBuf_.size};

    for (uint32_t f = 0; f < kMaxFramesInFlight; ++f) {
        FrameResources& fr = frames_[f];
        if (!fr.rtTraceSet || !fr.tlas) continue;

        VkWriteDescriptorSetAccelerationStructureKHR asWrite{};
        asWrite.sType                      = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET_ACCELERATION_STRUCTURE_KHR;
        asWrite.accelerationStructureCount = 1;
        asWrite.pAccelerationStructures    = &fr.tlas;

        VkDescriptorBufferInfo metaInfo{fr.rtInstanceMetaBuf.buffer, 0, fr.rtInstanceMetaBuf.size};

        VkWriteDescriptorSet writes[7]{};
        writes[0] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, &asWrite, fr.rtTraceSet, 0, 0, 1, VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR, nullptr, nullptr, nullptr};
        writes[1] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr,  fr.rtTraceSet, 1, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &depthInfo, nullptr, nullptr};
        writes[2] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr,  fr.rtTraceSet, 2, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &guideInfo, nullptr, nullptr};
        writes[3] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr,  fr.rtTraceSet, 3, 0, 1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,         nullptr, &vBufInfo,  nullptr};
        writes[4] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr,  fr.rtTraceSet, 4, 0, 1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,         nullptr, &iBufInfo,  nullptr};
        writes[5] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr,  fr.rtTraceSet, 5, 0, 1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,         nullptr, &metaInfo,  nullptr};
        writes[6] = {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr,  fr.rtTraceSet, 6, 0, 1, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE,          &rawWrite, nullptr, nullptr};
        vkUpdateDescriptorSets(dev, 7, writes, 0, nullptr);
    }

    for (int p = 0; p < 2; ++p) {
        if (!rtReconstructSets_[p]) continue;
        int prevIdx = p;
        int nextIdx = 1 - p;
        VkDescriptorImageInfo histPrev{linearClampSampler_, rtHistoryImgs_[prevIdx].view, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
        VkDescriptorImageInfo histNext{VK_NULL_HANDLE,      rtHistoryImgs_[nextIdx].view, VK_IMAGE_LAYOUT_GENERAL};

        VkWriteDescriptorSet writes[6] = {
            {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, rtReconstructSets_[p], 0, 0, 1, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE,          &hdrRw,     nullptr, nullptr},
            {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, rtReconstructSets_[p], 1, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &rawRead,   nullptr, nullptr},
            {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, rtReconstructSets_[p], 2, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &guideInfo, nullptr, nullptr},
            {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, rtReconstructSets_[p], 3, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &depthInfo, nullptr, nullptr},
            {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, rtReconstructSets_[p], 4, 0, 1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, &histPrev,  nullptr, nullptr},
            {VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, rtReconstructSets_[p], 5, 0, 1, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE,          &histNext,  nullptr, nullptr}
        };
        vkUpdateDescriptorSets(dev, 6, writes, 0, nullptr);
    }
}

bool VulkanRenderer::initRayTracingSubsystem(
    const Track& track,
    const std::array<CarModelMeshes, static_cast<size_t>(CarArchetype::Count)>& carMeshes)
{
    // STRICT RULE: Never load RT shaders or allocate AS resources when RT device extensions are inactive!
    if (!ctx_ || !ctx_->rtDeviceReady()) {
        return false;
    }

    VkDevice dev = ctx_->device();
    const RtDispatchTable& rt = ctx_->rtProcs();
    if (!rt.isComplete()) {
        rtRuntimeFallbackReason_ = "Incomplete KHR acceleration structure dispatch table";
        return false;
    }

    VkShaderModule shRtTrace = loadShaderModule(shaderDir_ + L"\\rt_reflections.comp.spv");
    VkShaderModule shRtRecon = loadShaderModule(shaderDir_ + L"\\rt_reconstruct.comp.spv");
    if (!shRtTrace || !shRtRecon) {
        if (shRtTrace) vkDestroyShaderModule(dev, shRtTrace, nullptr);
        if (shRtRecon) vkDestroyShaderModule(dev, shRtRecon, nullptr);
        rtRuntimeFallbackReason_ = "Missing rt_reflections.comp.spv or rt_reconstruct.comp.spv";
        return false;
    }

    auto failRt = [&](const char* reason) -> bool {
        if (shRtTrace) vkDestroyShaderModule(dev, shRtTrace, nullptr);
        if (shRtRecon) vkDestroyShaderModule(dev, shRtRecon, nullptr);
        destroyRayTracingSubsystem();
        rtRuntimeFallbackReason_ = reason;
        return false;
    };

    // 1. Create RT Descriptor Set Layouts, Pipeline Layouts & Compute Pipelines
    {
        VkDescriptorSetLayoutBinding traceBindings[7] = {
            {0, VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
            {1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,     1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
            {2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,     1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
            {3, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,             1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
            {4, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,             1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
            {5, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,             1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
            {6, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE,              1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr}
        };
        VkDescriptorSetLayoutCreateInfo dslInfo{};
        dslInfo.sType        = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
        dslInfo.bindingCount = 7;
        dslInfo.pBindings    = traceBindings;
        if (vkCreateDescriptorSetLayout(dev, &dslInfo, nullptr, &rtTraceSetLayout_) != VK_SUCCESS) {
            return failRt("Failed to create RT trace descriptor set layout");
        }

        VkDescriptorSetLayoutBinding reconBindings[6] = {
            {0, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE,          1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
            {1, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
            {2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
            {3, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
            {4, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr},
            {5, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE,          1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr}
        };
        dslInfo.bindingCount = 6;
        dslInfo.pBindings    = reconBindings;
        if (vkCreateDescriptorSetLayout(dev, &dslInfo, nullptr, &rtReconstructSetLayout_) != VK_SUCCESS) {
            return failRt("Failed to create RT reconstruct descriptor set layout");
        }

        VkDescriptorSetLayout traceLayouts[2] = {globalSetLayout_, rtTraceSetLayout_};
        VkPushConstantRange tracePcr{VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(RtTracePushConstants)};
        VkPipelineLayoutCreateInfo plInfo{};
        plInfo.sType                  = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        plInfo.setLayoutCount         = 2;
        plInfo.pSetLayouts            = traceLayouts;
        plInfo.pushConstantRangeCount = 1;
        plInfo.pPushConstantRanges    = &tracePcr;
        if (vkCreatePipelineLayout(dev, &plInfo, nullptr, &rtTracePipeLayout_) != VK_SUCCESS) {
            return failRt("Failed to create RT trace pipeline layout");
        }

        VkPushConstantRange reconPcr{VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(RtReconstructPushConstants)};
        plInfo.setLayoutCount         = 1;
        plInfo.pSetLayouts            = &rtReconstructSetLayout_;
        plInfo.pPushConstantRanges    = &reconPcr;
        if (vkCreatePipelineLayout(dev, &plInfo, nullptr, &rtReconstructPipeLayout_) != VK_SUCCESS) {
            return failRt("Failed to create RT reconstruct pipeline layout");
        }

        auto makeComp = [&](VkShaderModule cs, VkPipelineLayout layout, VkPipeline& outP) {
            VkComputePipelineCreateInfo ci{};
            ci.sType        = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
            ci.stage.sType  = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
            ci.stage.stage  = VK_SHADER_STAGE_COMPUTE_BIT;
            ci.stage.module = cs;
            ci.stage.pName  = "main";
            ci.layout       = layout;
            return vkCreateComputePipelines(dev, VK_NULL_HANDLE, 1, &ci, nullptr, &outP) == VK_SUCCESS;
        };
        if (!makeComp(shRtTrace, rtTracePipeLayout_, rtTraceCompPipe_) ||
            !makeComp(shRtRecon, rtReconstructPipeLayout_, rtReconstructCompPipe_))
        {
            return failRt("Failed to compile RT Vulkan compute pipelines");
        }

        vkDestroyShaderModule(dev, shRtTrace, nullptr); shRtTrace = VK_NULL_HANDLE;
        vkDestroyShaderModule(dev, shRtRecon, nullptr); shRtRecon = VK_NULL_HANDLE;
    }

    // 2. Pack all static scene & 4-car meshes into unified RT Vertex/Index buffers and build immutable BLASes
    struct PendingBlasMesh {
        const MeshData* mesh         = nullptr;
        uint32_t        vertexOffset = 0;
        uint32_t        vertexCount  = 0;
        uint32_t        indexOffset  = 0;
        uint32_t        primitiveCnt = 0;
        VkDeviceSize    asSize       = 0;
        VkDeviceSize    asOffset     = 0;
        VkDeviceSize    scratchSize  = 0;
    };

    std::vector<PendingBlasMesh> pending;
    pending.reserve(80);
    size_t totalVerts   = 0;
    size_t totalIndices = 0;

    auto registerBlasSource = [&](const MeshData& m) -> int {
        if (m.vertices.empty() || m.indices.size() < 3) return -1;
        PendingBlasMesh pm{};
        pm.mesh         = &m;
        pm.vertexOffset = static_cast<uint32_t>(totalVerts);
        pm.vertexCount  = static_cast<uint32_t>(m.vertices.size());
        pm.indexOffset  = static_cast<uint32_t>(totalIndices);
        pm.primitiveCnt = static_cast<uint32_t>(m.indices.size() / 3u);
        totalVerts     += m.vertices.size();
        totalIndices   += pm.primitiveCnt * 3u;
        int idx = static_cast<int>(pending.size());
        pending.push_back(pm);
        return idx;
    };

    rtTrackSectionBlasIdx_.resize(track.sections().size(), -1);
    for (size_t i = 0; i < track.sections().size(); ++i) {
        rtTrackSectionBlasIdx_[i] = registerBlasSource(track.sections()[i].lod0);
    }
    rtStartArchBlasIdx_ = registerBlasSource(track.startArchAndPropsMesh());

    rtTerrainChunkBlasIdx_.resize(track.terrainChunks().size(), -1);
    for (size_t i = 0; i < track.terrainChunks().size(); ++i) {
        rtTerrainChunkBlasIdx_[i] = registerBlasSource(track.terrainChunks()[i].lod0);
    }

    for (size_t f = 0; f < static_cast<size_t>(FoliageType::Count); ++f) {
        rtFoliageBlasIdx_[f] = registerBlasSource(track.foliagePrototypeLod0(static_cast<FoliageType>(f)));
    }

    for (size_t c = 0; c < static_cast<size_t>(CarArchetype::Count); ++c) {
        rtCarBlas_[c].bodyOpaqueIdx    = registerBlasSource(carMeshes[c].bodyOpaque);
        rtCarBlas_[c].bodyGlassIdx     = registerBlasSource(carMeshes[c].bodyGlass);
        rtCarBlas_[c].wheelRotatingIdx = registerBlasSource(carMeshes[c].wheelRotating);
        rtCarBlas_[c].brakeCaliperIdx  = registerBlasSource(carMeshes[c].brakeCaliper);
    }

    if (pending.empty()) {
        return failRt("No valid scene geometry available for BLAS build");
    }

    {
        std::vector<RtVertexPacked> packedVerts(totalVerts);
        std::vector<uint32_t>       packedIndices(totalIndices);

        for (const auto& pm : pending) {
            const auto& svList = pm.mesh->vertices;
            for (uint32_t v = 0; v < pm.vertexCount; ++v) {
                const SceneVertex& sv = svList[v];
                RtVertexPacked& dv = packedVerts[pm.vertexOffset + v];
                dv.px = sv.pos.x;    dv.py = sv.pos.y;    dv.pz = sv.pos.z;
                dv.materialIdF = static_cast<float>(sv.materialId);
                dv.nx = sv.normal.x; dv.ny = sv.normal.y; dv.nz = sv.normal.z;
                dv.u  = sv.uv.x;
                dv.cr = sv.color.x;  dv.cg = sv.color.y;  dv.cb = sv.color.z;
                dv.v  = sv.uv.y;
            }
            std::memcpy(packedIndices.data() + pm.indexOffset,
                        pm.mesh->indices.data(),
                        static_cast<size_t>(pm.primitiveCnt) * 3u * sizeof(uint32_t));
        }

        const VkBufferUsageFlags rtGeoUsage =
            VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
            VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT |
            VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_BIT_KHR;

        if (!ctx_->uploadToDeviceBuffer(packedVerts.data(),
                                        packedVerts.size() * sizeof(RtVertexPacked),
                                        rtGeoUsage, rtGlobalVertexBuf_) ||
            !ctx_->uploadToDeviceBuffer(packedIndices.data(),
                                        packedIndices.size() * sizeof(uint32_t),
                                        rtGeoUsage, rtGlobalIndexBuf_))
        {
            return failRt("Failed uploading global RT vertex/index buffers");
        }
    }

    // Query build sizes for all static BLASes and sub-allocate from one 256B-aligned pool buffer
    VkDeviceSize totalBlasPoolBytes = 0;
    VkDeviceSize maxBlasScratchBytes = 4096;
    for (auto& pm : pending) {
        VkAccelerationStructureGeometryKHR geom{};
        geom.sType                           = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR;
        geom.geometryType                    = VK_GEOMETRY_TYPE_TRIANGLES_KHR;
        geom.flags                           = VK_GEOMETRY_OPAQUE_BIT_KHR;
        geom.geometry.triangles.sType        = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_TRIANGLES_DATA_KHR;
        geom.geometry.triangles.vertexFormat = VK_FORMAT_R32G32B32_SFLOAT;
        geom.geometry.triangles.vertexStride = sizeof(RtVertexPacked);
        geom.geometry.triangles.maxVertex    = pm.vertexCount - 1u;
        geom.geometry.triangles.indexType    = VK_INDEX_TYPE_UINT32;

        VkAccelerationStructureBuildGeometryInfoKHR bInfo{};
        bInfo.sType         = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR;
        bInfo.type          = VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR;
        bInfo.flags         = VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_TRACE_BIT_KHR;
        bInfo.mode          = VK_BUILD_ACCELERATION_STRUCTURE_MODE_BUILD_KHR;
        bInfo.geometryCount = 1;
        bInfo.pGeometries   = &geom;

        VkAccelerationStructureBuildSizesInfoKHR sInfo{};
        sInfo.sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_SIZES_INFO_KHR;
        rt.getAccelerationStructureBuildSizes(
            dev, VK_ACCELERATION_STRUCTURE_BUILD_TYPE_DEVICE_KHR, &bInfo, &pm.primitiveCnt, &sInfo);

        totalBlasPoolBytes = (totalBlasPoolBytes + 255ull) & ~255ull;
        pm.asOffset        = totalBlasPoolBytes;
        pm.asSize          = sInfo.accelerationStructureSize;
        pm.scratchSize     = sInfo.buildScratchSize;
        totalBlasPoolBytes += pm.asSize;
        maxBlasScratchBytes = std::max(maxBlasScratchBytes, pm.scratchSize);
    }

    if (!ctx_->createBuffer(totalBlasPoolBytes,
                            VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_STORAGE_BIT_KHR | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT,
                            VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, rtBlasPoolBuf_))
    {
        return failRt("Failed allocating device-local BLAS pool buffer");
    }

    GpuBuffer blasScratchBuf;
    if (!ctx_->createBuffer(maxBlasScratchBytes,
                            VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT,
                            VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, blasScratchBuf, false,
                            ctx_->asScratchAlignment()))
    {
        return failRt("Failed allocating BLAS build scratch buffer");
    }

    rtBlasEntries_.resize(pending.size());
    for (size_t i = 0; i < pending.size(); ++i) {
        const auto& pm = pending[i];
        VkAccelerationStructureCreateInfoKHR ci{};
        ci.sType  = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_CREATE_INFO_KHR;
        ci.buffer = rtBlasPoolBuf_.buffer;
        ci.offset = pm.asOffset;
        ci.size   = pm.asSize;
        ci.type   = VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR;
        if (rt.createAccelerationStructure(dev, &ci, nullptr, &rtBlasEntries_[i].handle) != VK_SUCCESS) {
            ctx_->destroyBuffer(blasScratchBuf);
            return failRt("vkCreateAccelerationStructureKHR failed for static BLAS");
        }
        rtBlasEntries_[i].vertexOffset   = pm.vertexOffset;
        rtBlasEntries_[i].indexOffset    = pm.indexOffset;
        rtBlasEntries_[i].primitiveCount = pm.primitiveCnt;
        rtBlasEntries_[i].localBounds    = pm.mesh->bounds;
    }

    // Build all static immutable BLASes once on the GPU
    {
        VkCommandBuffer cmd = ctx_->beginSingleTimeCommands();
        for (size_t i = 0; i < pending.size(); ++i) {
            const auto& pm = pending[i];
            VkAccelerationStructureGeometryKHR geom{};
            geom.sType                           = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR;
            geom.geometryType                    = VK_GEOMETRY_TYPE_TRIANGLES_KHR;
            geom.flags                           = VK_GEOMETRY_OPAQUE_BIT_KHR;
            geom.geometry.triangles.sType        = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_TRIANGLES_DATA_KHR;
            geom.geometry.triangles.vertexFormat = VK_FORMAT_R32G32B32_SFLOAT;
            geom.geometry.triangles.vertexData.deviceAddress =
                rtGlobalVertexBuf_.deviceAddress + static_cast<VkDeviceSize>(pm.vertexOffset) * sizeof(RtVertexPacked);
            geom.geometry.triangles.vertexStride = sizeof(RtVertexPacked);
            geom.geometry.triangles.maxVertex    = pm.vertexCount - 1u;
            geom.geometry.triangles.indexType    = VK_INDEX_TYPE_UINT32;
            geom.geometry.triangles.indexData.deviceAddress =
                rtGlobalIndexBuf_.deviceAddress + static_cast<VkDeviceSize>(pm.indexOffset) * sizeof(uint32_t);

            VkAccelerationStructureBuildGeometryInfoKHR bInfo{};
            bInfo.sType                     = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR;
            bInfo.type                      = VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR;
            bInfo.flags                     = VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_TRACE_BIT_KHR;
            bInfo.mode                      = VK_BUILD_ACCELERATION_STRUCTURE_MODE_BUILD_KHR;
            bInfo.dstAccelerationStructure  = rtBlasEntries_[i].handle;
            bInfo.geometryCount             = 1;
            bInfo.pGeometries               = &geom;
            bInfo.scratchData.deviceAddress = blasScratchBuf.deviceAddress;

            VkAccelerationStructureBuildRangeInfoKHR range{};
            range.primitiveCount = pm.primitiveCnt;
            const VkAccelerationStructureBuildRangeInfoKHR* pRange = &range;
            rt.cmdBuildAccelerationStructures(cmd, 1, &bInfo, &pRange);

            // Synchronize scratch buffer reuse between sequential BLAS builds
            cmdMemoryBarrier(cmd,
                             VK_PIPELINE_STAGE_2_ACCELERATION_STRUCTURE_BUILD_BIT_KHR,
                             VK_ACCESS_2_ACCELERATION_STRUCTURE_WRITE_BIT_KHR | VK_ACCESS_2_ACCELERATION_STRUCTURE_READ_BIT_KHR,
                             VK_PIPELINE_STAGE_2_ACCELERATION_STRUCTURE_BUILD_BIT_KHR,
                             VK_ACCESS_2_ACCELERATION_STRUCTURE_WRITE_BIT_KHR | VK_ACCESS_2_ACCELERATION_STRUCTURE_READ_BIT_KHR);
        }
        ctx_->endSingleTimeCommands(cmd);
    }
    ctx_->destroyBuffer(blasScratchBuf);

    for (auto& blas : rtBlasEntries_) {
        VkAccelerationStructureDeviceAddressInfoKHR ai{};
        ai.sType                 = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_DEVICE_ADDRESS_INFO_KHR;
        ai.accelerationStructure = blas.handle;
        blas.deviceAddress       = rt.getAccelerationStructureAddress(dev, &ai);
    }

    // 3. Allocate Per-Frame Dynamic TLAS, Instance Buffers, Descriptor Sets & GPU Timestamp Query Pools
    VkAccelerationStructureGeometryKHR tlasGeom{};
    tlasGeom.sType                          = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR;
    tlasGeom.geometryType                   = VK_GEOMETRY_TYPE_INSTANCES_KHR;
    tlasGeom.flags                          = VK_GEOMETRY_OPAQUE_BIT_KHR;
    tlasGeom.geometry.instances.sType       = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_INSTANCES_DATA_KHR;
    tlasGeom.geometry.instances.arrayOfPointers = VK_FALSE;

    VkAccelerationStructureBuildGeometryInfoKHR tlasBuildQuery{};
    tlasBuildQuery.sType         = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR;
    tlasBuildQuery.type          = VK_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL_KHR;
    tlasBuildQuery.flags         = VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_TRACE_BIT_KHR;
    tlasBuildQuery.mode          = VK_BUILD_ACCELERATION_STRUCTURE_MODE_BUILD_KHR;
    tlasBuildQuery.geometryCount = 1;
    tlasBuildQuery.pGeometries   = &tlasGeom;

    const uint32_t maxInstCount = kMaxTlasInstances;
    VkAccelerationStructureBuildSizesInfoKHR tlasSizes{};
    tlasSizes.sType = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_SIZES_INFO_KHR;
    rt.getAccelerationStructureBuildSizes(
        dev, VK_ACCELERATION_STRUCTURE_BUILD_TYPE_DEVICE_KHR, &tlasBuildQuery, &maxInstCount, &tlasSizes);

    const VkMemoryPropertyFlags hostCoh = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    for (uint32_t f = 0; f < kMaxFramesInFlight; ++f) {
        FrameResources& fr = frames_[f];
        if (!ctx_->createBuffer(std::max<VkDeviceSize>(4096, tlasSizes.accelerationStructureSize),
                                VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_STORAGE_BIT_KHR | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT,
                                VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, fr.tlasStorageBuf) ||
            !ctx_->createBuffer(std::max<VkDeviceSize>(4096, tlasSizes.buildScratchSize),
                                VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT,
                                VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, fr.tlasScratchBuf, false,
                                ctx_->asScratchAlignment()) ||
            !ctx_->createBuffer(static_cast<VkDeviceSize>(kMaxTlasInstances) * sizeof(VkAccelerationStructureInstanceKHR),
                                VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_BIT_KHR | VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT,
                                hostCoh, fr.tlasInstanceBuf, true, 16u) ||
            !ctx_->createBuffer(static_cast<VkDeviceSize>(kMaxTlasInstances) * sizeof(RtInstanceMeta),
                                VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
                                hostCoh, fr.rtInstanceMetaBuf, true))
        {
            return failRt("Failed allocating per-frame TLAS or instance buffers");
        }

        VkAccelerationStructureCreateInfoKHR tci{};
        tci.sType  = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_CREATE_INFO_KHR;
        tci.buffer = fr.tlasStorageBuf.buffer;
        tci.offset = 0;
        tci.size   = fr.tlasStorageBuf.size;
        tci.type   = VK_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL_KHR;
        if (rt.createAccelerationStructure(dev, &tci, nullptr, &fr.tlas) != VK_SUCCESS) {
            return failRt("vkCreateAccelerationStructureKHR failed for per-frame TLAS");
        }

        VkDescriptorSetAllocateInfo ai{};
        ai.sType              = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
        ai.descriptorPool     = descPool_;
        ai.descriptorSetCount = 1;
        ai.pSetLayouts        = &rtTraceSetLayout_;
        if (vkAllocateDescriptorSets(dev, &ai, &fr.rtTraceSet) != VK_SUCCESS) {
            return failRt("Failed allocating RT trace descriptor set");
        }

        if (ctx_->supportsTimestamps()) {
            VkQueryPoolCreateInfo qpi{};
            qpi.sType      = VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO;
            qpi.queryType  = VK_QUERY_TYPE_TIMESTAMP;
            qpi.queryCount = 4;
            if (vkCreateQueryPool(dev, &qpi, nullptr, &fr.timestampPool) != VK_SUCCESS) {
                fr.timestampPool = VK_NULL_HANDLE;
            }
        }
        fr.timestampsArmed = false;
    }

    for (int p = 0; p < 2; ++p) {
        VkDescriptorSetAllocateInfo ai{};
        ai.sType              = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
        ai.descriptorPool     = descPool_;
        ai.descriptorSetCount = 1;
        ai.pSetLayouts        = &rtReconstructSetLayout_;
        if (vkAllocateDescriptorSets(dev, &ai, &rtReconstructSets_[p]) != VK_SUCCESS) {
            return failRt("Failed allocating RT reconstruct descriptor sets");
        }
    }

    // Build an initial valid 1-instance TLAS in both frame slots so descriptors are valid before frame 0
    if (rtStartArchBlasIdx_ >= 0) {
        VkCommandBuffer cmd = ctx_->beginSingleTimeCommands();
        for (uint32_t f = 0; f < kMaxFramesInFlight; ++f) {
            FrameResources& fr = frames_[f];
            auto* instPtr = static_cast<VkAccelerationStructureInstanceKHR*>(fr.tlasInstanceBuf.mappedPtr);
            auto* metaPtr = static_cast<RtInstanceMeta*>(fr.rtInstanceMetaBuf.mappedPtr);
            const BlasEntry& b = rtBlasEntries_[static_cast<size_t>(rtStartArchBlasIdx_)];

            VkAccelerationStructureInstanceKHR inst{};
            inst.transform                      = toVkTransformMatrix(Mat4::identity());
            inst.instanceCustomIndex            = 0;
            inst.mask                           = 0xFF;
            inst.instanceShaderBindingTableRecordOffset = 0;
            inst.flags                          = VK_GEOMETRY_INSTANCE_TRIANGLE_FACING_CULL_DISABLE_BIT_KHR |
                                                  VK_GEOMETRY_INSTANCE_FORCE_OPAQUE_BIT_KHR;
            inst.accelerationStructureReference = b.deviceAddress;
            instPtr[0] = inst;
            metaPtr[0] = {b.vertexOffset, b.indexOffset, 0u, 0x00FFFFFFu};

            VkAccelerationStructureGeometryKHR g{};
            g.sType                                 = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR;
            g.geometryType                          = VK_GEOMETRY_TYPE_INSTANCES_KHR;
            g.flags                                 = VK_GEOMETRY_OPAQUE_BIT_KHR;
            g.geometry.instances.sType              = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_INSTANCES_DATA_KHR;
            g.geometry.instances.arrayOfPointers    = VK_FALSE;
            g.geometry.instances.data.deviceAddress = fr.tlasInstanceBuf.deviceAddress;

            VkAccelerationStructureBuildGeometryInfoKHR bi{};
            bi.sType                     = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR;
            bi.type                      = VK_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL_KHR;
            bi.flags                     = VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_TRACE_BIT_KHR;
            bi.mode                      = VK_BUILD_ACCELERATION_STRUCTURE_MODE_BUILD_KHR;
            bi.dstAccelerationStructure  = fr.tlas;
            bi.geometryCount             = 1;
            bi.pGeometries               = &g;
            bi.scratchData.deviceAddress = fr.tlasScratchBuf.deviceAddress;

            VkAccelerationStructureBuildRangeInfoKHR range{};
            range.primitiveCount = 1;
            const VkAccelerationStructureBuildRangeInfoKHR* pRange = &range;
            rt.cmdBuildAccelerationStructures(cmd, 1, &bi, &pRange);
        }
        ctx_->endSingleTimeCommands(cmd);
    }

    rtSubsystemReady_ = true;
    updateRtDescriptors();
    return true;
}

void VulkanRenderer::destroyRayTracingSubsystem() {
    if (!ctx_ || !ctx_->device()) return;
    VkDevice dev = ctx_->device();
    const RtDispatchTable& rt = ctx_->rtProcs();

    if (rtTraceCompPipe_)       { vkDestroyPipeline(dev, rtTraceCompPipe_, nullptr);       rtTraceCompPipe_ = VK_NULL_HANDLE; }
    if (rtReconstructCompPipe_) { vkDestroyPipeline(dev, rtReconstructCompPipe_, nullptr); rtReconstructCompPipe_ = VK_NULL_HANDLE; }
    if (rtTracePipeLayout_)       { vkDestroyPipelineLayout(dev, rtTracePipeLayout_, nullptr);       rtTracePipeLayout_ = VK_NULL_HANDLE; }
    if (rtReconstructPipeLayout_) { vkDestroyPipelineLayout(dev, rtReconstructPipeLayout_, nullptr); rtReconstructPipeLayout_ = VK_NULL_HANDLE; }
    if (rtTraceSetLayout_)        { vkDestroyDescriptorSetLayout(dev, rtTraceSetLayout_, nullptr);        rtTraceSetLayout_ = VK_NULL_HANDLE; }
    if (rtReconstructSetLayout_)  { vkDestroyDescriptorSetLayout(dev, rtReconstructSetLayout_, nullptr);  rtReconstructSetLayout_ = VK_NULL_HANDLE; }

    for (uint32_t f = 0; f < kMaxFramesInFlight; ++f) {
        FrameResources& fr = frames_[f];
        if (fr.tlas && rt.destroyAccelerationStructure) {
            rt.destroyAccelerationStructure(dev, fr.tlas, nullptr);
            fr.tlas = VK_NULL_HANDLE;
        }
        ctx_->destroyBuffer(fr.tlasStorageBuf);
        ctx_->destroyBuffer(fr.tlasScratchBuf);
        ctx_->destroyBuffer(fr.tlasInstanceBuf);
        ctx_->destroyBuffer(fr.rtInstanceMetaBuf);
        fr.rtTraceSet = VK_NULL_HANDLE;
        if (fr.timestampPool) {
            vkDestroyQueryPool(dev, fr.timestampPool, nullptr);
            fr.timestampPool = VK_NULL_HANDLE;
        }
        fr.timestampsArmed = false;
    }

    for (auto& b : rtBlasEntries_) {
        if (b.handle && rt.destroyAccelerationStructure) {
            rt.destroyAccelerationStructure(dev, b.handle, nullptr);
            b.handle = VK_NULL_HANDLE;
        }
    }
    rtBlasEntries_.clear();
    ctx_->destroyBuffer(rtBlasPoolBuf_);
    ctx_->destroyBuffer(rtGlobalVertexBuf_);
    ctx_->destroyBuffer(rtGlobalIndexBuf_);
    destroyRtResolutionTargets();
    rtSubsystemReady_ = false;
}

VkShaderModule VulkanRenderer::loadShaderModule(const std::wstring& spvPath) const {
    std::ifstream file(spvPath, std::ios::ate | std::ios::binary);
    if (!file.is_open()) return VK_NULL_HANDLE;
    size_t fileSize = static_cast<size_t>(file.tellg());
    if (fileSize == 0 || (fileSize % 4) != 0) return VK_NULL_HANDLE;

    std::vector<uint32_t> code(fileSize / 4);
    file.seekg(0);
    file.read(reinterpret_cast<char*>(code.data()), static_cast<std::streamsize>(fileSize));

    VkShaderModuleCreateInfo info{};
    info.sType    = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
    info.codeSize = fileSize;
    info.pCode    = code.data();

    VkShaderModule mod = VK_NULL_HANDLE;
    if (vkCreateShaderModule(ctx_->device(), &info, nullptr, &mod) != VK_SUCCESS) {
        return VK_NULL_HANDLE;
    }
    return mod;
}

void VulkanRenderer::destroyPipelines() {
    if (!ctx_) return;
    VkDevice dev = ctx_->device();
    auto killPipe = [&](VkPipeline& p) { if (p) { vkDestroyPipeline(dev, p, nullptr); p = VK_NULL_HANDLE; } };
    auto killLayout = [&](VkPipelineLayout& l) { if (l) { vkDestroyPipelineLayout(dev, l, nullptr); l = VK_NULL_HANDLE; } };

    killPipe(shadowPipe_);        killPipe(shadowInstPipe_);
    killPipe(sceneMainPipe_);     killPipe(sceneMainInstPipe_);
    killPipe(sceneReflPipe_);     killPipe(sceneReflInstPipe_);
    killPipe(glassMainPipe_);     killPipe(seaMainPipe_);
    killPipe(seaReflPipe_);       killPipe(skyMainPipe_);
    killPipe(skyReflPipe_);       killPipe(decalMainPipe_);
    killPipe(particleMainPipe_);  killPipe(prefilterCompPipe_);
    killPipe(exposureCompPipe_);  killPipe(bloomCompPipe_);
    killPipe(postPipe_);          killPipe(uiPipe_);

    killLayout(scenePipeLayout_);     killLayout(prefilterPipeLayout_);
    killLayout(exposurePipeLayout_);  killLayout(bloomPipeLayout_);
    killLayout(postPipeLayout_);      killLayout(uiPipeLayout_);
}

bool VulkanRenderer::createPipelines(const std::wstring& shaderDir) {
    destroyPipelines();
    VkDevice dev = ctx_->device();

    auto makeLayout = [&](VkDescriptorSetLayout setLayout, uint32_t pushSize, VkShaderStageFlags pushStages, VkPipelineLayout& outLayout) {
        VkPushConstantRange pcr{pushStages, 0, pushSize};
        VkPipelineLayoutCreateInfo li{};
        li.sType                  = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
        li.setLayoutCount         = 1;
        li.pSetLayouts            = &setLayout;
        li.pushConstantRangeCount = (pushSize > 0) ? 1u : 0u;
        li.pPushConstantRanges    = (pushSize > 0) ? &pcr : nullptr;
        return vkCreatePipelineLayout(dev, &li, nullptr, &outLayout) == VK_SUCCESS;
    };

    if (!makeLayout(globalSetLayout_,    sizeof(ScenePushConstants),     VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, scenePipeLayout_)) return false;
    if (!makeLayout(prefilterSetLayout_, sizeof(PrefilterPushConstants), VK_SHADER_STAGE_COMPUTE_BIT, prefilterPipeLayout_)) return false;
    if (!makeLayout(exposureSetLayout_,  sizeof(ExposurePushConstants),  VK_SHADER_STAGE_COMPUTE_BIT, exposurePipeLayout_)) return false;
    if (!makeLayout(bloomSetLayout_,     sizeof(BloomPushConstants),     VK_SHADER_STAGE_COMPUTE_BIT, bloomPipeLayout_)) return false;
    if (!makeLayout(postSetLayout_,      sizeof(PostPushConstants),      VK_SHADER_STAGE_FRAGMENT_BIT, postPipeLayout_)) return false;
    if (!makeLayout(uiSetLayout_,        sizeof(UiPushConstants),        VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, uiPipeLayout_)) return false;

    // Load strictly raster SPIR-V modules here (RT shaders are NEVER loaded here so --rt off works without rt_*.spv!)
    VkShaderModule shShadowV     = loadShaderModule(shaderDir + L"\\shadow.vert.spv");
    VkShaderModule shShadowInstV = loadShaderModule(shaderDir + L"\\shadow_inst.vert.spv");
    VkShaderModule shSceneV      = loadShaderModule(shaderDir + L"\\scene.vert.spv");
    VkShaderModule shSceneInstV  = loadShaderModule(shaderDir + L"\\scene_inst.vert.spv");
    VkShaderModule shSceneF      = loadShaderModule(shaderDir + L"\\scene.frag.spv");
    VkShaderModule shSceneReflF  = loadShaderModule(shaderDir + L"\\scene_refl.frag.spv");
    VkShaderModule shSkyV        = loadShaderModule(shaderDir + L"\\sky.vert.spv");
    VkShaderModule shSkyF        = loadShaderModule(shaderDir + L"\\sky.frag.spv");
    VkShaderModule shSkyReflF    = loadShaderModule(shaderDir + L"\\sky_refl.frag.spv");
    VkShaderModule shSeaV        = loadShaderModule(shaderDir + L"\\sea.vert.spv");
    VkShaderModule shSeaF        = loadShaderModule(shaderDir + L"\\sea.frag.spv");
    VkShaderModule shSeaReflF    = loadShaderModule(shaderDir + L"\\sea_refl.frag.spv");
    VkShaderModule shDecalV      = loadShaderModule(shaderDir + L"\\decal.vert.spv");
    VkShaderModule shDecalF      = loadShaderModule(shaderDir + L"\\decal.frag.spv");
    VkShaderModule shPartV       = loadShaderModule(shaderDir + L"\\particle.vert.spv");
    VkShaderModule shPartF       = loadShaderModule(shaderDir + L"\\particle.frag.spv");
    VkShaderModule shPrefC       = loadShaderModule(shaderDir + L"\\cubemap_prefilter.comp.spv");
    VkShaderModule shExpC        = loadShaderModule(shaderDir + L"\\auto_exposure_flare.comp.spv");
    VkShaderModule shBloomC      = loadShaderModule(shaderDir + L"\\bloom.comp.spv");
    VkShaderModule shPostV       = loadShaderModule(shaderDir + L"\\postprocess.vert.spv");
    VkShaderModule shPostF       = loadShaderModule(shaderDir + L"\\postprocess.frag.spv");
    VkShaderModule shUiV         = loadShaderModule(shaderDir + L"\\ui.vert.spv");
    VkShaderModule shUiF         = loadShaderModule(shaderDir + L"\\ui.frag.spv");

    const VkShaderModule allMods[] = {
        shShadowV, shShadowInstV, shSceneV, shSceneInstV, shSceneF, shSceneReflF,
        shSkyV, shSkyF, shSkyReflF, shSeaV, shSeaF, shSeaReflF, shDecalV, shDecalF,
        shPartV, shPartF, shPrefC, shExpC, shBloomC, shPostV, shPostF, shUiV, shUiF
    };
    bool allLoaded = true;
    for (VkShaderModule m : allMods) {
        if (m == VK_NULL_HANDLE) allLoaded = false;
    }

    auto cleanupMods = [&]() {
        for (VkShaderModule m : allMods) {
            if (m) vkDestroyShaderModule(dev, m, nullptr);
        }
    };
    if (!allLoaded) {
        cleanupMods();
        return false;
    }

    auto makeCompPipe = [&](VkShaderModule cs, VkPipelineLayout layout, VkPipeline& outPipe) {
        VkComputePipelineCreateInfo ci{};
        ci.sType        = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
        ci.stage.sType  = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        ci.stage.stage  = VK_SHADER_STAGE_COMPUTE_BIT;
        ci.stage.module = cs;
        ci.stage.pName  = "main";
        ci.layout       = layout;
        return vkCreateComputePipelines(dev, VK_NULL_HANDLE, 1, &ci, nullptr, &outPipe) == VK_SUCCESS;
    };
    if (!makeCompPipe(shPrefC,  prefilterPipeLayout_, prefilterCompPipe_) ||
        !makeCompPipe(shExpC,   exposurePipeLayout_,  exposureCompPipe_)  ||
        !makeCompPipe(shBloomC, bloomPipeLayout_,     bloomCompPipe_))
    {
        cleanupMods();
        return false;
    }

    VkVertexInputBindingDescription sceneBind[2] = {
        {0, sizeof(SceneVertex),  VK_VERTEX_INPUT_RATE_VERTEX},
        {1, sizeof(InstanceData), VK_VERTEX_INPUT_RATE_INSTANCE}
    };
    VkVertexInputAttributeDescription sceneAttrs[11] = {
        {0,  0, VK_FORMAT_R32G32B32_SFLOAT,    offsetof(SceneVertex, pos)},
        {1,  0, VK_FORMAT_R32G32B32_SFLOAT,    offsetof(SceneVertex, normal)},
        {2,  0, VK_FORMAT_R32G32B32A32_SFLOAT, offsetof(SceneVertex, tangent)},
        {3,  0, VK_FORMAT_R32G32_SFLOAT,       offsetof(SceneVertex, uv)},
        {4,  0, VK_FORMAT_R32G32B32A32_SFLOAT, offsetof(SceneVertex, color)},
        {5,  0, VK_FORMAT_R32_UINT,            offsetof(SceneVertex, materialId)},
        {6,  1, VK_FORMAT_R32G32B32A32_SFLOAT, 0},
        {7,  1, VK_FORMAT_R32G32B32A32_SFLOAT, 16},
        {8,  1, VK_FORMAT_R32G32B32A32_SFLOAT, 32},
        {9,  1, VK_FORMAT_R32G32B32A32_SFLOAT, 48},
        {10, 1, VK_FORMAT_R32G32B32A32_SFLOAT, offsetof(InstanceData, colorTint)}
    };

    struct PipeConfig {
        VkShaderModule        vs               = VK_NULL_HANDLE;
        VkShaderModule        fs               = VK_NULL_HANDLE;
        VkPipelineLayout      layout           = VK_NULL_HANDLE;
        const VkVertexInputBindingDescription*   binds = nullptr;
        uint32_t              bindCount        = 0;
        const VkVertexInputAttributeDescription* attrs = nullptr;
        uint32_t              attrCount        = 0;
        VkFormat              colorFormat      = VK_FORMAT_R16G16B16A16_SFLOAT;
        uint32_t              colorAttachCount = 1; // 0 = shadow, 1 = refl/post/ui, 2 = main HDR + guide
        VkFormat              depthFormat      = VK_FORMAT_D32_SFLOAT;
        VkSampleCountFlagBits samples          = VK_SAMPLE_COUNT_1_BIT;
        VkCullModeFlags       cullMode         = VK_CULL_MODE_BACK_BIT;
        VkFrontFace           frontFace        = VK_FRONT_FACE_COUNTER_CLOCKWISE;
        bool                  depthTest        = true;
        bool                  depthWrite       = true;
        bool                  alphaBlend0      = false;
        bool                  writeSecondColor = true; // false on decals & particles so underlying guide stays intact
        bool                  depthBias        = false;
    };

    auto makeGfxPipe = [&](const PipeConfig& cfg, VkPipeline& outPipe) -> bool {
        VkPipelineShaderStageCreateInfo stages[2]{};
        uint32_t stageCount = 1;
        stages[0].sType  = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        stages[0].stage  = VK_SHADER_STAGE_VERTEX_BIT;
        stages[0].module = cfg.vs;
        stages[0].pName  = "main";
        if (cfg.fs != VK_NULL_HANDLE) {
            stages[1].sType  = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
            stages[1].stage  = VK_SHADER_STAGE_FRAGMENT_BIT;
            stages[1].module = cfg.fs;
            stages[1].pName  = "main";
            stageCount = 2;
        }

        VkPipelineVertexInputStateCreateInfo vi{};
        vi.sType                           = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
        vi.vertexBindingDescriptionCount   = cfg.bindCount;
        vi.pVertexBindingDescriptions      = cfg.binds;
        vi.vertexAttributeDescriptionCount = cfg.attrCount;
        vi.pVertexAttributeDescriptions    = cfg.attrs;

        VkPipelineInputAssemblyStateCreateInfo ia{};
        ia.sType    = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
        ia.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;

        VkPipelineViewportStateCreateInfo vp{};
        vp.sType         = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
        vp.viewportCount = 1;
        vp.scissorCount  = 1;

        VkPipelineRasterizationStateCreateInfo rs{};
        rs.sType           = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
        rs.polygonMode     = VK_POLYGON_MODE_FILL;
        rs.cullMode        = cfg.cullMode;
        rs.frontFace       = cfg.frontFace;
        rs.lineWidth       = 1.0f;
        rs.depthBiasEnable = cfg.depthBias ? VK_TRUE : VK_FALSE;

        VkPipelineMultisampleStateCreateInfo ms{};
        ms.sType                = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
        ms.rasterizationSamples = cfg.samples;

        VkPipelineDepthStencilStateCreateInfo ds{};
        ds.sType            = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
        ds.depthTestEnable  = cfg.depthTest ? VK_TRUE : VK_FALSE;
        ds.depthWriteEnable = cfg.depthWrite ? VK_TRUE : VK_FALSE;
        ds.depthCompareOp   = VK_COMPARE_OP_LESS_OR_EQUAL;

        VkPipelineColorBlendAttachmentState cbAtts[2]{};
        cbAtts[0].colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                                   VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
        if (cfg.alphaBlend0) {
            cbAtts[0].blendEnable         = VK_TRUE;
            cbAtts[0].srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
            cbAtts[0].dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
            cbAtts[0].colorBlendOp        = VK_BLEND_OP_ADD;
            cbAtts[0].srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
            cbAtts[0].dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
            cbAtts[0].alphaBlendOp        = VK_BLEND_OP_ADD;
        }
        cbAtts[1].blendEnable    = VK_FALSE;
        cbAtts[1].colorWriteMask = cfg.writeSecondColor
            ? (VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT | VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT)
            : 0u;

        VkPipelineColorBlendStateCreateInfo cb{};
        cb.sType           = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
        cb.attachmentCount = cfg.colorAttachCount;
        cb.pAttachments    = (cfg.colorAttachCount > 0) ? cbAtts : nullptr;

        VkDynamicState dynStates[3] = {
            VK_DYNAMIC_STATE_VIEWPORT,
            VK_DYNAMIC_STATE_SCISSOR,
            VK_DYNAMIC_STATE_DEPTH_BIAS
        };
        VkPipelineDynamicStateCreateInfo dyn{};
        dyn.sType             = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
        dyn.dynamicStateCount = cfg.depthBias ? 3u : 2u;
        dyn.pDynamicStates    = dynStates;

        VkFormat colorFormats[2] = {cfg.colorFormat, VK_FORMAT_R16G16B16A16_SFLOAT};
        VkPipelineRenderingCreateInfo renderInfo{};
        renderInfo.sType                   = VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO;
        renderInfo.colorAttachmentCount    = cfg.colorAttachCount;
        renderInfo.pColorAttachmentFormats = (cfg.colorAttachCount > 0) ? colorFormats : nullptr;
        renderInfo.depthAttachmentFormat   = cfg.depthFormat;

        VkGraphicsPipelineCreateInfo gp{};
        gp.sType               = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
        gp.pNext               = &renderInfo;
        gp.stageCount          = stageCount;
        gp.pStages             = stages;
        gp.pVertexInputState   = &vi;
        gp.pInputAssemblyState = &ia;
        gp.pViewportState      = &vp;
        gp.pRasterizationState = &rs;
        gp.pMultisampleState   = &ms;
        gp.pDepthStencilState  = &ds;
        gp.pColorBlendState    = &cb;
        gp.pDynamicState       = &dyn;
        gp.layout              = cfg.layout;

        return vkCreateGraphicsPipelines(dev, VK_NULL_HANDLE, 1, &gp, nullptr, &outPipe) == VK_SUCCESS;
    };

    const VkSampleCountFlagBits mainSamples = ctx_->msaaSamples();

    // Shadow Pipelines
    {
        VkVertexInputAttributeDescription shadowPosAttr = {0, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(SceneVertex, pos)};
        VkVertexInputAttributeDescription shadowInstAttrs[5] = {
            {0, 0, VK_FORMAT_R32G32B32_SFLOAT,    offsetof(SceneVertex, pos)},
            {6, 1, VK_FORMAT_R32G32B32A32_SFLOAT, 0},
            {7, 1, VK_FORMAT_R32G32B32A32_SFLOAT, 16},
            {8, 1, VK_FORMAT_R32G32B32A32_SFLOAT, 32},
            {9, 1, VK_FORMAT_R32G32B32A32_SFLOAT, 48}
        };

        PipeConfig c{};
        c.vs = shShadowV; c.fs = VK_NULL_HANDLE; c.layout = scenePipeLayout_;
        c.binds = sceneBind; c.bindCount = 1; c.attrs = &shadowPosAttr; c.attrCount = 1;
        c.colorAttachCount = 0; c.depthFormat = VK_FORMAT_D32_SFLOAT;
        c.cullMode = VK_CULL_MODE_NONE;
        c.depthBias = true;
        if (!makeGfxPipe(c, shadowPipe_)) { cleanupMods(); return false; }

        c.vs = shShadowInstV;
        c.bindCount = 2; c.attrs = shadowInstAttrs; c.attrCount = 5;
        if (!makeGfxPipe(c, shadowInstPipe_)) { cleanupMods(); return false; }
    }

    // Scene Opaque PBR Pipelines (Main Pass 4: 2 color attachments; Refl Pass 2/3: 1 color attachment)
    {
        PipeConfig c{};
        c.vs = shSceneV; c.fs = shSceneF; c.layout = scenePipeLayout_;
        c.binds = sceneBind; c.bindCount = 1; c.attrs = sceneAttrs; c.attrCount = 6;
        c.colorAttachCount = 2;
        c.samples = mainSamples; c.cullMode = VK_CULL_MODE_NONE;
        c.frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE;
        if (!makeGfxPipe(c, sceneMainPipe_)) { cleanupMods(); return false; }

        c.vs = shSceneInstV;
        c.bindCount = 2; c.attrCount = 11;
        if (!makeGfxPipe(c, sceneMainInstPipe_)) { cleanupMods(); return false; }

        // Reflection passes (1x samples, 1 color attachment, single-output scene_refl.frag!)
        c.fs = shSceneReflF;
        c.colorAttachCount = 1;
        c.samples = VK_SAMPLE_COUNT_1_BIT;
        c.frontFace = VK_FRONT_FACE_CLOCKWISE;
        c.vs = shSceneV;
        c.bindCount = 1; c.attrCount = 6;
        if (!makeGfxPipe(c, sceneReflPipe_)) { cleanupMods(); return false; }

        c.vs = shSceneInstV;
        c.bindCount = 2; c.attrCount = 11;
        if (!makeGfxPipe(c, sceneReflInstPipe_)) { cleanupMods(); return false; }

        // Car Tinted Cabin Glass (Main MSAA, 2 attachments: alpha-blends HDR over cabin seats,
        // writes outer glass depth & reflection guide so RT ray origins sit on the window glass
        // and exterior smoke/spray particles never bleed through cabin windows!)
        c.fs = shSceneF;
        c.colorAttachCount = 2;
        c.samples = mainSamples;
        c.frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE;
        c.vs = shSceneV;
        c.bindCount = 1; c.attrCount = 6;
        c.alphaBlend0 = true;
        c.writeSecondColor = true;
        c.depthWrite = true;
        if (!makeGfxPipe(c, glassMainPipe_)) { cleanupMods(); return false; }
    }

    // Coastal Sea & Procedural Sky Dome Pipelines
    {
        VkVertexInputAttributeDescription seaAttrs[2] = {
            {0, 0, VK_FORMAT_R32G32B32_SFLOAT,    offsetof(SceneVertex, pos)},
            {4, 0, VK_FORMAT_R32G32B32A32_SFLOAT, offsetof(SceneVertex, color)}
        };
        PipeConfig c{};
        c.vs = shSeaV; c.fs = shSeaF; c.layout = scenePipeLayout_;
        c.binds = sceneBind; c.bindCount = 1; c.attrs = seaAttrs; c.attrCount = 2;
        c.colorAttachCount = 2;
        c.samples = mainSamples; c.cullMode = VK_CULL_MODE_NONE;
        if (!makeGfxPipe(c, seaMainPipe_)) { cleanupMods(); return false; }

        c.fs = shSeaReflF;
        c.colorAttachCount = 1;
        c.samples = VK_SAMPLE_COUNT_1_BIT;
        if (!makeGfxPipe(c, seaReflPipe_)) { cleanupMods(); return false; }

        PipeConfig sk{};
        sk.vs = shSkyV; sk.fs = shSkyF; sk.layout = scenePipeLayout_;
        sk.colorAttachCount = 2;
        sk.samples = mainSamples; sk.cullMode = VK_CULL_MODE_NONE;
        sk.depthTest = true; sk.depthWrite = false;
        if (!makeGfxPipe(sk, skyMainPipe_)) { cleanupMods(); return false; }

        sk.fs = shSkyReflF;
        sk.colorAttachCount = 1;
        sk.samples = VK_SAMPLE_COUNT_1_BIT;
        if (!makeGfxPipe(sk, skyReflPipe_)) { cleanupMods(); return false; }
    }

    // Projected Tire Skid & Drying Wet Trail Decal Pipeline
    {
        VkVertexInputBindingDescription dBind{0, sizeof(SkidDecalVertex), VK_VERTEX_INPUT_RATE_VERTEX};
        VkVertexInputAttributeDescription dAttrs[5] = {
            {0, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(SkidDecalVertex, pos)},
            {1, 0, VK_FORMAT_R32G32B32_SFLOAT, offsetof(SkidDecalVertex, normal)},
            {2, 0, VK_FORMAT_R32G32_SFLOAT,    offsetof(SkidDecalVertex, uv)},
            {3, 0, VK_FORMAT_R32_SFLOAT,       offsetof(SkidDecalVertex, alpha)},
            {4, 0, VK_FORMAT_R32_SFLOAT,       offsetof(SkidDecalVertex, shade)}
        };
        PipeConfig dc{};
        dc.vs = shDecalV; dc.fs = shDecalF; dc.layout = scenePipeLayout_;
        dc.binds = &dBind; dc.bindCount = 1; dc.attrs = dAttrs; dc.attrCount = 5;
        dc.colorAttachCount = 2;
        dc.samples = mainSamples; dc.cullMode = VK_CULL_MODE_NONE;
        dc.depthTest = true; dc.depthWrite = false;
        dc.alphaBlend0 = true; dc.writeSecondColor = false; dc.depthBias = true;
        if (!makeGfxPipe(dc, decalMainPipe_)) { cleanupMods(); return false; }
    }

    // Depth-Tested Instanced Particle Pipeline (Smoke, Dust, 3-Layer Water Spray, Wake Rings, Sparks)
    {
        VkVertexInputBindingDescription pBind{0, sizeof(ParticleInstanceGPU), VK_VERTEX_INPUT_RATE_INSTANCE};
        VkVertexInputAttributeDescription pAttrs[8] = {
            {0, 0, VK_FORMAT_R32G32B32_SFLOAT,    offsetof(ParticleInstanceGPU, pos)},
            {1, 0, VK_FORMAT_R32_SFLOAT,          offsetof(ParticleInstanceGPU, size)},
            {2, 0, VK_FORMAT_R32G32B32_SFLOAT,    offsetof(ParticleInstanceGPU, vel)},
            {3, 0, VK_FORMAT_R32_SFLOAT,          offsetof(ParticleInstanceGPU, alpha)},
            {4, 0, VK_FORMAT_R32G32B32A32_SFLOAT, offsetof(ParticleInstanceGPU, color)},
            {5, 0, VK_FORMAT_R32_UINT,            offsetof(ParticleInstanceGPU, kind)},
            {6, 0, VK_FORMAT_R32_SFLOAT,          offsetof(ParticleInstanceGPU, rotation)},
            {7, 0, VK_FORMAT_R32_SFLOAT,          offsetof(ParticleInstanceGPU, stretch)}
        };
        PipeConfig pc{};
        pc.vs = shPartV; pc.fs = shPartF; pc.layout = scenePipeLayout_;
        pc.binds = &pBind; pc.bindCount = 1; pc.attrs = pAttrs; pc.attrCount = 8;
        pc.colorAttachCount = 2;
        pc.samples = mainSamples; pc.cullMode = VK_CULL_MODE_NONE;
        pc.depthTest = true; pc.depthWrite = false;
        pc.alphaBlend0 = true; pc.writeSecondColor = false;
        if (!makeGfxPipe(pc, particleMainPipe_)) { cleanupMods(); return false; }
    }

    // Final Swapchain Post-Process Composite & Crisp Post-Tonemap HUD UI Pipelines
    {
        PipeConfig pp{};
        pp.vs = shPostV; pp.fs = shPostF; pp.layout = postPipeLayout_;
        pp.colorFormat = ctx_->swapchainFormat();
        pp.colorAttachCount = 1;
        pp.depthFormat = VK_FORMAT_UNDEFINED;
        pp.samples = VK_SAMPLE_COUNT_1_BIT; pp.cullMode = VK_CULL_MODE_NONE;
        pp.depthTest = false; pp.depthWrite = false;
        if (!makeGfxPipe(pp, postPipe_)) { cleanupMods(); return false; }

        VkVertexInputBindingDescription uBind{0, sizeof(UiVertex), VK_VERTEX_INPUT_RATE_VERTEX};
        VkVertexInputAttributeDescription uAttrs[4] = {
            {0, 0, VK_FORMAT_R32G32_SFLOAT,       offsetof(UiVertex, posPx)},
            {1, 0, VK_FORMAT_R32G32_SFLOAT,       offsetof(UiVertex, uv)},
            {2, 0, VK_FORMAT_R32G32B32A32_SFLOAT, offsetof(UiVertex, color)},
            {3, 0, VK_FORMAT_R32_UINT,            offsetof(UiVertex, mode)}
        };
        PipeConfig ui{};
        ui.vs = shUiV; ui.fs = shUiF; ui.layout = uiPipeLayout_;
        ui.binds = &uBind; ui.bindCount = 1; ui.attrs = uAttrs; ui.attrCount = 4;
        ui.colorFormat = ctx_->swapchainFormat();
        ui.colorAttachCount = 1;
        ui.depthFormat = VK_FORMAT_UNDEFINED;
        ui.samples = VK_SAMPLE_COUNT_1_BIT; ui.cullMode = VK_CULL_MODE_NONE;
        ui.depthTest = false; ui.depthWrite = false; ui.alphaBlend0 = true;
        if (!makeGfxPipe(ui, uiPipe_)) { cleanupMods(); return false; }
    }

    cleanupMods();
    return true;
}

bool VulkanRenderer::initialize(
    VulkanContext* ctx, const std::wstring& exeDir,
    const Track& track,
    const std::array<CarModelMeshes, static_cast<size_t>(CarArchetype::Count)>& carMeshes,
    RtMode initialRtMode)
{
    ctx_       = ctx;
    shaderDir_ = exeDir + L"\\shaders";
    settings_.requestedRtMode = initialRtMode;

    uint32_t align = ctx_->minUniformBufferAlignment();
    uint32_t rawSize = static_cast<uint32_t>(sizeof(GlobalFrameUBOData));
    uboAlignedStride_ = ((rawSize + align - 1u) / align) * align;

    if (!createSamplers()) return false;
    if (!uploadFontTexture()) return false;

    GeneratedTextureSet texSet = ProceduralTextures::generateAll(font_, 20261221u);
    if (!uploadProceduralTexture(texSet.asphaltAlbedo,      materialTextures_[0]) ||
        !uploadProceduralTexture(texSet.asphaltNormRough,   materialTextures_[1]) ||
        !uploadProceduralTexture(texSet.rockAlbedo,         materialTextures_[2]) ||
        !uploadProceduralTexture(texSet.rockNormRough,      materialTextures_[3]) ||
        !uploadProceduralTexture(texSet.grassGravelAlbedo,  materialTextures_[4]) ||
        !uploadProceduralTexture(texSet.grassNormRough,     materialTextures_[5]) ||
        !uploadProceduralTexture(texSet.licensePlateAlbedo, materialTextures_[6]) ||
        !uploadProceduralTexture(texSet.skidDecalMask,      materialTextures_[7]))
    {
        return false;
    }

    // Upload static Track, Terrain, Sea, Foliage Prototypes & All 4 Distinct Car Archetypes
    trackSectionsGpu_.resize(track.sections().size());
    for (size_t i = 0; i < track.sections().size(); ++i) {
        trackSectionsGpu_[i].bounds = track.sections()[i].bounds;
        if (!uploadStaticMesh(track.sections()[i].lod0, trackSectionsGpu_[i].lod0)) return false;
        if (!uploadStaticMesh(track.sections()[i].lod1, trackSectionsGpu_[i].lod1)) return false;
    }

    terrainChunksGpu_.resize(track.terrainChunks().size());
    for (size_t i = 0; i < track.terrainChunks().size(); ++i) {
        terrainChunksGpu_[i].bounds = track.terrainChunks()[i].bounds;
        if (!uploadStaticMesh(track.terrainChunks()[i].lod0, terrainChunksGpu_[i].lod0)) return false;
        if (!uploadStaticMesh(track.terrainChunks()[i].lod1, terrainChunksGpu_[i].lod1)) return false;
    }

    if (!uploadStaticMesh(track.startArchAndPropsMesh(), startArchGpu_)) return false;
    if (!uploadStaticMesh(track.seaMesh(),               seaGpu_))       return false;

    uint32_t totalFlora = 0;
    for (size_t f = 0; f < static_cast<size_t>(FoliageType::Count); ++f) {
        auto ft = static_cast<FoliageType>(f);
        if (!uploadStaticMesh(track.foliagePrototypeLod0(ft), foliagePrototypesGpu_[f].lod0)) return false;
        if (!uploadStaticMesh(track.foliagePrototypeLod1(ft), foliagePrototypesGpu_[f].lod1)) return false;
        totalFlora += static_cast<uint32_t>(track.foliageInstances(ft).size());
    }
    maxFoliageInstances_ = std::max(1024u, totalFlora + 256u);

    for (size_t c = 0; c < static_cast<size_t>(CarArchetype::Count); ++c) {
        carModelsGpu_[c].steeringPivot = carMeshes[c].steeringWheelPivot;
        carModelsGpu_[c].steeringAxis  = carMeshes[c].steeringWheelAxis;
        if (!uploadStaticMesh(carMeshes[c].bodyOpaque,    carModelsGpu_[c].bodyOpaque)    ||
            !uploadStaticMesh(carMeshes[c].steeringWheel, carModelsGpu_[c].steeringWheel) ||
            !uploadStaticMesh(carMeshes[c].bodyGlass,     carModelsGpu_[c].bodyGlass)     ||
            !uploadStaticMesh(carMeshes[c].wheelRotating, carModelsGpu_[c].wheelRotating) ||
            !uploadStaticMesh(carMeshes[c].brakeCaliper,  carModelsGpu_[c].brakeCaliper))
        {
            return false;
        }
    }

    {
        std::vector<uint32_t> skidIndices(EffectsSystem::kMaxDecalQuads * 6);
        for (uint32_t q = 0; q < EffectsSystem::kMaxDecalQuads; ++q) {
            uint32_t v = q * 4;
            skidIndices[q * 6 + 0] = v + 0;
            skidIndices[q * 6 + 1] = v + 1;
            skidIndices[q * 6 + 2] = v + 2;
            skidIndices[q * 6 + 3] = v + 0;
            skidIndices[q * 6 + 4] = v + 2;
            skidIndices[q * 6 + 5] = v + 3;
        }
        if (!ctx_->uploadToDeviceBuffer(skidIndices.data(), skidIndices.size() * sizeof(uint32_t),
                                        VK_BUFFER_USAGE_INDEX_BUFFER_BIT, skidStaticIbo_))
            return false;
    }

    {
        minimapNormPts_.clear();
        Vec2 bMin( 1e30f,  1e30f);
        Vec2 bMax(-1e30f, -1e30f);
        for (const auto& s : track.samples()) {
            bMin.x = std::min(bMin.x, s.center.x);
            bMin.y = std::min(bMin.y, s.center.z);
            bMax.x = std::max(bMax.x, s.center.x);
            bMax.y = std::max(bMax.y, s.center.z);
        }
        float span = std::max(bMax.x - bMin.x, bMax.y - bMin.y);
        span = std::max(span, 1.0f);
        Vec2 center2D = (bMin + bMax) * 0.5f;
        minimapWorldMin_   = center2D - Vec2(span * 0.5f, span * 0.5f);
        minimapWorldScale_ = Vec2(1.0f / span, 1.0f / span);

        const int step = std::max(1, static_cast<int>(track.samples().size()) / 140);
        for (size_t i = 0; i < track.samples().size(); i += static_cast<size_t>(step)) {
            const Vec3& c = track.samples()[i].center;
            minimapNormPts_.push_back({
                (c.x - minimapWorldMin_.x) * minimapWorldScale_.x,
                (c.z - minimapWorldMin_.y) * minimapWorldScale_.y
            });
        }
    }

    float initState[4] = {1.0f, 0.0f, 0.5f, 0.0f};
    if (!ctx_->uploadToDeviceBuffer(initState, sizeof(initState),
                                    VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, exposureFlareStateBuf_))
    {
        return false;
    }

    const VkMemoryPropertyFlags hostCoh = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    for (uint32_t f = 0; f < kMaxFramesInFlight; ++f) {
        FrameResources& fr = frames_[f];

        VkCommandBufferAllocateInfo cbAi{};
        cbAi.sType              = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
        cbAi.commandPool        = ctx_->commandPool();
        cbAi.level              = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
        cbAi.commandBufferCount = 1;
        if (vkAllocateCommandBuffers(ctx_->device(), &cbAi, &fr.cmd) != VK_SUCCESS) return false;

        VkSemaphoreCreateInfo semInfo{VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO, nullptr, 0};
        if (vkCreateSemaphore(ctx_->device(), &semInfo, nullptr, &fr.imageAvailableSem) != VK_SUCCESS) return false;

        VkFenceCreateInfo fenceInfo{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO, nullptr, VK_FENCE_CREATE_SIGNALED_BIT};
        if (vkCreateFence(ctx_->device(), &fenceInfo, nullptr, &fr.inFlightFence) != VK_SUCCESS) return false;

        if (!ctx_->createBuffer(static_cast<VkDeviceSize>(uboAlignedStride_) * 9u,
                                VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT, hostCoh, fr.uboRing, true) ||
            !ctx_->createBuffer(static_cast<VkDeviceSize>(maxFoliageInstances_) * sizeof(InstanceData),
                                VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, hostCoh, fr.foliageInstanceBuf, true) ||
            !ctx_->createBuffer(static_cast<VkDeviceSize>(EffectsSystem::kMaxDecalVerts) * sizeof(SkidDecalVertex),
                                VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, hostCoh, fr.skidVertexBuf, true) ||
            !ctx_->createBuffer(static_cast<VkDeviceSize>(EffectsSystem::kMaxParticles) * sizeof(ParticleInstanceGPU),
                                VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, hostCoh, fr.particleInstanceBuf, true) ||
            !ctx_->createBuffer(64000u * sizeof(UiVertex),
                                VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, hostCoh, fr.uiVertexBuf, true) ||
            !ctx_->createBuffer(128000u * sizeof(uint32_t),
                                VK_BUFFER_USAGE_INDEX_BUFFER_BIT, hostCoh, fr.uiIndexBuf, true))
        {
            return false;
        }
    }

    if (!createShadowResources()) return false;
    if (!createCubemapResources()) return false;
    if (!createResolutionDependentTargets()) return false;
    if (!createDescriptors()) return false;
    if (!createPipelines(shaderDir_)) return false;

    // Initialize optional KHR Hardware Ray Tracing ONLY when device RT was enabled (never in --rt off!)
    if (ctx_->rtDeviceReady()) {
        if (!initRayTracingSubsystem(track, carMeshes)) {
            std::string warn = "[VulkanRenderer] Hardware RT fallback to raster reflections: " + rtRuntimeFallbackReason_ + "\n";
            OutputDebugStringA(warn.c_str());
        }
    }

    // Show clear non-fatal English warning banner on startup if --rt on was requested on unsupported hardware
    if (initialRtMode == RtMode::On && !effectiveRtActive()) {
        startupFallbackBannerTimerS_ = 9.0f;
    }

    prevEffectiveRt_ = effectiveRtActive();
    return true;
}

void VulkanRenderer::shutdown() {
    if (!ctx_ || !ctx_->device()) return;
    VkDevice dev = ctx_->device();
    vkDeviceWaitIdle(dev);

    destroyRayTracingSubsystem();
    destroyPipelines();
    destroyResolutionDependentTargets();

    for (int i = 0; i < 3; ++i) {
        if (shadowLayerViews_[i]) { vkDestroyImageView(dev, shadowLayerViews_[i], nullptr); shadowLayerViews_[i] = VK_NULL_HANDLE; }
    }
    ctx_->destroyImage(shadowCascadesImg_);

    if (carEnvMip0CubeView_) {
        vkDestroyImageView(dev, carEnvMip0CubeView_, nullptr);
        carEnvMip0CubeView_ = VK_NULL_HANDLE;
    }
    for (int i = 0; i < 6; ++i) {
        if (carEnvFaceViews_[i]) { vkDestroyImageView(dev, carEnvFaceViews_[i], nullptr); carEnvFaceViews_[i] = VK_NULL_HANDLE; }
    }
    for (uint32_t m = 0; m < kCubemapMipLevels; ++m) {
        if (carEnvMipArrayViews_[m]) { vkDestroyImageView(dev, carEnvMipArrayViews_[m], nullptr); carEnvMipArrayViews_[m] = VK_NULL_HANDLE; }
    }
    ctx_->destroyImage(carEnvCubeImg_);
    ctx_->destroyImage(carEnvDepthImg_);
    ctx_->destroyImage(dummyCubeImg_);

    ctx_->destroyBuffer(exposureFlareStateBuf_);
    ctx_->destroyBuffer(skidStaticIbo_);

    for (auto& s : trackSectionsGpu_) { destroyStaticMesh(s.lod0); destroyStaticMesh(s.lod1); }
    trackSectionsGpu_.clear();
    for (auto& c : terrainChunksGpu_) { destroyStaticMesh(c.lod0); destroyStaticMesh(c.lod1); }
    terrainChunksGpu_.clear();
    destroyStaticMesh(startArchGpu_);
    destroyStaticMesh(seaGpu_);
    for (auto& fp : foliagePrototypesGpu_) { destroyStaticMesh(fp.lod0); destroyStaticMesh(fp.lod1); }
    for (auto& cm : carModelsGpu_) {
        destroyStaticMesh(cm.bodyOpaque);
        destroyStaticMesh(cm.steeringWheel);
        destroyStaticMesh(cm.bodyGlass);
        destroyStaticMesh(cm.wheelRotating);
        destroyStaticMesh(cm.brakeCaliper);
    }

    ctx_->destroyImage(fontTexture_);
    for (auto& tex : materialTextures_) ctx_->destroyImage(tex);

    for (uint32_t f = 0; f < kMaxFramesInFlight; ++f) {
        FrameResources& fr = frames_[f];
        if (fr.imageAvailableSem) { vkDestroySemaphore(dev, fr.imageAvailableSem, nullptr); fr.imageAvailableSem = VK_NULL_HANDLE; }
        if (fr.inFlightFence)     { vkDestroyFence(dev, fr.inFlightFence, nullptr);         fr.inFlightFence = VK_NULL_HANDLE; }
        ctx_->destroyBuffer(fr.uboRing);
        ctx_->destroyBuffer(fr.foliageInstanceBuf);
        ctx_->destroyBuffer(fr.skidVertexBuf);
        ctx_->destroyBuffer(fr.particleInstanceBuf);
        ctx_->destroyBuffer(fr.uiVertexBuf);
        ctx_->destroyBuffer(fr.uiIndexBuf);
    }

    if (descPool_) { vkDestroyDescriptorPool(dev, descPool_, nullptr); descPool_ = VK_NULL_HANDLE; }
    auto killDsl = [&](VkDescriptorSetLayout& l) { if (l) { vkDestroyDescriptorSetLayout(dev, l, nullptr); l = VK_NULL_HANDLE; } };
    killDsl(globalSetLayout_);   killDsl(prefilterSetLayout_);
    killDsl(exposureSetLayout_); killDsl(bloomSetLayout_);
    killDsl(postSetLayout_);     killDsl(uiSetLayout_);

    auto killSamp = [&](VkSampler& s) { if (s) { vkDestroySampler(dev, s, nullptr); s = VK_NULL_HANDLE; } };
    killSamp(anisoRepeatSampler_); killSamp(linearClampSampler_);
    killSamp(shadowClampSampler_); killSamp(cubemapMipSampler_);

    ctx_ = nullptr;
}

bool VulkanRenderer::onResize(uint32_t width, uint32_t height, bool uncappedBenchmark) {
    if (!ctx_ || width == 0 || height == 0) return false;
    VkFormat oldFmt = ctx_->swapchainFormat();
    if (!ctx_->recreateSwapchain(width, height, uncappedBenchmark)) return false;
    if (!createResolutionDependentTargets()) return false;
    updateDynamicTargetDescriptors();
    if (ctx_->swapchainFormat() != oldFmt) {
        if (!createPipelines(shaderDir_)) return false;
    }
    rtResetHistory_ = true;
    return true;
}

void VulkanRenderer::cycleShadowQuality() {
    if (!ctx_) return;
    vkDeviceWaitIdle(ctx_->device());
    settings_.shadowMapSize = (settings_.shadowMapSize == 2048u) ? 1024u : 2048u;
    createShadowResources();
    updateDynamicTargetDescriptors();
}

void VulkanRenderer::cycleReflectionBudget() {
    if (settings_.cubemapFacesPerFrame == 1)      settings_.cubemapFacesPerFrame = 2;
    else if (settings_.cubemapFacesPerFrame == 2) settings_.cubemapFacesPerFrame = 6;
    else                                          settings_.cubemapFacesPerFrame = 1;
}

void VulkanRenderer::computeCascadedShadowMatrices(
    const Camera& cam, float aspect, const Vec3& sunDir,
    Mat4 outLightVP[3], Vec4& outSplits) const
{
    const float splitNear[3] = {0.18f,  20.0f,  85.0f};
    const float splitFar[3]  = {24.0f,  92.0f, 380.0f};
    outSplits = Vec4(22.0f, 88.0f, 380.0f, 1.0f / static_cast<float>(settings_.shadowMapSize));

    Vec3 camFwd   = (cam.target() - cam.position()).normalized();
    Vec3 camRight = cross(camFwd, cam.up()).normalized(Vec3(1.0f, 0.0f, 0.0f));
    Vec3 camUp    = cross(camRight, camFwd).normalized();
    float tanHalfY = std::tan(cam.fovYRadians() * 0.5f);
    float tanHalfX = tanHalfY * std::max(aspect, 0.1f);

    Vec3 lightUp = (std::fabs(sunDir.y) > 0.95f) ? Vec3(0.0f, 0.0f, 1.0f) : Vec3(0.0f, 1.0f, 0.0f);

    for (int c = 0; c < 3; ++c) {
        float zn = splitNear[c];
        float zf = splitFar[c];

        Vec3 corners[8];
        for (int i = 0; i < 2; ++i) {
            float z = (i == 0) ? zn : zf;
            float hx = z * tanHalfX;
            float hy = z * tanHalfY;
            Vec3 sliceCtr = cam.position() + camFwd * z;
            corners[i * 4 + 0] = sliceCtr - camRight * hx - camUp * hy;
            corners[i * 4 + 1] = sliceCtr + camRight * hx - camUp * hy;
            corners[i * 4 + 2] = sliceCtr + camRight * hx + camUp * hy;
            corners[i * 4 + 3] = sliceCtr - camRight * hx + camUp * hy;
        }

        Vec3 frustumCtr(0.0f, 0.0f, 0.0f);
        for (int i = 0; i < 8; ++i) frustumCtr += corners[i] * (1.0f / 8.0f);

        float radius = 0.0f;
        for (int i = 0; i < 8; ++i) {
            radius = std::max(radius, (corners[i] - frustumCtr).length());
        }
        radius = std::ceil(radius * 2.0f) * 0.5f;

        Mat4 lightView = Mat4::lookAtRH(frustumCtr + sunDir * (radius + 140.0f), frustumCtr, lightUp);

        float worldUnitsPerTexel = (radius * 2.0f) / static_cast<float>(settings_.shadowMapSize);
        lightView.c[3][0] = std::floor(lightView.c[3][0] / worldUnitsPerTexel) * worldUnitsPerTexel;
        lightView.c[3][1] = std::floor(lightView.c[3][1] / worldUnitsPerTexel) * worldUnitsPerTexel;

        Mat4 lightProj = Mat4::orthoVulkan(-radius, radius, -radius, radius, 1.0f, radius * 2.0f + 260.0f, true);
        outLightVP[c] = lightProj * lightView;
    }
}

void VulkanRenderer::buildHudBatch(
    uint32_t screenW, uint32_t screenH,
    const Track& track,
    const RaceSession& session,
    const VehicleState* renderCars,
    int carCount,
    int focusCarIndex,
    const CarArchetype* archetypes,
    const EffectsSystem& effects,
    const FrameTelemetry& telemetry)
{
    uiBatch_.clear();
    const float W = static_cast<float>(screenW);
    const float H = static_cast<float>(screenH);
    const float uiScale = clampf(std::min(W / 1920.0f, H / 1080.0f), 0.60f, 1.60f);

    const VehicleState& car = renderCars[std::clamp(focusCarIndex, 0, std::max(1, carCount) - 1)];
    const bool isRaceMode = (session.mode() == SessionMode::Race4Car && carCount > 1);

    const Vec4 cardBg     {0.045f, 0.055f, 0.080f, 0.82f};
    const Vec4 cardBorder {0.88f,  0.22f,  0.18f,  0.90f};
    const Vec4 subtleLine {0.95f,  0.96f,  1.00f,  0.18f};
    const Vec4 colWhite   {0.97f,  0.98f,  1.00f,  1.00f};
    const Vec4 colMuted   {0.72f,  0.76f,  0.84f,  1.00f};
    const Vec4 colGold    {1.00f,  0.80f,  0.26f,  1.00f};
    const Vec4 colRed     {0.98f,  0.24f,  0.18f,  1.00f};
    const Vec4 colGreen   {0.28f,  0.92f,  0.50f,  1.00f};
    const Vec4 colCyan    {0.34f,  0.78f,  1.00f,  1.00f};

    char buf[320];

    // Benchmark mode clean status header
    if (telemetry.benchmarkHud) {
        float bw = 660.0f * uiScale;
        float bh = 78.0f  * uiScale;
        float bx = 24.0f  * uiScale;
        float by = 22.0f  * uiScale;
        uiBatch_.drawBorderedCard(bx, by, bw, bh, cardBg, colGold, 2.0f * uiScale);
        std::snprintf(buf, sizeof(buf), "BENCHMARK (%s) — %.1f / 60.0 s  |  %.0f FPS (%.2f ms)",
                      effectiveRtActive() ? "HARDWARE RT ON" : "RASTER RT OFF",
                      telemetry.benchmarkProgressSec, telemetry.fps, telemetry.frameTimeMs);
        uiBatch_.drawText(font_, buf, bx + 16.0f * uiScale, by + 12.0f * uiScale, 18.0f * uiScale, colGold);
        std::snprintf(buf, sizeof(buf), "GPU: %s  |  %ux%u  |  %s  |  %d Cars",
                      ctx_->gpuName().c_str(), screenW, screenH, ctx_->presentModeName(), carCount);
        uiBatch_.drawText(font_, buf, bx + 16.0f * uiScale, by + 42.0f * uiScale, 14.0f * uiScale, colWhite);
        return;
    }

    // ------------------------------------------------------------------------
    // 1. Top-Left Position, Lap, Race Clock, Nearby Gaps, Penalties & Records
    // ------------------------------------------------------------------------
    {
        float px = 24.0f * uiScale;
        float py = 22.0f * uiScale;
        float pw = 368.0f * uiScale;
        float ph = isRaceMode ? (212.0f * uiScale) : (172.0f * uiScale);
        uiBatch_.drawBorderedCard(px, py, pw, ph, cardBg, cardBorder, 2.0f * uiScale);

        if (isRaceMode) {
            int pos = session.playerPosition();
            Vec4 posCol = (pos == 1) ? colGold : colWhite;
            std::snprintf(buf, sizeof(buf), "POS %d/%d", pos, carCount);
            uiBatch_.drawText(font_, buf, px + 15.0f * uiScale, py + 11.0f * uiScale, 25.0f * uiScale, posCol);

            std::snprintf(buf, sizeof(buf), "LAP %d/%d", session.currentLapNumber(), RaceSession::kTotalLaps);
            uiBatch_.drawText(font_, buf, px + 138.0f * uiScale, py + 14.0f * uiScale, 20.0f * uiScale, colWhite);
        } else {
            std::snprintf(buf, sizeof(buf), "LAP %d / %d", session.currentLapNumber(), RaceSession::kTotalLaps);
            uiBatch_.drawText(font_, buf, px + 15.0f * uiScale, py + 12.0f * uiScale, 23.0f * uiScale, colWhite);
        }

        if (session.currentLapPenaltyS() > 0.01f) {
            std::snprintf(buf, sizeof(buf), "PEN +%.1fs", session.currentLapPenaltyS());
            uiBatch_.drawTextRight(font_, buf, px + pw - 14.0f * uiScale, py + 15.0f * uiScale, 16.5f * uiScale, colRed);
        } else {
            uiBatch_.drawTextRight(font_, isRaceMode ? "RACE" : "TIME TRIAL",
                                   px + pw - 14.0f * uiScale, py + 16.0f * uiScale, 13.5f * uiScale, colGold);
        }

        uiBatch_.drawRect(px + 14.0f * uiScale, py + 44.0f * uiScale, pw - 28.0f * uiScale, 1.5f * uiScale, subtleLine);

        char curTimeStr[32];
        if (isRaceMode) {
            formatRaceTime(session.raceClockS(), curTimeStr, sizeof(curTimeStr));
            uiBatch_.drawText(font_, "RACE CLOCK:", px + 15.0f * uiScale, py + 55.0f * uiScale, 14.5f * uiScale, colMuted);
            uiBatch_.drawTextRight(font_, curTimeStr, px + pw - 15.0f * uiScale, py + 50.0f * uiScale, 24.5f * uiScale, colWhite);

            formatRaceTime(session.currentLapEffectiveTimeS(), curTimeStr, sizeof(curTimeStr));
            uiBatch_.drawText(font_, "CURRENT LAP:", px + 15.0f * uiScale, py + 84.0f * uiScale, 14.5f * uiScale, colMuted);
            uiBatch_.drawTextRight(font_, curTimeStr, px + pw - 15.0f * uiScale, py + 83.0f * uiScale, 16.5f * uiScale, colWhite);

            // Live nearby gaps (car ahead & car behind)
            float gapAhead = 0.0f, gapBehind = 0.0f;
            const char* drvAhead  = nullptr;
            const char* drvBehind = nullptr;
            uiBatch_.drawText(font_, "AHEAD:", px + 15.0f * uiScale, py + 109.0f * uiScale, 14.0f * uiScale, colMuted);
            if (session.hasCarAheadGap(gapAhead, drvAhead) && drvAhead) {
                std::snprintf(buf, sizeof(buf), "%s  %+.2fs", drvAhead, gapAhead);
                uiBatch_.drawTextRight(font_, buf, px + pw - 15.0f * uiScale, py + 109.0f * uiScale, 14.5f * uiScale, colCyan);
            } else {
                uiBatch_.drawTextRight(font_, "RACE LEADER", px + pw - 15.0f * uiScale, py + 109.0f * uiScale, 14.0f * uiScale, colGold);
            }

            uiBatch_.drawText(font_, "BEHIND:", px + 15.0f * uiScale, py + 131.0f * uiScale, 14.0f * uiScale, colMuted);
            if (session.hasCarBehindGap(gapBehind, drvBehind) && drvBehind) {
                std::snprintf(buf, sizeof(buf), "%s  %+.2fs", drvBehind, gapBehind);
                uiBatch_.drawTextRight(font_, buf, px + pw - 15.0f * uiScale, py + 131.0f * uiScale, 14.5f * uiScale, colGreen);
            } else {
                uiBatch_.drawTextRight(font_, "--", px + pw - 15.0f * uiScale, py + 131.0f * uiScale, 14.0f * uiScale, colMuted);
            }

            uiBatch_.drawRect(px + 14.0f * uiScale, py + 154.0f * uiScale, pw - 28.0f * uiScale, 1.0f * uiScale, subtleLine);

            uiBatch_.drawText(font_, "BEST LAP:", px + 15.0f * uiScale, py + 162.0f * uiScale, 14.5f * uiScale, colMuted);
            if (session.hasSessionBestLap()) {
                formatRaceTime(session.sessionBestLapS(), curTimeStr, sizeof(curTimeStr));
                uiBatch_.drawTextRight(font_, curTimeStr, px + pw - 15.0f * uiScale, py + 162.0f * uiScale, 15.5f * uiScale, colGreen);
            } else {
                uiBatch_.drawTextRight(font_, "--:--.---", px + pw - 15.0f * uiScale, py + 162.0f * uiScale, 15.5f * uiScale, colMuted);
            }

            uiBatch_.drawText(font_, "RACE RECORD:", px + 15.0f * uiScale, py + 185.0f * uiScale, 14.5f * uiScale, colMuted);
            if (session.records().hasBestLap) {
                formatRaceTime(session.records().bestLapS, curTimeStr, sizeof(curTimeStr));
                uiBatch_.drawTextRight(font_, curTimeStr, px + pw - 15.0f * uiScale, py + 185.0f * uiScale, 15.5f * uiScale, colGold);
            } else {
                uiBatch_.drawTextRight(font_, "--:--.---", px + pw - 15.0f * uiScale, py + 185.0f * uiScale, 15.5f * uiScale, colMuted);
            }
        } else {
            formatRaceTime(session.currentLapEffectiveTimeS(), curTimeStr, sizeof(curTimeStr));
            uiBatch_.drawText(font_, "LAP TIME:", px + 15.0f * uiScale, py + 56.0f * uiScale, 15.5f * uiScale, colMuted);
            uiBatch_.drawTextRight(font_, curTimeStr, px + pw - 15.0f * uiScale, py + 51.0f * uiScale, 26.0f * uiScale, colWhite);

            uiBatch_.drawText(font_, "LAP 1:", px + 15.0f * uiScale, py + 92.0f * uiScale, 15.0f * uiScale, colMuted);
            if (session.completedLapTimeS(0) > 0.01f) {
                formatRaceTime(session.completedLapTimeS(0), curTimeStr, sizeof(curTimeStr));
                uiBatch_.drawTextRight(font_, curTimeStr, px + pw - 15.0f * uiScale, py + 92.0f * uiScale, 16.0f * uiScale, colWhite);
            } else {
                uiBatch_.drawTextRight(font_, "--:--.---", px + pw - 15.0f * uiScale, py + 92.0f * uiScale, 16.0f * uiScale, colMuted);
            }

            uiBatch_.drawText(font_, "BEST LAP:", px + 15.0f * uiScale, py + 117.0f * uiScale, 15.0f * uiScale, colMuted);
            if (session.hasSessionBestLap()) {
                formatRaceTime(session.sessionBestLapS(), curTimeStr, sizeof(curTimeStr));
                uiBatch_.drawTextRight(font_, curTimeStr, px + pw - 15.0f * uiScale, py + 117.0f * uiScale, 16.0f * uiScale, colGreen);
            } else {
                uiBatch_.drawTextRight(font_, "--:--.---", px + pw - 15.0f * uiScale, py + 117.0f * uiScale, 16.0f * uiScale, colMuted);
            }

            uiBatch_.drawText(font_, "TRACK RECORD:", px + 15.0f * uiScale, py + 142.0f * uiScale, 15.0f * uiScale, colMuted);
            if (session.records().hasBestLap) {
                formatRaceTime(session.records().bestLapS, curTimeStr, sizeof(curTimeStr));
                uiBatch_.drawTextRight(font_, curTimeStr, px + pw - 15.0f * uiScale, py + 142.0f * uiScale, 16.0f * uiScale, colGold);
            } else {
                uiBatch_.drawTextRight(font_, "--:--.---", px + pw - 15.0f * uiScale, py + 142.0f * uiScale, 16.0f * uiScale, colMuted);
            }
        }
    }

    // ------------------------------------------------------------------------
    // 2. Bottom-Left Track Minimap with Distinct Markers for All 4 Cars
    //    (Player = directional red chevron; Blue = diamond; Green = circle; Yellow = square)
    // ------------------------------------------------------------------------
    if (minimapNormPts_.size() >= 4) {
        float mw = 224.0f * uiScale;
        float mh = 224.0f * uiScale;
        float mx = 24.0f  * uiScale;
        float my = H - mh - 24.0f * uiScale;
        uiBatch_.drawBorderedCard(mx, my, mw, mh, Vec4(0.04f, 0.05f, 0.075f, 0.74f), subtleLine, 1.5f * uiScale);

        const float pad = 22.0f * uiScale;
        const float innerW = mw - pad * 2.0f;
        const float innerH = mh - pad * 2.0f;

        auto toScreenPt = [&](const Vec2& normPt) -> Vec2 {
            return {mx + pad + normPt.x * innerW, my + pad + normPt.y * innerH};
        };

        const size_t nPts = minimapNormPts_.size();
        for (size_t i = 0; i < nPts; ++i) {
            Vec2 p0 = toScreenPt(minimapNormPts_[i]);
            Vec2 p1 = toScreenPt(minimapNormPts_[(i + 1) % nPts]);
            uiBatch_.drawLine(p0, p1, 6.2f * uiScale, Vec4(0.02f, 0.03f, 0.05f, 0.95f));
        }
        for (size_t i = 0; i < nPts; ++i) {
            Vec2 p0 = toScreenPt(minimapNormPts_[i]);
            Vec2 p1 = toScreenPt(minimapNormPts_[(i + 1) % nPts]);
            uiBatch_.drawLine(p0, p1, 2.8f * uiScale, Vec4(0.86f, 0.89f, 0.95f, 0.92f));
        }

        // Start / Finish line tick at s = 0
        TrackSample s0 = track.sampleAtS(0.0f);
        Vec2 sfNorm((s0.center.x - minimapWorldMin_.x) * minimapWorldScale_.x,
                    (s0.center.z - minimapWorldMin_.y) * minimapWorldScale_.y);
        Vec2 sfPos = toScreenPt(sfNorm);
        Vec2 sfPerp(s0.right.x, s0.right.z);
        sfPerp = sfPerp.normalized() * (7.5f * uiScale);
        uiBatch_.drawLine(sfPos - sfPerp, sfPos + sfPerp, 3.0f * uiScale, colGold);

        // Draw AI Rival Markers first (distinct geometry + color per archetype)
        for (int c = carCount - 1; c >= 0; --c) {
            if (c == focusCarIndex) continue;
            CarArchetype arch = archetypes ? archetypes[c] : session.carEntry(c).archetype;
            CarArchetypeSpec spec = getCarArchetypeSpec(arch);
            Vec4 mCol(spec.hudMarkerColor, 1.0f);
            Vec4 darkOut(0.02f, 0.02f, 0.03f, 0.95f);

            Vec2 cNorm((renderCars[c].position.x - minimapWorldMin_.x) * minimapWorldScale_.x,
                       (renderCars[c].position.z - minimapWorldMin_.y) * minimapWorldScale_.y);
            Vec2 pt = toScreenPt(cNorm);
            float r = 5.4f * uiScale;

            if (arch == CarArchetype::BlueMidEngine) {
                // Diamond marker
                uiBatch_.drawTriangle(pt + Vec2(0, -r * 1.35f), pt + Vec2(r * 1.35f, 0), pt + Vec2(0, r * 1.35f), darkOut);
                uiBatch_.drawTriangle(pt + Vec2(0, -r * 1.35f), pt + Vec2(0, r * 1.35f), pt + Vec2(-r * 1.35f, 0), darkOut);
                uiBatch_.drawTriangle(pt + Vec2(0, -r), pt + Vec2(r, 0), pt + Vec2(0, r), mCol);
                uiBatch_.drawTriangle(pt + Vec2(0, -r), pt + Vec2(0, r), pt + Vec2(-r, 0), mCol);
            } else if (arch == CarArchetype::GreenFastbackGT) {
                // Circular disc marker
                uiBatch_.drawArc(pt, 0.0f, r * 1.25f, 0.0f, kTwoPi, 12, darkOut);
                uiBatch_.drawArc(pt, 0.0f, r * 0.92f, 0.0f, kTwoPi, 12, mCol);
            } else {
                // Square marker (Yellow)
                uiBatch_.drawRect(pt.x - r * 1.15f, pt.y - r * 1.15f, r * 2.30f, r * 2.30f, darkOut);
                uiBatch_.drawRect(pt.x - r * 0.85f, pt.y - r * 0.85f, r * 1.70f, r * 1.70f, mCol);
            }
        }

        // Player Directional Chevron Marker (always drawn on top with crisp double border)
        Vec2 carNorm((car.position.x - minimapWorldMin_.x) * minimapWorldScale_.x,
                     (car.position.z - minimapWorldMin_.y) * minimapWorldScale_.y);
        Vec2 carMapPt = toScreenPt(carNorm);
        Vec3 cFwd3 = car.forwardDir();
        Vec2 cDir2 = Vec2(cFwd3.x, cFwd3.z).normalized();
        if (cDir2.lengthSq() < 0.1f) cDir2 = Vec2(0.0f, -1.0f);
        Vec2 cSide2(-cDir2.y, cDir2.x);

        float arrowR = 9.0f * uiScale;
        uiBatch_.drawTriangle(carMapPt + cDir2 * (arrowR * 1.45f),
                              carMapPt - cDir2 * (arrowR * 0.95f) + cSide2 * (arrowR * 1.00f),
                              carMapPt - cDir2 * (arrowR * 0.95f) - cSide2 * (arrowR * 1.00f),
                              Vec4(0.98f, 0.98f, 1.00f, 0.95f));
        uiBatch_.drawTriangle(carMapPt + cDir2 * (arrowR * 1.25f),
                              carMapPt - cDir2 * (arrowR * 0.80f) + cSide2 * (arrowR * 0.84f),
                              carMapPt - cDir2 * (arrowR * 0.80f) - cSide2 * (arrowR * 0.84f),
                              Vec4(0.03f, 0.03f, 0.04f, 0.96f));
        uiBatch_.drawTriangle(carMapPt + cDir2 * (arrowR * 1.02f),
                              carMapPt - cDir2 * (arrowR * 0.62f) + cSide2 * (arrowR * 0.66f),
                              carMapPt - cDir2 * (arrowR * 0.62f) - cSide2 * (arrowR * 0.66f),
                              colRed);
    }

    // ------------------------------------------------------------------------
    // 3. Bottom-Right Speedometer (km/h), Gear & Arc Tachometer with Redline
    // ------------------------------------------------------------------------
    {
        float gw = 296.0f * uiScale;
        float gh = 224.0f * uiScale;
        float gx = W - gw - 24.0f * uiScale;
        float gy = H - gh - 24.0f * uiScale;
        uiBatch_.drawBorderedCard(gx, gy, gw, gh, cardBg, cardBorder, 2.0f * uiScale);

        Vec2 dialCtr(gx + gw * 0.50f, gy + gh * 0.58f);
        float rIn  = 74.0f * uiScale;
        float rOut = 92.0f * uiScale;

        const float aMin = 145.0f * kDeg2Rad;
        const float aMax = 395.0f * kDeg2Rad;
        const float maxGaugeRpm = 8000.0f;
        const float redlineStart = 6800.0f / maxGaugeRpm;
        const float aRed = lerpf(aMin, aMax, redlineStart);

        uiBatch_.drawArc(dialCtr, rIn, rOut, aMin, aRed, 28, Vec4(0.18f, 0.21f, 0.27f, 0.85f));
        uiBatch_.drawArc(dialCtr, rIn, rOut, aRed, aMax, 12, Vec4(0.48f, 0.10f, 0.10f, 0.92f));

        float rpmFrac = clampf(car.engineRpm / maxGaugeRpm, 0.0f, 1.0f);
        float aCur = lerpf(aMin, aMax, rpmFrac);
        if (rpmFrac <= redlineStart) {
            uiBatch_.drawArc(dialCtr, rIn + 1.5f * uiScale, rOut - 1.5f * uiScale, aMin, aCur, 24,
                             Vec4(0.95f, 0.97f, 1.0f, 0.96f));
        } else {
            uiBatch_.drawArc(dialCtr, rIn + 1.5f * uiScale, rOut - 1.5f * uiScale, aMin, aRed, 22,
                             Vec4(0.95f, 0.97f, 1.0f, 0.96f));
            uiBatch_.drawArc(dialCtr, rIn, rOut + 1.5f * uiScale, aRed, aCur, 10, colRed);
        }

        for (int t = 0; t <= 8; ++t) {
            float tf = static_cast<float>(t) / 8.0f;
            float ta = lerpf(aMin, aMax, tf);
            Vec2 td(std::cos(ta), std::sin(ta));
            Vec4 tCol = (t >= 7) ? colRed : colMuted;
            uiBatch_.drawLine(dialCtr + td * (rIn - 6.0f * uiScale), dialCtr + td * rIn, 2.0f * uiScale, tCol);
            char dStr[4];
            std::snprintf(dStr, sizeof(dStr), "%d", t);
            Vec2 lblPt = dialCtr + td * (rIn - 17.0f * uiScale);
            uiBatch_.drawTextCentered(font_, dStr, lblPt.x, lblPt.y - 7.0f * uiScale, 12.5f * uiScale, tCol);
        }

        int speedInt = static_cast<int>(std::round(car.speedKmh()));
        std::snprintf(buf, sizeof(buf), "%d", speedInt);
        uiBatch_.drawTextCentered(font_, buf, dialCtr.x, dialCtr.y - 30.0f * uiScale, 46.0f * uiScale, colWhite);
        uiBatch_.drawTextCentered(font_, "km/h", dialCtr.x, dialCtr.y + 18.0f * uiScale, 15.5f * uiScale, colMuted);

        float gbx = gx + gw - 58.0f * uiScale;
        float gby = gy + 14.0f * uiScale;
        Vec4 gearCol = (car.engineRpm >= 6950.0f) ? colRed : colGold;
        uiBatch_.drawBorderedCard(gbx, gby, 44.0f * uiScale, 44.0f * uiScale,
                                  Vec4(0.10f, 0.11f, 0.15f, 0.92f), gearCol, 1.8f * uiScale);
        uiBatch_.drawTextCentered(font_, car.gearString(), gbx + 22.0f * uiScale, gby + 7.0f * uiScale, 28.0f * uiScale, gearCol);

        uiBatch_.drawText(font_, "AURELIA V6RS", gx + 14.0f * uiScale, gy + 14.0f * uiScale, 13.5f * uiScale, colGold);
        if (car.handbrakeAmount > 0.2f) {
            uiBatch_.drawBorderedCard(dialCtr.x - 52.0f * uiScale, gy + gh - 34.0f * uiScale,
                                      104.0f * uiScale, 22.0f * uiScale,
                                      Vec4(0.55f, 0.08f, 0.08f, 0.92f), colRed, 1.5f * uiScale);
            uiBatch_.drawTextCentered(font_, "HANDBRAKE", dialCtr.x, gy + gh - 31.0f * uiScale, 13.0f * uiScale, colWhite);
        }
    }

    // ------------------------------------------------------------------------
    // 4. Countdown (3 - 2 - 1 - GO!), Pre-Start Controls Bar & Status Banners
    // ------------------------------------------------------------------------
    if (session.phase() == RacePhase::Countdown) {
        int countDigit = std::clamp(static_cast<int>(std::ceil(session.countdownRemainingS())), 1, 3);
        std::snprintf(buf, sizeof(buf), "%d", countDigit);
        float pulse = 1.0f + 0.18f * std::fmod(session.countdownRemainingS(), 1.0f);
        uiBatch_.drawTextCentered(font_, buf, W * 0.5f, H * 0.19f, 76.0f * uiScale * pulse, colGold);

        float hw = 780.0f * uiScale;
        float hh = 56.0f  * uiScale;
        float hx = (W - hw) * 0.5f;
        float hy = H - hh - 24.0f * uiScale;
        uiBatch_.drawBorderedCard(hx, hy, hw, hh, cardBg, subtleLine, 1.5f * uiScale);
        uiBatch_.drawTextCentered(
            font_,
            "W / S: Throttle, Brake & Reverse   |   A / D: Steer   |   SPACE: Handbrake",
            W * 0.5f, hy + 8.0f * uiScale, 14.5f * uiScale, colWhite);
        uiBatch_.drawTextCentered(
            font_,
            "R: Recover (+3s)  |  C: Camera  |  ENTER: Restart  |  F3: Diagnostics  |  F6: RT Mode  |  ESC: Pause",
            W * 0.5f, hy + 31.0f * uiScale, 13.0f * uiScale, colMuted);
    } else if (session.goBannerTimerS() > 0.0f) {
        float alpha = saturate(session.goBannerTimerS() * 1.3f);
        uiBatch_.drawTextCentered(font_, "GO!", W * 0.5f, H * 0.19f, 72.0f * uiScale,
                                  Vec4(0.28f, 0.96f, 0.48f, alpha));
    }

    float bannerCursorY = 24.0f * uiScale;
    if (!session.statusBannerText().empty() && session.phase() == RacePhase::Racing) {
        float tw = font_.measureTextWidth(session.statusBannerText(), 16.0f * uiScale) + 34.0f * uiScale;
        float bx = (W - tw) * 0.5f;
        uiBatch_.drawBorderedCard(bx, bannerCursorY, tw, 40.0f * uiScale,
                                  Vec4(0.24f, 0.05f, 0.05f, 0.90f), colRed, 2.0f * uiScale);
        uiBatch_.drawTextCentered(font_, session.statusBannerText(), W * 0.5f, bannerCursorY + 10.5f * uiScale, 16.0f * uiScale, colWhite);
        bannerCursorY += 46.0f * uiScale;
    }

    if (!session.rankingExplanationText().empty() && session.phase() == RacePhase::Racing) {
        float tw = font_.measureTextWidth(session.rankingExplanationText(), 15.5f * uiScale) + 32.0f * uiScale;
        float bx = (W - tw) * 0.5f;
        uiBatch_.drawBorderedCard(bx, bannerCursorY, tw, 36.0f * uiScale,
                                  Vec4(0.05f, 0.12f, 0.19f, 0.88f), colCyan, 1.8f * uiScale);
        uiBatch_.drawTextCentered(font_, session.rankingExplanationText(), W * 0.5f, bannerCursorY + 9.0f * uiScale, 15.5f * uiScale, colWhite);
        bannerCursorY += 42.0f * uiScale;
    }

    if (startupFallbackBannerTimerS_ > 0.0f) {
        std::string fb = "RT Notice: Raster fallback active (" + currentRtFallbackReason() + ")";
        float tw = font_.measureTextWidth(fb, 14.5f * uiScale) + 30.0f * uiScale;
        float bx = (W - tw) * 0.5f;
        uiBatch_.drawBorderedCard(bx, bannerCursorY, tw, 34.0f * uiScale,
                                  Vec4(0.18f, 0.13f, 0.04f, 0.90f), colGold, 1.6f * uiScale);
        uiBatch_.drawTextCentered(font_, fb, W * 0.5f, bannerCursorY + 8.5f * uiScale, 14.5f * uiScale, colGold);
    }

    // ------------------------------------------------------------------------
    // 5. F3 Real-Time Physics, Water, Wheel & Ray-Tracing Diagnostics Panel
    // ------------------------------------------------------------------------
    if (telemetry.showF3Diag) {
        float dw = 564.0f * uiScale;
        float dh = 338.0f * uiScale;
        float dx = W - dw - 24.0f * uiScale;
        float dy = 22.0f * uiScale;
        uiBatch_.drawBorderedCard(dx, dy, dw, dh, Vec4(0.03f, 0.04f, 0.065f, 0.90f), colGold, 1.5f * uiScale);

        float ty = dy + 9.0f * uiScale;
        const float stepY = 18.8f * uiScale;
        const float fs = 12.8f * uiScale;

        const char* shortPresent = "FIFO";
        if (ctx_->presentMode() == VK_PRESENT_MODE_IMMEDIATE_KHR)    shortPresent = "IMMEDIATE";
        else if (ctx_->presentMode() == VK_PRESENT_MODE_MAILBOX_KHR) shortPresent = "MAILBOX";

        std::snprintf(buf, sizeof(buf), "DIAGNOSTICS (F3)  |  %.1f FPS  (%.2f ms)  |  VRAM: %.0f MB",
                      telemetry.fps, telemetry.frameTimeMs,
                      static_cast<double>(ctx_->allocatedGpuBytes()) / (1024.0 * 1024.0));
        uiBatch_.drawText(font_, buf, dx + 12.0f * uiScale, ty, 14.2f * uiScale, colGold);
        ty += stepY * 1.12f;

        std::snprintf(buf, sizeof(buf), "GPU: %s  (%ux%u, %s)",
                      ctx_->gpuName().c_str(), screenW, screenH, shortPresent);
        uiBatch_.drawText(font_, buf, dx + 12.0f * uiScale, ty, fs, colMuted);
        ty += stepY;

        std::snprintf(buf, sizeof(buf), "Reflections(F6): Req %s  ->  Active: %s",
                      rtModeName(settings_.requestedRtMode), activeReflectionPathLabel());
        uiBatch_.drawText(font_, buf, dx + 12.0f * uiScale, ty, fs, effectiveRtActive() ? colGreen : colCyan);
        ty += stepY;

        if (effectiveRtActive()) {
            VkExtent2D rtExt = internalRtExtent();
            if (rtGpuTimestampsValid_) {
                std::snprintf(buf, sizeof(buf), "RT Res: %ux%u | TLAS Inst: %u | AS Update: %.3f ms | RT Pass: %.3f ms",
                              rtExt.width, rtExt.height, lastTlasInstanceCount_,
                              lastAsBuildGpuMs_, lastRtTraceGpuMs_);
            } else {
                std::snprintf(buf, sizeof(buf), "RT Res: %ux%u | TLAS Inst: %u | AS Update: N/A | RT Pass: N/A",
                              rtExt.width, rtExt.height, lastTlasInstanceCount_);
            }
        } else {
            std::string reason = currentRtFallbackReason();
            if (reason.size() > 54) reason = reason.substr(0, 51) + "...";
            std::snprintf(buf, sizeof(buf), "RT Res: N/A | AS/RT GPU: N/A (%s)", reason.c_str());
        }
        uiBatch_.drawText(font_, buf, dx + 12.0f * uiScale, ty, fs, colMuted);
        ty += stepY;

        std::snprintf(buf, sizeof(buf), "Physics: %d steps (dropped: %llu) | Shadows(F4): %u | Probe(F5): %d f/fr",
                      session.lastFramePhysicsSteps(),
                      static_cast<unsigned long long>(session.droppedPhysicsStepsTotal()),
                      settings_.shadowMapSize, settings_.cubemapFacesPerFrame);
        uiBatch_.drawText(font_, buf, dx + 12.0f * uiScale, ty, fs, colWhite);
        ty += stepY;

        std::snprintf(buf, sizeof(buf), "Speed: %.1f km/h (%.2f m/s) | %.0f RPM | Gear: %s | Cars: %d",
                      car.speedKmh(), car.speedMps(), car.engineRpm, car.gearString(), carCount);
        uiBatch_.drawText(font_, buf, dx + 12.0f * uiScale, ty, fs, colWhite);
        ty += stepY * 1.12f;

        uiBatch_.drawText(font_, "Whl | Surface      | Load    | Water   | Slip (L / Ang)  | Susp",
                          dx + 12.0f * uiScale, ty, fs, colGold);
        ty += stepY;

        const char* wNames[4] = {"FL ", "FR ", "RL ", "RR "};
        for (int i = 0; i < 4; ++i) {
            const WheelState& ws = car.wheels[i];
            SurfaceProperties sp = getSurfaceProperties(ws.surface);
            std::snprintf(buf, sizeof(buf), "%s | %-12s | %5.0f N | %4.1f mm | %+5.2f / %+5.1f deg | %4.1f mm",
                          wNames[i], sp.name, ws.normalLoadN, ws.waterDepthMm,
                          ws.slipRatio, ws.slipAngleRad * kRad2Deg, ws.compressionM * 1000.0f);
            Vec4 wCol = !ws.inContact ? colRed : ((ws.waterDepthMm > 0.5f) ? colCyan : colWhite);
            uiBatch_.drawText(font_, buf, dx + 12.0f * uiScale, ty, fs, wCol);
            ty += stepY;
        }
        ty += 3.0f * uiScale;

        std::snprintf(buf, sizeof(buf), "Decals: %u / %u  |  Particles: %u / %u",
                      effects.activeDecalQuadCount(), effects.decalCapacityQuads(),
                      effects.activeParticleCount(), effects.particleCapacity());
        uiBatch_.drawText(font_, buf, dx + 12.0f * uiScale, ty, fs, colWhite);
        ty += stepY;

        std::snprintf(buf, sizeof(buf), "Next Gate: #%u / %u  |  Lap Status: %s",
                      session.nextGateIndex() + 1, session.totalGates(), session.lapStatusDiagnostic());
        uiBatch_.drawText(font_, buf, dx + 12.0f * uiScale, ty, fs,
                          session.isCurrentLapClean() ? colGreen : colRed);
    }

    // ------------------------------------------------------------------------
    // 6. Live Post-Finish Classification Table (4-Car Race) or Time-Trial Summary
    // ------------------------------------------------------------------------
    if (session.phase() == RacePhase::Finished && !session.isPaused()) {
        if (isRaceMode) {
            std::vector<FinishTableRow> rows;
            session.buildClassificationTable(rows);

            float fw = 770.0f * uiScale;
            float fh = 376.0f * uiScale;
            float fx = (W - fw) * 0.5f;
            float fy = (H - fh) * 0.43f;
            uiBatch_.drawBorderedCard(fx, fy, fw, fh, Vec4(0.04f, 0.05f, 0.08f, 0.94f), colGold, 2.5f * uiScale);

            uiBatch_.drawTextCentered(font_, "RACE CLASSIFICATION — PASSO DEL MARE", W * 0.5f, fy + 16.0f * uiScale, 25.0f * uiScale, colGold);

            if (session.newLapRecordSet() || session.newRaceRecordSet()) {
                uiBatch_.drawTextCentered(font_, "NEW LOCAL RACE RECORD!", W * 0.5f, fy + 48.0f * uiScale, 16.5f * uiScale, colGreen);
            } else if (!session.allCarsConcluded()) {
                std::snprintf(buf, sizeof(buf), "Rivals still on track — finish window closes in %.1f s",
                              session.postFinishGraceRemainingS());
                uiBatch_.drawTextCentered(font_, buf, W * 0.5f, fy + 48.0f * uiScale, 15.0f * uiScale, colCyan);
            } else {
                uiBatch_.drawTextCentered(font_, "Final Official 2-Lap Standings", W * 0.5f, fy + 48.0f * uiScale, 15.5f * uiScale, colMuted);
            }

            uiBatch_.drawRect(fx + 22.0f * uiScale, fy + 76.0f * uiScale, fw - 44.0f * uiScale, 1.5f * uiScale, subtleLine);

            // Column headers: Place | Driver / Vehicle | Best Lap | Total | Penalties | Gap
            float hy = fy + 88.0f * uiScale;
            float cPos  = fx + 28.0f  * uiScale;
            float cDrv  = fx + 88.0f  * uiScale;
            float cBest = fx + 358.0f * uiScale;
            float cTot  = fx + 488.0f * uiScale;
            float cPen  = fx + 608.0f * uiScale;
            float cGap  = fx + fw - 28.0f * uiScale;

            uiBatch_.drawText(font_, "POS",            cPos,  hy, 14.5f * uiScale, colGold);
            uiBatch_.drawText(font_, "DRIVER / CAR",   cDrv,  hy, 14.5f * uiScale, colGold);
            uiBatch_.drawText(font_, "BEST LAP",       cBest, hy, 14.5f * uiScale, colGold);
            uiBatch_.drawText(font_, "TOTAL",          cTot,  hy, 14.5f * uiScale, colGold);
            uiBatch_.drawText(font_, "PENALTY",        cPen,  hy, 14.5f * uiScale, colGold);
            uiBatch_.drawTextRight(font_, "GAP",       cGap,  hy, 14.5f * uiScale, colGold);

            uiBatch_.drawRect(fx + 22.0f * uiScale, hy + 24.0f * uiScale, fw - 44.0f * uiScale, 1.0f * uiScale, subtleLine);

            float ry = hy + 34.0f * uiScale;
            for (const auto& r : rows) {
                if (r.isPlayer) {
                    uiBatch_.drawBorderedCard(fx + 20.0f * uiScale, ry - 5.0f * uiScale,
                                              fw - 40.0f * uiScale, 38.0f * uiScale,
                                              Vec4(0.32f, 0.08f, 0.08f, 0.55f), cardBorder, 1.4f * uiScale);
                }
                Vec4 rowCol = r.isPlayer ? colWhite : colMuted;
                std::snprintf(buf, sizeof(buf), "P%d", r.place);
                uiBatch_.drawText(font_, buf, cPos, ry + 3.0f * uiScale, 18.0f * uiScale,
                                  (r.place == 1) ? colGold : rowCol);

                CarArchetypeSpec spec = getCarArchetypeSpec(r.archetype);
                uiBatch_.drawRect(cDrv, ry + 5.0f * uiScale, 10.0f * uiScale, 16.0f * uiScale,
                                  Vec4(spec.hudMarkerColor, 1.0f));
                std::snprintf(buf, sizeof(buf), "%s - %s", r.driverName, r.carName);
                uiBatch_.drawText(font_, buf, cDrv + 16.0f * uiScale, ry + 4.0f * uiScale, 15.5f * uiScale,
                                  r.isPlayer ? colWhite : Vec4(0.88f, 0.90f, 0.95f, 1.0f));

                char tStr[32];
                if (r.hasBestLap) {
                    formatRaceTime(r.bestLapS, tStr, sizeof(tStr));
                    uiBatch_.drawText(font_, tStr, cBest, ry + 4.0f * uiScale, 15.5f * uiScale, colGreen);
                } else {
                    uiBatch_.drawText(font_, "--:--.---", cBest, ry + 4.0f * uiScale, 15.5f * uiScale, colMuted);
                }

                if (r.finished) {
                    formatRaceTime(r.totalTimeS, tStr, sizeof(tStr));
                    uiBatch_.drawText(font_, tStr, cTot, ry + 4.0f * uiScale, 15.5f * uiScale, colWhite);
                } else if (r.dnf) {
                    uiBatch_.drawText(font_, "DNF", cTot, ry + 4.0f * uiScale, 16.0f * uiScale, colRed);
                } else {
                    uiBatch_.drawText(font_, "ON TRACK", cTot, ry + 4.0f * uiScale, 14.5f * uiScale, colCyan);
                }

                if (r.penaltiesS > 0.01f) {
                    std::snprintf(buf, sizeof(buf), "+%.1fs", r.penaltiesS);
                    uiBatch_.drawText(font_, buf, cPen, ry + 4.0f * uiScale, 15.0f * uiScale, colRed);
                } else {
                    uiBatch_.drawText(font_, "0.0s", cPen, ry + 4.0f * uiScale, 15.0f * uiScale, colMuted);
                }

                if (r.finished) {
                    if (r.place == 1) {
                        uiBatch_.drawTextRight(font_, "WINNER", cGap, ry + 4.0f * uiScale, 15.0f * uiScale, colGold);
                    } else {
                        std::snprintf(buf, sizeof(buf), "+%.3fs", r.gapToWinnerS);
                        uiBatch_.drawTextRight(font_, buf, cGap, ry + 4.0f * uiScale, 15.5f * uiScale, colWhite);
                    }
                } else if (r.dnf) {
                    uiBatch_.drawTextRight(font_, "DNF", cGap, ry + 4.0f * uiScale, 15.5f * uiScale, colRed);
                } else {
                    uiBatch_.drawTextRight(font_, "...", cGap, ry + 4.0f * uiScale, 15.5f * uiScale, colCyan);
                }

                ry += 44.0f * uiScale;
            }

            uiBatch_.drawRect(fx + 22.0f * uiScale, fy + fh - 52.0f * uiScale, fw - 44.0f * uiScale, 1.5f * uiScale, subtleLine);
            uiBatch_.drawTextCentered(font_, "Press ENTER to Race Again Immediately   |   Press ESC for Pause Menu",
                                      W * 0.5f, fy + fh - 36.0f * uiScale, 16.5f * uiScale, colGold);
        } else {
            float fw = 540.0f * uiScale;
            float fh = 330.0f * uiScale;
            float fx = (W - fw) * 0.5f;
            float fy = (H - fh) * 0.42f;
            uiBatch_.drawBorderedCard(fx, fy, fw, fh, Vec4(0.04f, 0.05f, 0.08f, 0.92f), colGold, 2.5f * uiScale);

            uiBatch_.drawTextCentered(font_, "TIME TRIAL FINISH — COSTA VELOCE", W * 0.5f, fy + 18.0f * uiScale, 24.0f * uiScale, colGold);
            if (session.newLapRecordSet() || session.newRaceRecordSet()) {
                uiBatch_.drawTextCentered(font_, "NEW LOCAL TIME-TRIAL RECORD!", W * 0.5f, fy + 52.0f * uiScale, 17.5f * uiScale, colGreen);
            }
            uiBatch_.drawRect(fx + 24.0f * uiScale, fy + 82.0f * uiScale, fw - 48.0f * uiScale, 1.5f * uiScale, subtleLine);

            char tStr[32];
            float rowY = fy + 98.0f * uiScale;
            auto drawRow = [&](const char* label, float valS, const Vec4& valCol) {
                formatRaceTime(valS, tStr, sizeof(tStr));
                uiBatch_.drawText(font_, label, fx + 34.0f * uiScale, rowY, 18.0f * uiScale, colMuted);
                uiBatch_.drawTextRight(font_, tStr, fx + fw - 34.0f * uiScale, rowY, 20.0f * uiScale, valCol);
                rowY += 34.0f * uiScale;
            };

            drawRow("TOTAL TIME (2 LAPS):", session.totalRaceTimeS(), colWhite);
            drawRow("LAP 1:", session.completedLapTimeS(0), colWhite);
            drawRow("LAP 2:", session.completedLapTimeS(1), colWhite);
            drawRow("BEST VALID LAP:", session.sessionBestLapS(), colGreen);
            if (session.records().hasBestLap) {
                drawRow("ALL-TIME LAP RECORD:", session.records().bestLapS, colGold);
            }

            uiBatch_.drawTextCentered(font_, "Press ENTER to Try Again   |   Press ESC for Menu",
                                      W * 0.5f, fy + fh - 38.0f * uiScale, 16.5f * uiScale, colGold);
        }
    }

    // ------------------------------------------------------------------------
    // 7. Pause & Graphics Menu Overlay (Esc or Focus Loss)
    // ------------------------------------------------------------------------
    if (session.isPaused()) {
        uiBatch_.drawRect(0.0f, 0.0f, W, H, Vec4(0.02f, 0.025f, 0.04f, 0.62f));

        float pw = 640.0f * uiScale;
        float ph = 456.0f * uiScale;
        float px = (W - pw) * 0.5f;
        float py = (H - ph) * 0.46f;
        uiBatch_.drawBorderedCard(px, py, pw, ph, Vec4(0.045f, 0.055f, 0.085f, 0.95f), cardBorder, 2.5f * uiScale);

        uiBatch_.drawTextCentered(font_, "PAUSED — COSTA VELOCE", W * 0.5f, py + 18.0f * uiScale, 27.0f * uiScale, colWhite);
        uiBatch_.drawRect(px + 24.0f * uiScale, py + 56.0f * uiScale, pw - 48.0f * uiScale, 1.5f * uiScale, subtleLine);

        char rtItemBuf[160];
        std::snprintf(rtItemBuf, sizeof(rtItemBuf), "RAY TRACING: < %s >   [Active: %s]",
                      rtModeName(settings_.requestedRtMode),
                      effectiveRtActive() ? "Hardware RT" : "Raster");

        const char* items[4] = {
            "RESUME SESSION",
            "RESTART SESSION",
            rtItemBuf,
            "QUIT TO DESKTOP"
        };
        for (int i = 0; i < 4; ++i) {
            bool sel = (telemetry.pauseMenuSelection == i);
            float iy = py + (72.0f + i * 45.0f) * uiScale;
            if (sel) {
                uiBatch_.drawBorderedCard(px + 44.0f * uiScale, iy, pw - 88.0f * uiScale, 37.0f * uiScale,
                                          Vec4(0.55f, 0.12f, 0.10f, 0.86f), colGold, 1.8f * uiScale);
            }
            uiBatch_.drawTextCentered(font_, items[i], W * 0.5f, iy + 8.0f * uiScale,
                                      (i == 2) ? (17.0f * uiScale) : (19.5f * uiScale),
                                      sel ? colGold : colMuted);
        }

        // Explicit RT fallback reason display when requested mode is AUTO/ON and raster fallback is active
        float infoY = py + 258.0f * uiScale;
        if (settings_.requestedRtMode != RtMode::Off && !effectiveRtActive()) {
            std::string reason = "Fallback Reason: " + currentRtFallbackReason();
            uiBatch_.drawTextCentered(font_, reason, W * 0.5f, infoY, 13.0f * uiScale, colCyan);
        } else if (effectiveRtActive()) {
            VkExtent2D rtExt = internalRtExtent();
            std::snprintf(buf, sizeof(buf), "Inline KHR Ray Query Reflections Active (%ux%u internal + temporal upsample)",
                          rtExt.width, rtExt.height);
            uiBatch_.drawTextCentered(font_, buf, W * 0.5f, infoY, 13.0f * uiScale, colGreen);
        } else {
            uiBatch_.drawTextCentered(font_, "Raster Reflection Path Active (6-Mip Parallax Car Cubemap + Planar Water)",
                                      W * 0.5f, infoY, 13.0f * uiScale, colMuted);
        }

        float hy = py + 286.0f * uiScale;
        uiBatch_.drawRect(px + 24.0f * uiScale, hy, pw - 48.0f * uiScale, 1.5f * uiScale, subtleLine);
        uiBatch_.drawTextCentered(font_, "CONTROLS & GRAPHICS SHORTCUTS", W * 0.5f, hy + 10.0f * uiScale, 15.0f * uiScale, colGold);
        uiBatch_.drawTextCentered(font_, "W / S: Throttle, Brake, Reverse   |   A / D: Steer   |   SPACE: Handbrake",
                                  W * 0.5f, hy + 36.0f * uiScale, 13.8f * uiScale, colWhite);
        uiBatch_.drawTextCentered(font_, "R: Safe Recovery (+3.0s)   |   C: Chase / Hood Camera   |   ENTER: Select / Restart",
                                  W * 0.5f, hy + 60.0f * uiScale, 13.8f * uiScale, colWhite);
        std::snprintf(buf, sizeof(buf), "F3: Diagnostics  |  F4: Shadows (%u)  |  F5: Probe (%d f/fr)  |  F6: Cycle RT Mode",
                      settings_.shadowMapSize, settings_.cubemapFacesPerFrame);
        uiBatch_.drawTextCentered(font_, buf, W * 0.5f, hy + 84.0f * uiScale, 13.2f * uiScale, colMuted);
        uiBatch_.drawTextCentered(font_, "UP/DOWN (W/S) + ENTER (or LEFT/RIGHT on Ray Tracing)  |  ESC: Resume",
                                  W * 0.5f, hy + 114.0f * uiScale, 13.0f * uiScale, colGold);
    }
}

void VulkanRenderer::renderFrame(
    float dt, float elapsedSeconds,
    const Track& track,
    const RaceSession& session,
    const VehicleState* renderCars,
    int carCount,
    int focusCarIndex,
    const Camera& camera,
    const EffectsSystem& effects,
    const FrameTelemetry& telemetry,
    bool uncappedBenchmark,
    const CarArchetype* overrideArchetypes)
{
    if (!ctx_ || !renderCars || carCount <= 0) return;
    VkExtent2D ext = ctx_->swapchainExtent();
    if (ext.width == 0 || ext.height == 0) return;

    carCount      = std::clamp(carCount, 1, RaceSession::kMaxCars);
    focusCarIndex = std::clamp(focusCarIndex, 0, carCount - 1);
    const VehicleState& focusCar = renderCars[focusCarIndex];

    if (startupFallbackBannerTimerS_ > 0.0f) {
        startupFallbackBannerTimerS_ = std::max(0.0f, startupFallbackBannerTimerS_ - dt);
    }

    VkDevice dev = ctx_->device();
    FrameResources& fr = frames_[currentFrameIdx_];

    vkWaitForFences(dev, 1, &fr.inFlightFence, VK_TRUE, UINT64_MAX);

    // Read completed GPU timestamps for this frame slot without stalling
    if (fr.timestampPool != VK_NULL_HANDLE && fr.timestampsArmed) {
        uint64_t ts[4]{};
        VkResult qr = vkGetQueryPoolResults(
            dev, fr.timestampPool, 0, 4, sizeof(ts), ts, sizeof(uint64_t), VK_QUERY_RESULT_64_BIT);
        if (qr == VK_SUCCESS && ts[1] >= ts[0] && ts[3] >= ts[2]) {
            double nsPerTick = static_cast<double>(ctx_->timestampPeriodNs());
            lastAsBuildGpuMs_    = static_cast<float>(static_cast<double>(ts[1] - ts[0]) * nsPerTick * 1e-6);
            lastRtTraceGpuMs_    = static_cast<float>(static_cast<double>(ts[3] - ts[2]) * nsPerTick * 1e-6);
            rtGpuTimestampsValid_= true;
        }
        fr.timestampsArmed = false;
    }

    uint32_t imageIndex = 0;
    VkResult acqRes = vkAcquireNextImageKHR(
        dev, ctx_->swapchain(), UINT64_MAX, fr.imageAvailableSem, VK_NULL_HANDLE, &imageIndex);

    if (acqRes == VK_ERROR_OUT_OF_DATE_KHR) {
        onResize(ext.width, ext.height, uncappedBenchmark);
        return;
    }
    bool suboptimalSwapchain = (acqRes == VK_SUBOPTIMAL_KHR);
    if (acqRes != VK_SUCCESS && !suboptimalSwapchain) {
        return;
    }

    vkResetFences(dev, 1, &fr.inFlightFence);
    vkResetCommandBuffer(fr.cmd, 0);

    const bool useRtThisFrame = effectiveRtActive();
    if (useRtThisFrame != prevEffectiveRt_) {
        rtResetHistory_      = true;
        forceFullEnvRefresh_ = true;
        prevEffectiveRt_     = useRtThisFrame;
    }
    if (!useRtThisFrame) {
        rtGpuTimestampsValid_  = false;
        lastAsBuildGpuMs_      = 0.0f;
        lastRtTraceGpuMs_      = 0.0f;
        lastTlasInstanceCount_ = 0;
    }

    // ------------------------------------------------------------------------
    // Prepare Lighting, Cameras, Frustum-Culled Instances & All 4 Car Matrices
    // ------------------------------------------------------------------------
    const float aspect = static_cast<float>(ext.width) / static_cast<float>(std::max(1u, ext.height));
    const Vec3 sunDir  = Vec3(-0.66f, 0.31f, -0.68f).normalized();

    Mat4 mainView = camera.viewMatrix();
    Mat4 mainProj = camera.projMatrix(aspect);
    Mat4 mainVP   = mainProj * mainView;
    Mat4 invMainVP= mainVP.inverted();
    Frustum mainFrustum = Frustum::fromViewProj(mainVP);

    Mat4 shadowVP[3];
    Vec4 shadowSplits;
    computeCascadedShadowMatrices(camera, aspect, sunDir, shadowVP, shadowSplits);

    // Coplanar-grouped Wet Asphalt Planar Reflection Plane (active in raster mode)
    bool planarActive = false;
    Vec3 wetPlaneCtr(0.0f, 0.0f, 0.0f);
    Vec3 wetPlaneNrm(0.0f, 1.0f, 0.0f);
    if (!useRtThisFrame) {
        Vec3 camFwd = (camera.target() - camera.position()).normalized();
        int bestPatchIdx = -1;
        float bestScore  = -1e9f;
        const auto& patches = track.wetPatches();
        for (size_t i = 0; i < patches.size(); ++i) {
            const auto& wp = patches[i];
            Vec3 toP = wp.center - camera.position();
            float d  = toP.length();
            if (d < 185.0f && mainFrustum.intersectsSphere(wp.center, wp.radius)) {
                float fwdBias = (d > 1.0f) ? dot(toP / d, camFwd) : 1.0f;
                float score   = (190.0f - d) + fwdBias * 35.0f + wp.radius * 0.4f;
                if (score > bestScore) {
                    bestScore    = score;
                    bestPatchIdx = static_cast<int>(i);
                }
            }
        }
        if (bestPatchIdx >= 0) {
            const auto& anchor = patches[static_cast<size_t>(bestPatchIdx)];
            Vec3 sumCtr = anchor.center * anchor.radius;
            Vec3 sumNrm = anchor.normal * anchor.radius;
            float sumW  = anchor.radius;
            // Group nearby coplanar visible puddles into one coherent mirror plane!
            for (size_t i = 0; i < patches.size(); ++i) {
                if (static_cast<int>(i) == bestPatchIdx) continue;
                const auto& wp = patches[i];
                if ((wp.center - anchor.center).length() < 68.0f &&
                    dot(wp.normal, anchor.normal) > 0.985f &&
                    std::fabs(dot(anchor.normal, wp.center - anchor.center)) < 0.45f &&
                    mainFrustum.intersectsSphere(wp.center, wp.radius))
                {
                    sumCtr += wp.center * wp.radius;
                    sumNrm += wp.normal * wp.radius;
                    sumW   += wp.radius;
                }
            }
            wetPlaneCtr  = sumCtr * (1.0f / std::max(sumW, 1e-4f));
            wetPlaneNrm  = sumNrm.normalized(Vec3(0.0f, 1.0f, 0.0f));
            planarActive = true;
        }
    }

    Mat4 planarVP = mainVP;
    Vec4 planarClipPlane(0.0f, 0.0f, 0.0f, 0.0f);
    if (planarActive) {
        float planeD = -dot(wetPlaneNrm, wetPlaneCtr);
        if (dot(wetPlaneNrm, camera.position()) + planeD > 0.12f) {
            Mat4 reflMat    = Mat4::reflection(wetPlaneNrm, planeD);
            Mat4 mirrorView = mainView * reflMat;
            planarVP        = mainProj * mirrorView;
            planarClipPlane = Vec4(wetPlaneNrm, planeD - 0.04f);
        } else {
            planarActive = false;
        }
    }

    const Vec3 probeOrigin = focusCar.position + Vec3(0.0f, 0.88f, 0.0f);

    // Populate base GlobalFrameUBO template
    GlobalFrameUBOData baseUbo{};
    baseUbo.uView               = mainView;
    baseUbo.uProj               = mainProj;
    baseUbo.uViewProj           = mainVP;
    baseUbo.uInvViewProj        = invMainVP;
    for (int c = 0; c < 3; ++c) baseUbo.uShadowViewProj[c] = shadowVP[c];
    baseUbo.uShadowSplits       = shadowSplits;
    baseUbo.uPlanarReflViewProj = planarVP;
    baseUbo.uClipPlane          = Vec4(0.0f, 0.0f, 0.0f, 0.0f);

    baseUbo.uCameraPosTime      = Vec4(camera.position(), elapsedSeconds);
    baseUbo.uSunDirIntensity    = Vec4(sunDir, 4.4f);
    baseUbo.uSunColor           = Vec4(1.00f, 0.80f, 0.56f, planarActive ? 1.0f : 0.0f);
    baseUbo.uSkyAmbient         = Vec4(0.18f, 0.28f, 0.48f, static_cast<float>(kCubemapMipLevels));
    baseUbo.uGroundAmbient      = Vec4(0.14f, 0.12f, 0.10f, 0.0f);
    baseUbo.uFogColorParams     = Vec4(0.54f, 0.68f, 0.86f, 0.00052f);

    baseUbo.uActiveCarInfo[0]   = carCount;
    baseUbo.uActiveCarInfo[1]   = useRtThisFrame ? 1 : 0;
    baseUbo.uActiveCarInfo[2]   = focusCarIndex;
    baseUbo.uActiveCarInfo[3]   = 0;

    for (int c = 0; c < carCount; ++c) {
        const VehicleState& vc = renderCars[c];
        float cS = track.findNearestTrackS(vc.position);
        TrackSample cSmp = track.sampleAtS(cS);
        float cHl = lerpf(0.28f, 1.55f, saturate(cSmp.gallery * 1.2f));
        baseUbo.uCarPosBrake[c]     = Vec4(vc.position, vc.brakeAmount);
        baseUbo.uCarRightRev[c]     = Vec4(vc.rightDir(), vc.reverseLightsOn ? 1.0f : 0.0f);
        baseUbo.uCarFwdHeadlight[c] = Vec4(vc.forwardDir(), cHl);
    }

    Vec3 fFwd = focusCar.forwardDir();
    Vec3 hlL  = focusCar.position + focusCar.rotation.rotate(Vec3(-0.62f, -0.05f, -2.14f));
    Vec3 hlR  = focusCar.position + focusCar.rotation.rotate(Vec3( 0.62f, -0.05f, -2.14f));
    Vec3 hlAim= (fFwd - focusCar.upDir() * 0.085f).normalized();
    baseUbo.uHeadlightPosL      = Vec4(hlL, 62.0f);
    baseUbo.uHeadlightPosR      = Vec4(hlR, std::cos(34.0f * kDeg2Rad));
    baseUbo.uHeadlightDir       = Vec4(hlAim, std::cos(16.0f * kDeg2Rad));
    baseUbo.uProbeOriginRadius  = Vec4(probeOrigin, 18.0f);

    const auto& allLights = track.trackLights();
    struct ScoredLight { float d2; size_t idx; };
    std::vector<ScoredLight> scoredLights;
    scoredLights.reserve(allLights.size());
    for (size_t i = 0; i < allLights.size(); ++i) {
        scoredLights.push_back({(allLights[i].pos - focusCar.position).lengthSq(), i});
    }
    std::sort(scoredLights.begin(), scoredLights.end(), [](const ScoredLight& a, const ScoredLight& b) { return a.d2 < b.d2; });
    int numActiveLights = std::min(16, static_cast<int>(scoredLights.size()));
    baseUbo.uLightCounts[0] = numActiveLights;
    for (int i = 0; i < numActiveLights; ++i) {
        const auto& pl = allLights[scoredLights[i].idx];
        baseUbo.uPointLightPosRad[i] = Vec4(pl.pos, pl.radius);
        baseUbo.uPointLightColInt[i] = Vec4(pl.color, pl.intensity);
    }

    auto writeUboSlot = [&](uint32_t slot, const GlobalFrameUBOData& data) {
        std::memcpy(static_cast<uint8_t*>(fr.uboRing.mappedPtr) + slot * uboAlignedStride_,
                    &data, sizeof(GlobalFrameUBOData));
    };
    writeUboSlot(0, baseUbo);
    writeUboSlot(1, baseUbo);

    if (planarActive) {
        GlobalFrameUBOData reflUbo = baseUbo;
        float planeD = -dot(wetPlaneNrm, wetPlaneCtr);
        Mat4 reflMat = Mat4::reflection(wetPlaneNrm, planeD);
        reflUbo.uView            = mainView * reflMat;
        reflUbo.uViewProj        = planarVP;
        reflUbo.uInvViewProj     = planarVP.inverted();
        reflUbo.uClipPlane       = planarClipPlane;
        reflUbo.uCameraPosTime   = Vec4(reflMat.transformPoint(camera.position()), elapsedSeconds);
        reflUbo.uGroundAmbient.w = 1.0f;
        reflUbo.uActiveCarInfo[1]= 0;
        writeUboSlot(2, reflUbo);
    }

    const Vec3 cubeDirs[6] = {
        { 1.0f,  0.0f,  0.0f}, {-1.0f,  0.0f,  0.0f},
        { 0.0f,  1.0f,  0.0f}, { 0.0f, -1.0f,  0.0f},
        { 0.0f,  0.0f,  1.0f}, { 0.0f,  0.0f, -1.0f}
    };
    const Vec3 cubeUps[6] = {
        {0.0f, -1.0f,  0.0f}, {0.0f, -1.0f,  0.0f},
        {0.0f,  0.0f,  1.0f}, {0.0f,  0.0f, -1.0f},
        {0.0f, -1.0f,  0.0f}, {0.0f, -1.0f,  0.0f}
    };
    Mat4 cubeProj = Mat4::perspectiveVulkan(90.0f * kDeg2Rad, 1.0f, 0.35f, 2600.0f, false);
    Frustum cubeFrustums[6];
    for (uint32_t face = 0; face < 6; ++face) {
        GlobalFrameUBOData cubeUbo = baseUbo;
        cubeUbo.uView            = Mat4::lookAtRH(probeOrigin, probeOrigin + cubeDirs[face], cubeUps[face]);
        cubeUbo.uProj            = cubeProj;
        cubeUbo.uViewProj        = cubeProj * cubeUbo.uView;
        cubeUbo.uInvViewProj     = cubeUbo.uViewProj.inverted();
        cubeUbo.uCameraPosTime   = Vec4(probeOrigin, elapsedSeconds);
        cubeUbo.uGroundAmbient.w = 1.0f;
        cubeUbo.uActiveCarInfo[1]= 0;
        writeUboSlot(3u + face, cubeUbo);
        cubeFrustums[face] = Frustum::fromViewProj(cubeUbo.uViewProj);
    }

    // Build Frustum-Culled Foliage Instance Ranges (LOD0 < 155m, LOD1 >= 155m)
    struct InstRange { uint32_t firstInstance = 0; uint32_t count = 0; };
    InstRange floraLod0Ranges[static_cast<size_t>(FoliageType::Count)]{};
    InstRange floraLod1Ranges[static_cast<size_t>(FoliageType::Count)]{};
    uint32_t instWriteCursor = 0;
    auto* dstInstances = static_cast<InstanceData*>(fr.foliageInstanceBuf.mappedPtr);
    std::vector<InstanceData> tempLod1;
    tempLod1.reserve(1024);

    for (size_t f = 0; f < static_cast<size_t>(FoliageType::Count); ++f) {
        const auto& srcList = track.foliageInstances(static_cast<FoliageType>(f));
        tempLod1.clear();
        floraLod0Ranges[f].firstInstance = instWriteCursor;
        uint32_t c0 = 0;

        for (const auto& inst : srcList) {
            Vec3 pos(inst.world.c[3][0], inst.world.c[3][1] + 4.5f, inst.world.c[3][2]);
            float distSq = (pos - camera.position()).lengthSq();
            if (distSq > 95.0f * 95.0f && !mainFrustum.intersectsSphere(pos, 7.5f)) {
                continue;
            }
            if (distSq < 155.0f * 155.0f) {
                if (instWriteCursor < maxFoliageInstances_) {
                    dstInstances[instWriteCursor++] = inst;
                    ++c0;
                }
            } else if (distSq < 950.0f * 950.0f) {
                tempLod1.push_back(inst);
            }
        }
        floraLod0Ranges[f].count = c0;

        floraLod1Ranges[f].firstInstance = instWriteCursor;
        uint32_t c1 = 0;
        for (const auto& inst1 : tempLod1) {
            if (instWriteCursor < maxFoliageInstances_) {
                dstInstances[instWriteCursor++] = inst1;
                ++c1;
            }
        }
        floraLod1Ranges[f].count = c1;
    }

    uint32_t activeSkidQuads = effects.activeDecalQuadCount();
    if (activeSkidQuads > 0) {
        std::memcpy(fr.skidVertexBuf.mappedPtr,
                    effects.decalVertices().data(),
                    static_cast<size_t>(activeSkidQuads * 4) * sizeof(SkidDecalVertex));
    }

    uint32_t activeParticles = effects.activeParticleCount();
    if (activeParticles > 0) {
        std::memcpy(fr.particleInstanceBuf.mappedPtr,
                    effects.activeParticlesGPU().data(),
                    static_cast<size_t>(activeParticles) * sizeof(ParticleInstanceGPU));
    }

    // Precompute World Transforms for All Active Vehicles (1..4)
    struct CarTransformSet {
        size_t archIdx = 0;
        Mat4   bodyWorld;
        Mat4   steerWheelWorld;
        Mat4   wheelRotWorld[4];
        Mat4   caliperWorld[4];
    };
    CarTransformSet carXforms[RaceSession::kMaxCars]{};
    CarArchetype resolvedArchs[RaceSession::kMaxCars]{};

    for (int c = 0; c < carCount; ++c) {
        CarArchetype arch = overrideArchetypes
            ? overrideArchetypes[c]
            : ((c < session.carCount()) ? session.carEntry(c).archetype : static_cast<CarArchetype>(c % 4));
        resolvedArchs[c] = arch;
        size_t aIdx = std::min<size_t>(static_cast<size_t>(arch), carModelsGpu_.size() - 1);
        const CarGpuModel& cm = carModelsGpu_[aIdx];
        const VehicleState& vc = renderCars[c];

        CarTransformSet& xf = carXforms[c];
        xf.archIdx   = aIdx;
        xf.bodyWorld = Mat4::fromMat3Translation(vc.rotation.toMat3(), vc.position);
        Quat swRot   = Quat::fromAxisAngle(cm.steeringAxis, -vc.steerAngleRad * 6.2f);
        xf.steerWheelWorld = xf.bodyWorld
                           * Mat4::translation(cm.steeringPivot)
                           * Mat4::fromMat3Translation(swRot.toMat3(), Vec3(0, 0, 0));

        for (int i = 0; i < 4; ++i) {
            const WheelState& ws = vc.wheels[i];
            bool isLeft = (i == 0 || i == 2);
            Quat qSteer = Quat::fromAxisAngle(Vec3(0.0f, 1.0f, 0.0f), -ws.steerAngleRad);
            Quat qSide  = isLeft ? Quat::fromAxisAngle(Vec3(0.0f, 1.0f, 0.0f), kPi) : Quat::identity();
            float localSpin = isLeft ? ws.spinAngleRad : -ws.spinAngleRad;
            Quat qSpin  = Quat::fromAxisAngle(Vec3(1.0f, 0.0f, 0.0f), localSpin);

            Quat uprightQ  = vc.rotation * qSteer * qSide;
            Quat spinningQ = uprightQ * qSpin;
            xf.caliperWorld[i]  = Mat4::fromMat3Translation(uprightQ.toMat3(),  ws.worldWheelCenter);
            xf.wheelRotWorld[i] = Mat4::fromMat3Translation(spinningQ.toMat3(), ws.worldWheelCenter);
        }
    }

    // Populate Dynamic Per-Frame TLAS Instance & Metadata Buffers when Hardware RT is Active!
    uint32_t activeTlasInstances = 0;
    if (useRtThisFrame) {
        auto* dstTlasInst = static_cast<VkAccelerationStructureInstanceKHR*>(fr.tlasInstanceBuf.mappedPtr);
        auto* dstMeta     = static_cast<RtInstanceMeta*>(fr.rtInstanceMetaBuf.mappedPtr);

        auto pushTlasInst = [&](int blasIdx, const Mat4& worldMat, uint32_t carIdxPlusOne, uint32_t packedTint) {
            if (blasIdx < 0 || activeTlasInstances >= kMaxTlasInstances) return;
            const BlasEntry& b = rtBlasEntries_[static_cast<size_t>(blasIdx)];
            if (b.deviceAddress == 0) return;

            uint32_t slot = activeTlasInstances++;
            VkAccelerationStructureInstanceKHR inst{};
            inst.transform                              = toVkTransformMatrix(worldMat);
            inst.instanceCustomIndex                    = slot;
            inst.mask                                   = 0xFF;
            inst.instanceShaderBindingTableRecordOffset = 0;
            inst.flags                                  = VK_GEOMETRY_INSTANCE_TRIANGLE_FACING_CULL_DISABLE_BIT_KHR |
                                                          VK_GEOMETRY_INSTANCE_FORCE_OPAQUE_BIT_KHR;
            inst.accelerationStructureReference         = b.deviceAddress;
            dstTlasInst[slot] = inst;
            dstMeta[slot]     = {b.vertexOffset, b.indexOffset, carIdxPlusOne, packedTint};
        };

        // 1. All dynamic vehicles first (always included regardless of off-screen position!)
        for (int c = 0; c < carCount; ++c) {
            const CarTransformSet& xf = carXforms[c];
            const CarBlasSet& cb = rtCarBlas_[xf.archIdx];
            uint32_t carTag = static_cast<uint32_t>(c + 1);
            pushTlasInst(cb.bodyOpaqueIdx,   xf.bodyWorld, carTag, 0x00FFFFFFu);
            pushTlasInst(cb.bodyGlassIdx,    xf.bodyWorld, carTag, 0x00FFFFFFu);
            for (int w = 0; w < 4; ++w) {
                pushTlasInst(cb.wheelRotatingIdx, xf.wheelRotWorld[w], carTag, 0x00FFFFFFu);
                pushTlasInst(cb.brakeCaliperIdx,  xf.caliperWorld[w],  carTag, 0x00FFFFFFu);
            }
        }

        // 2. Static Track Sections, Start Arch/Buildings & Terrain Chunks
        const Mat4 ident = Mat4::identity();
        pushTlasInst(rtStartArchBlasIdx_, ident, 0u, 0x00FFFFFFu);
        for (int idx : rtTrackSectionBlasIdx_) {
            pushTlasInst(idx, ident, 0u, 0x00FFFFFFu);
        }
        for (int idx : rtTerrainChunkBlasIdx_) {
            pushTlasInst(idx, ident, 0u, 0x00FFFFFFu);
        }

        // 3. Instanced Foliage within 240 m of camera or focus car (including off-screen behind/beside!)
        for (size_t f = 0; f < static_cast<size_t>(FoliageType::Count); ++f) {
            int fBlas = rtFoliageBlasIdx_[f];
            if (fBlas < 0) continue;
            const auto& srcList = track.foliageInstances(static_cast<FoliageType>(f));
            for (const auto& inst : srcList) {
                if (activeTlasInstances >= kMaxTlasInstances) break;
                Vec3 pos(inst.world.c[3][0], inst.world.c[3][1], inst.world.c[3][2]);
                float dCamSq = (pos - camera.position()).lengthSq();
                float dCarSq = (pos - focusCar.position).lengthSq();
                if (std::min(dCamSq, dCarSq) <= 240.0f * 240.0f) {
                    pushTlasInst(fBlas, inst.world, 0u, packRgbTint8(Vec3(inst.colorTint.x, inst.colorTint.y, inst.colorTint.z)));
                }
            }
        }
        lastTlasInstanceCount_ = activeTlasInstances;
    }

    // Build & Upload Post-Tonemap English Vulkan HUD Batch
    buildHudBatch(ext.width, ext.height, track, session, renderCars, carCount, focusCarIndex, resolvedArchs, effects, telemetry);
    uint32_t uiVertCount = std::min<uint32_t>(64000u, static_cast<uint32_t>(uiBatch_.vertices().size()));
    uint32_t uiIdxCount  = std::min<uint32_t>(128000u, static_cast<uint32_t>(uiBatch_.indices().size()));
    if (uiVertCount > 0 && uiIdxCount > 0) {
        std::memcpy(fr.uiVertexBuf.mappedPtr, uiBatch_.vertices().data(), uiVertCount * sizeof(UiVertex));
        std::memcpy(fr.uiIndexBuf.mappedPtr,  uiBatch_.indices().data(),  uiIdxCount  * sizeof(uint32_t));
    }

    // ------------------------------------------------------------------------
    // Record Vulkan 1.3 Command Buffer
    // ------------------------------------------------------------------------
    VkCommandBuffer cmd = fr.cmd;
    VkCommandBufferBeginInfo beginInfo{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO, nullptr,
                                       VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT, nullptr};
    vkBeginCommandBuffer(cmd, &beginInfo);

    auto bindGlobalSlot = [&](uint32_t slot, bool isReflectionOrShadowPass) {
        uint32_t dynOffset = slot * uboAlignedStride_;
        VkDescriptorSet setToBind = isReflectionOrShadowPass
            ? reflGlobalSets_[currentFrameIdx_]
            : globalSets_[currentFrameIdx_];
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
                                scenePipeLayout_, 0, 1, &setToBind, 1, &dynOffset);
    };

    auto drawMesh = [&](const StaticGpuMesh& mesh, const Mat4& modelMat, float cascadeY = 0.0f, float carIndexZ = -1.0f) {
        if (mesh.indexCount == 0) return;
        ScenePushConstants pc{modelMat, Vec4(0.0f, cascadeY, carIndexZ, 1.0f)};
        vkCmdPushConstants(cmd, scenePipeLayout_, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                           0, sizeof(pc), &pc);
        VkDeviceSize off = 0;
        vkCmdBindVertexBuffers(cmd, 0, 1, &mesh.vbo.buffer, &off);
        vkCmdBindIndexBuffer(cmd, mesh.ibo.buffer, 0, VK_INDEX_TYPE_UINT32);
        vkCmdDrawIndexed(cmd, mesh.indexCount, 1, 0, 0, 0);
    };

    auto drawInstancedMesh = [&](const StaticGpuMesh& mesh, uint32_t firstInst, uint32_t instCount, float cascadeY = 0.0f) {
        if (mesh.indexCount == 0 || instCount == 0) return;
        ScenePushConstants pc{Mat4::identity(), Vec4(1.0f, cascadeY, -1.0f, 1.0f)};
        vkCmdPushConstants(cmd, scenePipeLayout_, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                           0, sizeof(pc), &pc);
        VkBuffer bufs[2] = {mesh.vbo.buffer, fr.foliageInstanceBuf.buffer};
        VkDeviceSize offs[2] = {0, 0};
        vkCmdBindVertexBuffers(cmd, 0, 2, bufs, offs);
        vkCmdBindIndexBuffer(cmd, mesh.ibo.buffer, 0, VK_INDEX_TYPE_UINT32);
        vkCmdDrawIndexed(cmd, mesh.indexCount, instCount, 0, 0, firstInst);
    };

    auto drawSingleCarOpaque = [&](int c, float cascadeIdx = 0.0f, bool includeOpaqueGlassForProbe = false) {
        const CarTransformSet& xf = carXforms[c];
        const CarGpuModel& cm     = carModelsGpu_[xf.archIdx];
        float cz = static_cast<float>(c);
        drawMesh(cm.bodyOpaque,    xf.bodyWorld,       cascadeIdx, cz);
        drawMesh(cm.steeringWheel, xf.steerWheelWorld, cascadeIdx, cz);
        if (includeOpaqueGlassForProbe) {
            drawMesh(cm.bodyGlass, xf.bodyWorld, cascadeIdx, cz);
        }
        for (int i = 0; i < 4; ++i) {
            drawMesh(cm.wheelRotating, xf.wheelRotWorld[i], cascadeIdx, cz);
            drawMesh(cm.brakeCaliper,  xf.caliperWorld[i],  cascadeIdx, cz);
        }
    };

    // ========================================================================
    // PASS 1: 3-Cascade Directional Sun Shadow Maps (All Active Cars!)
    // ========================================================================
    cmdImageBarrier(cmd, shadowCascadesImg_.image, VK_IMAGE_ASPECT_DEPTH_BIT,
                    VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
                    VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                    VK_ACCESS_2_SHADER_SAMPLED_READ_BIT,
                    VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT, VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT,
                    0, 1, 0, 3);

    bindGlobalSlot(1, true);
    for (int c = 0; c < 3; ++c) {
        Frustum cFrustum = Frustum::fromViewProj(shadowVP[c]);
        VkRenderingAttachmentInfo depthAtt{};
        depthAtt.sType       = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
        depthAtt.imageView   = shadowLayerViews_[c];
        depthAtt.imageLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
        depthAtt.loadOp      = VK_ATTACHMENT_LOAD_OP_CLEAR;
        depthAtt.storeOp     = VK_ATTACHMENT_STORE_OP_STORE;
        depthAtt.clearValue.depthStencil = {1.0f, 0};

        VkRenderingInfo ri{};
        ri.sType            = VK_STRUCTURE_TYPE_RENDERING_INFO;
        ri.renderArea       = {{0, 0}, {settings_.shadowMapSize, settings_.shadowMapSize}};
        ri.layerCount       = 1;
        ri.pDepthAttachment = &depthAtt;

        vkCmdBeginRendering(cmd, &ri);
        VkViewport vp{0.0f, 0.0f, static_cast<float>(settings_.shadowMapSize), static_cast<float>(settings_.shadowMapSize), 0.0f, 1.0f};
        VkRect2D sc{{0, 0}, {settings_.shadowMapSize, settings_.shadowMapSize}};
        vkCmdSetViewport(cmd, 0, 1, &vp);
        vkCmdSetScissor(cmd, 0, 1, &sc);

        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, shadowPipe_);
        vkCmdSetDepthBias(cmd, 1.35f, 0.0f, 2.15f);

        float cf = static_cast<float>(c);
        for (const auto& sec : trackSectionsGpu_) {
            if (!cFrustum.intersectsAABB(sec.bounds)) continue;
            drawMesh((c < 2) ? sec.lod0 : sec.lod1, Mat4::identity(), cf);
        }
        if (cFrustum.intersectsAABB(startArchGpu_.bounds)) {
            drawMesh(startArchGpu_, Mat4::identity(), cf);
        }
        if (c >= 1) {
            for (const auto& tc : terrainChunksGpu_) {
                if (cFrustum.intersectsAABB(tc.bounds)) drawMesh(tc.lod1, Mat4::identity(), cf);
            }
        }
        for (int carIdx = 0; carIdx < carCount; ++carIdx) {
            if (cFrustum.intersectsSphere(renderCars[carIdx].position, 3.2f)) {
                drawSingleCarOpaque(carIdx, cf, false);
            }
        }

        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, shadowInstPipe_);
        vkCmdSetDepthBias(cmd, 1.35f, 0.0f, 2.15f);
        for (size_t f = 0; f < static_cast<size_t>(FoliageType::Count); ++f) {
            drawInstancedMesh(foliagePrototypesGpu_[f].lod1, floraLod0Ranges[f].firstInstance, floraLod0Ranges[f].count, cf);
            if (c >= 1) {
                drawInstancedMesh(foliagePrototypesGpu_[f].lod1, floraLod1Ranges[f].firstInstance, floraLod1Ranges[f].count, cf);
            }
        }
        vkCmdEndRendering(cmd);
    }

    cmdImageBarrier(cmd, shadowCascadesImg_.image, VK_IMAGE_ASPECT_DEPTH_BIT,
                    VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                    VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT, VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT,
                    VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                    VK_ACCESS_2_SHADER_SAMPLED_READ_BIT,
                    0, 1, 0, 3);

    // ========================================================================
    // PASS 2: Dynamic Car Environment Cubemap
    //         Includes rival cars & nearby props; strictly excludes owner car & HUD!
    // ========================================================================
    int faceMask = 0;
    if (forceFullEnvRefresh_) {
        faceMask = 0x3F;
        nextCubemapFaceCursor_ = 0;
    } else {
        int budget = useRtThisFrame ? 1 : std::clamp(settings_.cubemapFacesPerFrame, 1, 6);
        for (int k = 0; k < budget; ++k) {
            faceMask |= (1 << ((nextCubemapFaceCursor_ + k) % 6));
        }
        nextCubemapFaceCursor_ = (nextCubemapFaceCursor_ + budget) % 6;
    }

    cmdImageBarrier(cmd, carEnvDepthImg_.image, VK_IMAGE_ASPECT_DEPTH_BIT,
                    VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
                    VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT, 0,
                    VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT, VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT);

    for (uint32_t face = 0; face < 6; ++face) {
        if ((faceMask & (1 << face)) == 0) continue;

        cmdImageBarrier(cmd, carEnvCubeImg_.image, VK_IMAGE_ASPECT_COLOR_BIT,
                        VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
                        VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT,
                        VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,
                        0, 1, face, 1);

        VkRenderingAttachmentInfo colorAtt{};
        colorAtt.sType       = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
        colorAtt.imageView   = carEnvFaceViews_[face];
        colorAtt.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
        colorAtt.loadOp      = VK_ATTACHMENT_LOAD_OP_CLEAR;
        colorAtt.storeOp     = VK_ATTACHMENT_STORE_OP_STORE;
        colorAtt.clearValue.color = {{0.35f, 0.50f, 0.75f, 1.0f}};

        VkRenderingAttachmentInfo depthAtt{};
        depthAtt.sType       = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
        depthAtt.imageView   = carEnvDepthImg_.view;
        depthAtt.imageLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
        depthAtt.loadOp      = VK_ATTACHMENT_LOAD_OP_CLEAR;
        depthAtt.storeOp     = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        depthAtt.clearValue.depthStencil = {1.0f, 0};

        VkRenderingInfo ri{};
        ri.sType                = VK_STRUCTURE_TYPE_RENDERING_INFO;
        ri.renderArea           = {{0, 0}, {kCubemapSize, kCubemapSize}};
        ri.layerCount           = 1;
        ri.colorAttachmentCount = 1;
        ri.pColorAttachments    = &colorAtt;
        ri.pDepthAttachment     = &depthAtt;

        vkCmdBeginRendering(cmd, &ri);
        VkViewport vp{0.0f, 0.0f, static_cast<float>(kCubemapSize), static_cast<float>(kCubemapSize), 0.0f, 1.0f};
        VkRect2D sc{{0, 0}, {kCubemapSize, kCubemapSize}};
        vkCmdSetViewport(cmd, 0, 1, &vp);
        vkCmdSetScissor(cmd, 0, 1, &sc);

        bindGlobalSlot(3u + face, true);
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, sceneReflPipe_);

        for (const auto& sec : trackSectionsGpu_) {
            if (!cubeFrustums[face].intersectsAABB(sec.bounds)) continue;
            float dSec = (sec.bounds.center() - probeOrigin).length();
            drawMesh((dSec < 110.0f) ? sec.lod0 : sec.lod1, Mat4::identity());
        }
        if (cubeFrustums[face].intersectsAABB(startArchGpu_.bounds)) {
            drawMesh(startArchGpu_, Mat4::identity());
        }
        for (const auto& tc : terrainChunksGpu_) {
            if (cubeFrustums[face].intersectsAABB(tc.bounds)) drawMesh(tc.lod1, Mat4::identity());
        }

        // Reflect rival cars in the probe while strictly excluding owner car (focusCarIndex)!
        for (int carIdx = 0; carIdx < carCount; ++carIdx) {
            if (carIdx == focusCarIndex) continue;
            if ((renderCars[carIdx].position - probeOrigin).lengthSq() < 120.0f * 120.0f &&
                cubeFrustums[face].intersectsSphere(renderCars[carIdx].position, 3.0f))
            {
                drawSingleCarOpaque(carIdx, 0.0f, true);
            }
        }

        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, sceneReflInstPipe_);
        for (size_t f = 0; f < static_cast<size_t>(FoliageType::Count); ++f) {
            drawInstancedMesh(foliagePrototypesGpu_[f].lod1, floraLod0Ranges[f].firstInstance, floraLod0Ranges[f].count);
        }

        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, seaReflPipe_);
        drawMesh(seaGpu_, Mat4::identity());

        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, skyReflPipe_);
        vkCmdDraw(cmd, 3, 1, 0, 0);

        vkCmdEndRendering(cmd);

        cmdImageBarrier(cmd, carEnvCubeImg_.image, VK_IMAGE_ASPECT_COLOR_BIT,
                        VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                        VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,
                        VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
                        VK_ACCESS_2_SHADER_SAMPLED_READ_BIT,
                        0, 1, face, 1);
    }

    cmdImageBarrier(cmd, carEnvCubeImg_.image, VK_IMAGE_ASPECT_COLOR_BIT,
                    VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_IMAGE_LAYOUT_GENERAL,
                    VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT,
                    VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                    1, kCubemapMipLevels - 1, 0, 6);

    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, prefilterCompPipe_);
    for (uint32_t mip = 1; mip < kCubemapMipLevels; ++mip) {
        uint32_t mipSize = std::max(1u, kCubemapSize >> mip);
        float rough = static_cast<float>(mip) / static_cast<float>(kCubemapMipLevels - 1);
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                                prefilterPipeLayout_, 0, 1, &prefilterSets_[mip - 1], 0, nullptr);
        PrefilterPushConstants ppc{rough, 0.0f, static_cast<int32_t>(mipSize), faceMask};
        vkCmdPushConstants(cmd, prefilterPipeLayout_, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(ppc), &ppc);
        uint32_t groups = (mipSize + 7u) / 8u;
        vkCmdDispatch(cmd, groups, groups, 6);
    }

    cmdImageBarrier(cmd, carEnvCubeImg_.image, VK_IMAGE_ASPECT_COLOR_BIT,
                    VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                    VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                    VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT,
                    1, kCubemapMipLevels - 1, 0, 6);

    // ========================================================================
    // PASS 3: Coplanar-Grouped Wet Asphalt Planar Reflection (Raster Mode Only)
    //         Includes ALL 4 active cars + nearby LOD0 track geometry!
    // ========================================================================
    if (planarActive) {
        Frustum planarFrustum = Frustum::fromViewProj(planarVP);

        cmdImageBarrier(cmd, planarReflColorImg_.image, VK_IMAGE_ASPECT_COLOR_BIT,
                        VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
                        VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT,
                        VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
        cmdImageBarrier(cmd, planarReflDepthImg_.image, VK_IMAGE_ASPECT_DEPTH_BIT,
                        VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
                        VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT, 0,
                        VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT, VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT);

        VkRenderingAttachmentInfo colorAtt{};
        colorAtt.sType       = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
        colorAtt.imageView   = planarReflColorImg_.view;
        colorAtt.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
        colorAtt.loadOp      = VK_ATTACHMENT_LOAD_OP_CLEAR;
        colorAtt.storeOp     = VK_ATTACHMENT_STORE_OP_STORE;
        colorAtt.clearValue.color = {{0.35f, 0.50f, 0.75f, 1.0f}};

        VkRenderingAttachmentInfo depthAtt{};
        depthAtt.sType       = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
        depthAtt.imageView   = planarReflDepthImg_.view;
        depthAtt.imageLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
        depthAtt.loadOp      = VK_ATTACHMENT_LOAD_OP_CLEAR;
        depthAtt.storeOp     = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        depthAtt.clearValue.depthStencil = {1.0f, 0};

        VkRenderingInfo ri{};
        ri.sType                = VK_STRUCTURE_TYPE_RENDERING_INFO;
        ri.renderArea           = {{0, 0}, {planarReflColorImg_.width, planarReflColorImg_.height}};
        ri.layerCount           = 1;
        ri.colorAttachmentCount = 1;
        ri.pColorAttachments    = &colorAtt;
        ri.pDepthAttachment     = &depthAtt;

        vkCmdBeginRendering(cmd, &ri);
        VkViewport vp{0.0f, 0.0f, static_cast<float>(planarReflColorImg_.width), static_cast<float>(planarReflColorImg_.height), 0.0f, 1.0f};
        VkRect2D sc{{0, 0}, {planarReflColorImg_.width, planarReflColorImg_.height}};
        vkCmdSetViewport(cmd, 0, 1, &vp);
        vkCmdSetScissor(cmd, 0, 1, &sc);

        bindGlobalSlot(2, true);
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, sceneReflPipe_);
        for (const auto& sec : trackSectionsGpu_) {
            if (!planarFrustum.intersectsAABB(sec.bounds)) continue;
            float dSec = (sec.bounds.center() - camera.position()).length();
            drawMesh((dSec < 120.0f) ? sec.lod0 : sec.lod1, Mat4::identity());
        }
        if (planarFrustum.intersectsAABB(startArchGpu_.bounds)) drawMesh(startArchGpu_, Mat4::identity());
        for (const auto& tc : terrainChunksGpu_) {
            if (planarFrustum.intersectsAABB(tc.bounds)) drawMesh(tc.lod1, Mat4::identity());
        }

        // Render ALL active cars into wet asphalt planar reflections!
        for (int carIdx = 0; carIdx < carCount; ++carIdx) {
            drawSingleCarOpaque(carIdx, 0.0f, true);
        }

        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, sceneReflInstPipe_);
        for (size_t f = 0; f < static_cast<size_t>(FoliageType::Count); ++f) {
            drawInstancedMesh(foliagePrototypesGpu_[f].lod1, floraLod0Ranges[f].firstInstance, floraLod0Ranges[f].count);
        }

        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, skyReflPipe_);
        vkCmdDraw(cmd, 3, 1, 0, 0);

        vkCmdEndRendering(cmd);

        cmdImageBarrier(cmd, planarReflColorImg_.image, VK_IMAGE_ASPECT_COLOR_BIT,
                        VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                        VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,
                        VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    }

    // ========================================================================
    // PASS 4: Main Linear HDR 4x MSAA Scene Pass (+ HDR, ReflGuide & Depth Resolve!)
    // ========================================================================
    const bool useMsaa = (ctx_->msaaSamples() > VK_SAMPLE_COUNT_1_BIT);
    if (useMsaa) {
        cmdImageBarrier(cmd, msaaColorImg_.image, VK_IMAGE_ASPECT_COLOR_BIT,
                        VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
                        VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT, 0,
                        VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
        cmdImageBarrier(cmd, msaaReflGuideImg_.image, VK_IMAGE_ASPECT_COLOR_BIT,
                        VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
                        VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT, 0,
                        VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
        cmdImageBarrier(cmd, msaaDepthImg_.image, VK_IMAGE_ASPECT_DEPTH_BIT,
                        VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
                        VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT, 0,
                        VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT, VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT);
    }
    cmdImageBarrier(cmd, hdrResolvedImg_.image, VK_IMAGE_ASPECT_COLOR_BIT,
                    VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
                    VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT | VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                    VK_ACCESS_2_SHADER_SAMPLED_READ_BIT,
                    VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
    cmdImageBarrier(cmd, reflGuideResolvedImg_.image, VK_IMAGE_ASPECT_COLOR_BIT,
                    VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
                    VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                    VK_ACCESS_2_SHADER_SAMPLED_READ_BIT,
                    VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);
    cmdImageBarrier(cmd, depthResolvedImg_.image, VK_IMAGE_ASPECT_DEPTH_BIT,
                    VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
                    VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT,
                    VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
                    VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT);

    {
        VkRenderingAttachmentInfo colorAtts[2]{};
        colorAtts[0].sType       = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
        colorAtts[0].imageView   = useMsaa ? msaaColorImg_.view : hdrResolvedImg_.view;
        colorAtts[0].imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
        colorAtts[0].loadOp      = VK_ATTACHMENT_LOAD_OP_CLEAR;
        colorAtts[0].storeOp     = useMsaa ? VK_ATTACHMENT_STORE_OP_DONT_CARE : VK_ATTACHMENT_STORE_OP_STORE;
        colorAtts[0].clearValue.color = {{0.20f, 0.35f, 0.62f, 1.0f}};
        if (useMsaa) {
            colorAtts[0].resolveMode        = VK_RESOLVE_MODE_AVERAGE_BIT;
            colorAtts[0].resolveImageView   = hdrResolvedImg_.view;
            colorAtts[0].resolveImageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
        }

        colorAtts[1].sType       = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
        colorAtts[1].imageView   = useMsaa ? msaaReflGuideImg_.view : reflGuideResolvedImg_.view;
        colorAtts[1].imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
        colorAtts[1].loadOp      = VK_ATTACHMENT_LOAD_OP_CLEAR;
        colorAtts[1].storeOp     = useMsaa ? VK_ATTACHMENT_STORE_OP_DONT_CARE : VK_ATTACHMENT_STORE_OP_STORE;
        colorAtts[1].clearValue.color = {{0.0f, 0.0f, 0.0f, 0.0f}};
        if (useMsaa) {
            colorAtts[1].resolveMode        = VK_RESOLVE_MODE_AVERAGE_BIT;
            colorAtts[1].resolveImageView   = reflGuideResolvedImg_.view;
            colorAtts[1].resolveImageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
        }

        VkRenderingAttachmentInfo depthAtt{};
        depthAtt.sType       = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
        depthAtt.imageView   = useMsaa ? msaaDepthImg_.view : depthResolvedImg_.view;
        depthAtt.imageLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
        depthAtt.loadOp      = VK_ATTACHMENT_LOAD_OP_CLEAR;
        depthAtt.storeOp     = useMsaa ? VK_ATTACHMENT_STORE_OP_DONT_CARE : VK_ATTACHMENT_STORE_OP_STORE;
        depthAtt.clearValue.depthStencil = {1.0f, 0};
        if (useMsaa) {
            depthAtt.resolveMode        = ctx_->depthResolveMode();
            depthAtt.resolveImageView   = depthResolvedImg_.view;
            depthAtt.resolveImageLayout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
        }

        VkRenderingInfo ri{};
        ri.sType                = VK_STRUCTURE_TYPE_RENDERING_INFO;
        ri.renderArea           = {{0, 0}, ext};
        ri.layerCount           = 1;
        ri.colorAttachmentCount = 2;
        ri.pColorAttachments    = colorAtts;
        ri.pDepthAttachment     = &depthAtt;

        vkCmdBeginRendering(cmd, &ri);
        VkViewport vp{0.0f, 0.0f, static_cast<float>(ext.width), static_cast<float>(ext.height), 0.0f, 1.0f};
        VkRect2D sc{{0, 0}, ext};
        vkCmdSetViewport(cmd, 0, 1, &vp);
        vkCmdSetScissor(cmd, 0, 1, &sc);

        bindGlobalSlot(0, false);

        // 4.1 Frustum-culled Track Sections, Start Arch, Terrain & All Active Vehicles
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, sceneMainPipe_);
        for (const auto& sec : trackSectionsGpu_) {
            if (!mainFrustum.intersectsAABB(sec.bounds)) continue;
            float dSec = (sec.bounds.center() - camera.position()).length();
            drawMesh((dSec < 175.0f) ? sec.lod0 : sec.lod1, Mat4::identity());
        }
        if (mainFrustum.intersectsAABB(startArchGpu_.bounds)) {
            drawMesh(startArchGpu_, Mat4::identity());
        }
        for (const auto& tc : terrainChunksGpu_) {
            if (!mainFrustum.intersectsAABB(tc.bounds)) continue;
            float dChunk = (tc.bounds.center() - camera.position()).length();
            drawMesh((dChunk < 380.0f) ? tc.lod0 : tc.lod1, Mat4::identity());
        }

        for (int carIdx = 0; carIdx < carCount; ++carIdx) {
            if (mainFrustum.intersectsSphere(renderCars[carIdx].position, 3.2f)) {
                drawSingleCarOpaque(carIdx, 0.0f, false);
            }
        }

        // 4.2 Frustum-culled Instanced Coastal Pines, Cypresses & Scrub
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, sceneMainInstPipe_);
        for (size_t f = 0; f < static_cast<size_t>(FoliageType::Count); ++f) {
            drawInstancedMesh(foliagePrototypesGpu_[f].lod0, floraLod0Ranges[f].firstInstance, floraLod0Ranges[f].count);
            drawInstancedMesh(foliagePrototypesGpu_[f].lod1, floraLod1Ranges[f].firstInstance, floraLod1Ranges[f].count);
        }

        // 4.3 Animated Coastal Sea
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, seaMainPipe_);
        if (mainFrustum.intersectsAABB(seaGpu_.bounds)) {
            drawMesh(seaGpu_, Mat4::identity());
        }

        // 4.4 Procedural Golden-Hour Sky, Sun Disc & C2 Clouds
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, skyMainPipe_);
        vkCmdDraw(cmd, 3, 1, 0, 0);

        // 4.5 Projected Lit & Shadowed Tire Skid + Drying Wet Trail Decals
        if (activeSkidQuads > 0) {
            vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, decalMainPipe_);
            vkCmdSetDepthBias(cmd, -1.6f, 0.0f, -1.8f);
            VkDeviceSize off = 0;
            vkCmdBindVertexBuffers(cmd, 0, 1, &fr.skidVertexBuf.buffer, &off);
            vkCmdBindIndexBuffer(cmd, skidStaticIbo_.buffer, 0, VK_INDEX_TYPE_UINT32);
            vkCmdDrawIndexed(cmd, activeSkidQuads * 6u, 1, 0, 0, 0);
        }

        // 4.6 Translucent Tinted Cabin Glass for All Active Cars (writes glass depth & reflection guide!)
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, glassMainPipe_);
        for (int carIdx = 0; carIdx < carCount; ++carIdx) {
            if (mainFrustum.intersectsSphere(renderCars[carIdx].position, 3.2f)) {
                const CarTransformSet& xf = carXforms[carIdx];
                drawMesh(carModelsGpu_[xf.archIdx].bodyGlass, xf.bodyWorld, 0.0f, static_cast<float>(carIdx));
            }
        }

        // 4.7 Depth-Tested Instanced Particles (3-Layer Water Spray, Wake Rings, Smoke, Dust, Sparks)
        if (activeParticles > 0) {
            vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, particleMainPipe_);
            VkDeviceSize off = 0;
            vkCmdBindVertexBuffers(cmd, 0, 1, &fr.particleInstanceBuf.buffer, &off);
            vkCmdDraw(cmd, 6, activeParticles, 0, 0);
        }

        vkCmdEndRendering(cmd);
    }

    cmdImageBarrier(cmd, reflGuideResolvedImg_.image, VK_IMAGE_ASPECT_COLOR_BIT,
                    VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                    VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,
                    VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    cmdImageBarrier(cmd, depthResolvedImg_.image, VK_IMAGE_ASPECT_DEPTH_BIT,
                    VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                    VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT, VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT,
                    VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);

    // ========================================================================
    // PASS 4b: [OPTIONAL] Dynamic TLAS Update + Inline KHR Ray Query Reflections
    //          + Bilateral/Temporal Reconstruction & Energy-Conserving Composite
    // ========================================================================
    if (useRtThisFrame && activeTlasInstances > 0) {
        const RtDispatchTable& rt = ctx_->rtProcs();
        const bool recordTs = (fr.timestampPool != VK_NULL_HANDLE);
        if (recordTs) {
            vkCmdResetQueryPool(cmd, fr.timestampPool, 0, 4);
        }

        // Ensure host writes to tlasInstanceBuf & rtInstanceMetaBuf are visible to AS build & compute
        cmdMemoryBarrier(cmd,
                         VK_PIPELINE_STAGE_2_HOST_BIT, VK_ACCESS_2_HOST_WRITE_BIT,
                         VK_PIPELINE_STAGE_2_ACCELERATION_STRUCTURE_BUILD_BIT_KHR | VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                         VK_ACCESS_2_ACCELERATION_STRUCTURE_READ_BIT_KHR | VK_ACCESS_2_SHADER_STORAGE_READ_BIT);

        if (recordTs) {
            vkCmdWriteTimestamp2(cmd, VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT, fr.timestampPool, 0);
        }

        VkAccelerationStructureGeometryKHR tlasGeom{};
        tlasGeom.sType                                 = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR;
        tlasGeom.geometryType                          = VK_GEOMETRY_TYPE_INSTANCES_KHR;
        tlasGeom.flags                                 = VK_GEOMETRY_OPAQUE_BIT_KHR;
        tlasGeom.geometry.instances.sType              = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_INSTANCES_DATA_KHR;
        tlasGeom.geometry.instances.arrayOfPointers    = VK_FALSE;
        tlasGeom.geometry.instances.data.deviceAddress = fr.tlasInstanceBuf.deviceAddress;

        VkAccelerationStructureBuildGeometryInfoKHR tlasBuild{};
        tlasBuild.sType                     = VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR;
        tlasBuild.type                      = VK_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL_KHR;
        tlasBuild.flags                     = VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_TRACE_BIT_KHR;
        tlasBuild.mode                      = VK_BUILD_ACCELERATION_STRUCTURE_MODE_BUILD_KHR;
        tlasBuild.dstAccelerationStructure  = fr.tlas;
        tlasBuild.geometryCount             = 1;
        tlasBuild.pGeometries               = &tlasGeom;
        tlasBuild.scratchData.deviceAddress = fr.tlasScratchBuf.deviceAddress;

        VkAccelerationStructureBuildRangeInfoKHR tlasRange{};
        tlasRange.primitiveCount = activeTlasInstances;
        const VkAccelerationStructureBuildRangeInfoKHR* pTlasRange = &tlasRange;
        rt.cmdBuildAccelerationStructures(cmd, 1, &tlasBuild, &pTlasRange);

        if (recordTs) {
            vkCmdWriteTimestamp2(cmd, VK_PIPELINE_STAGE_2_ACCELERATION_STRUCTURE_BUILD_BIT_KHR, fr.timestampPool, 1);
        }

        // Barrier: TLAS build -> Ray Query compute + prepare half-res output image
        cmdMemoryBarrier(cmd,
                         VK_PIPELINE_STAGE_2_ACCELERATION_STRUCTURE_BUILD_BIT_KHR,
                         VK_ACCESS_2_ACCELERATION_STRUCTURE_WRITE_BIT_KHR,
                         VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                         VK_ACCESS_2_ACCELERATION_STRUCTURE_READ_BIT_KHR);
        cmdImageBarrier(cmd, rtRawHalfImg_.image, VK_IMAGE_ASPECT_COLOR_BIT,
                        VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_IMAGE_LAYOUT_GENERAL,
                        VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT,
                        VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);

        if (recordTs) {
            vkCmdWriteTimestamp2(cmd, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, fr.timestampPool, 2);
        }

        // 4b.1 Half-res Inline Ray Query Trace & Full Hit Material Shading
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, rtTraceCompPipe_);
        VkDescriptorSet traceSets[2] = {globalSets_[currentFrameIdx_], fr.rtTraceSet};
        uint32_t mainUboOff = 0u; // Slot 0 = Main Camera UBO
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                                rtTracePipeLayout_, 0, 2, traceSets, 1, &mainUboOff);

        RtTracePushConstants tpc{};
        tpc.resParams[0] = static_cast<int32_t>(ext.width);
        tpc.resParams[1] = static_cast<int32_t>(ext.height);
        tpc.resParams[2] = static_cast<int32_t>(rtRawHalfImg_.width);
        tpc.resParams[3] = static_cast<int32_t>(rtRawHalfImg_.height);
        tpc.frameInfo[0] = rtFrameCounter_++;
        tpc.frameInfo[1] = 280u;
        vkCmdPushConstants(cmd, rtTracePipeLayout_, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(tpc), &tpc);
        vkCmdDispatch(cmd, (rtRawHalfImg_.width + 7u) / 8u, (rtRawHalfImg_.height + 7u) / 8u, 1);

        // Transition rtRawHalfImg_ -> SAMPLED, hdrResolvedImg_ -> GENERAL (read/write), rtHistory[next] -> GENERAL
        const uint32_t prevHist = rtHistoryParity_ & 1u;
        const uint32_t nextHist = 1u - prevHist;

        cmdImageBarrier(cmd, rtRawHalfImg_.image, VK_IMAGE_ASPECT_COLOR_BIT,
                        VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                        VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                        VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
        cmdImageBarrier(cmd, hdrResolvedImg_.image, VK_IMAGE_ASPECT_COLOR_BIT,
                        VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, VK_IMAGE_LAYOUT_GENERAL,
                        VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,
                        VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
                        VK_ACCESS_2_SHADER_STORAGE_READ_BIT | VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);
        cmdImageBarrier(cmd, rtHistoryImgs_[nextHist].image, VK_IMAGE_ASPECT_COLOR_BIT,
                        VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_IMAGE_LAYOUT_GENERAL,
                        VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT,
                        VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);

        // 4b.2 Full-res Depth/Normal-Aware Bilateral Reconstruction + Temporal Reprojection + HDR Composite
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, rtReconstructCompPipe_);
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                                rtReconstructPipeLayout_, 0, 1, &rtReconstructSets_[prevHist], 0, nullptr);

        RtReconstructPushConstants rpc{};
        rpc.invViewProj    = invMainVP;
        rpc.prevViewProj   = rtResetHistory_ ? mainVP : prevMainVP_;
        rpc.camPosAndReset = Vec4(camera.position(), rtResetHistory_ ? 1.0f : 0.0f);
        rpc.resParams[0]   = static_cast<int32_t>(ext.width);
        rpc.resParams[1]   = static_cast<int32_t>(ext.height);
        rpc.resParams[2]   = static_cast<int32_t>(rtRawHalfImg_.width);
        rpc.resParams[3]   = static_cast<int32_t>(rtRawHalfImg_.height);
        vkCmdPushConstants(cmd, rtReconstructPipeLayout_, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(rpc), &rpc);
        vkCmdDispatch(cmd, (ext.width + 7u) / 8u, (ext.height + 7u) / 8u, 1);

        if (recordTs) {
            vkCmdWriteTimestamp2(cmd, VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, fr.timestampPool, 3);
            fr.timestampsArmed = true;
        }

        cmdImageBarrier(cmd, rtHistoryImgs_[nextHist].image, VK_IMAGE_ASPECT_COLOR_BIT,
                        VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                        VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                        VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
        cmdImageBarrier(cmd, hdrResolvedImg_.image, VK_IMAGE_ASPECT_COLOR_BIT,
                        VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                        VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                        VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
                        VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);

        rtHistoryParity_ ^= 1u;
        rtResetHistory_   = false;
        prevMainVP_       = mainVP;
    } else {
        cmdImageBarrier(cmd, hdrResolvedImg_.image, VK_IMAGE_ASPECT_COLOR_BIT,
                        VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                        VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,
                        VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
                        VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
        prevMainVP_ = mainVP;
    }

    // ========================================================================
    // PASS 5: GPU Auto-Exposure + 16-Tap Depth Sun Occlusion (0 CPU Readback!)
    // ========================================================================
    Vec4 sunWorldPos(camera.position() + sunDir * 1000.0f, 1.0f);
    Vec4 sunClip = mainVP * sunWorldPos;
    Vec2 sunScreenUV(-10.0f, -10.0f);
    float sunInFront = (sunClip.w > 0.01f) ? 1.0f : -1.0f;
    if (sunClip.w > 0.01f) {
        sunScreenUV.x = (sunClip.x / sunClip.w) * 0.5f + 0.5f;
        sunScreenUV.y = (sunClip.y / sunClip.w) * 0.5f + 0.5f;
    }

    {
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, exposureCompPipe_);
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                                exposurePipeLayout_, 0, 1, &exposureSet_, 0, nullptr);
        ExposurePushConstants epc{};
        epc.sunScreenParams = Vec4(sunScreenUV.x, sunScreenUV.y, sunInFront, 0.024f);
        epc.timeParams      = Vec4(dt, aspect, forceFullEnvRefresh_ ? 1.0f : 0.0f, 0.42f);
        vkCmdPushConstants(cmd, exposurePipeLayout_, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(epc), &epc);
        vkCmdDispatch(cmd, 1, 1, 1);

        cmdMemoryBarrier(cmd,
                         VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                         VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_READ_BIT);
    }

    forceFullEnvRefresh_ = false;

    // ========================================================================
    // PASS 6: Multi-Scale HDR Soft-Knee Bloom Pyramid (1/2 -> 1/4 -> 1/8)
    // ========================================================================
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, bloomCompPipe_);
    for (int b = 0; b < 3; ++b) {
        cmdImageBarrier(cmd, bloomImgs_[b].image, VK_IMAGE_ASPECT_COLOR_BIT,
                        VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_IMAGE_LAYOUT_GENERAL,
                        VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT, VK_ACCESS_2_SHADER_SAMPLED_READ_BIT,
                        VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT);

        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE,
                                bloomPipeLayout_, 0, 1, &bloomSets_[b], 0, nullptr);
        BloomPushConstants bpc{
            static_cast<int32_t>(bloomImgs_[b].width),
            static_cast<int32_t>(bloomImgs_[b].height),
            (b == 0) ? 0 : ((b == 1) ? 1 : 2),
            2.15f
        };
        vkCmdPushConstants(cmd, bloomPipeLayout_, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(bpc), &bpc);
        vkCmdDispatch(cmd, (bloomImgs_[b].width + 7u) / 8u, (bloomImgs_[b].height + 7u) / 8u, 1);

        cmdImageBarrier(cmd, bloomImgs_[b].image, VK_IMAGE_ASPECT_COLOR_BIT,
                        VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                        VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT, VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT,
                        VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
                        VK_ACCESS_2_SHADER_SAMPLED_READ_BIT);
    }

    // ========================================================================
    // PASS 7: Swapchain Final Pass (Post-Process Composite + Sharp English HUD)
    // ========================================================================
    VkImage swapImg = ctx_->swapchainImage(imageIndex);
    cmdImageBarrier(cmd, swapImg, VK_IMAGE_ASPECT_COLOR_BIT,
                    VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
                    VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT, 0,
                    VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT);

    {
        VkRenderingAttachmentInfo swapAtt{};
        swapAtt.sType       = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO;
        swapAtt.imageView   = ctx_->swapchainImageView(imageIndex);
        swapAtt.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
        swapAtt.loadOp      = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        swapAtt.storeOp     = VK_ATTACHMENT_STORE_OP_STORE;

        VkRenderingInfo ri{};
        ri.sType                = VK_STRUCTURE_TYPE_RENDERING_INFO;
        ri.renderArea           = {{0, 0}, ext};
        ri.layerCount           = 1;
        ri.colorAttachmentCount = 1;
        ri.pColorAttachments    = &swapAtt;

        vkCmdBeginRendering(cmd, &ri);
        VkViewport vp{0.0f, 0.0f, static_cast<float>(ext.width), static_cast<float>(ext.height), 0.0f, 1.0f};
        VkRect2D sc{{0, 0}, ext};
        vkCmdSetViewport(cmd, 0, 1, &vp);
        vkCmdSetScissor(cmd, 0, 1, &sc);

        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, postPipe_);
        vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
                                postPipeLayout_, 0, 1, &postSet_, 0, nullptr);
        PostPushConstants ppc{};
        ppc.sunScreenAndAspect = Vec4(sunScreenUV.x, sunScreenUV.y, aspect, ctx_->swapchainIsSrgb() ? 1.0f : 0.0f);
        ppc.postParams         = Vec4(1.0f / static_cast<float>(ext.width),
                                      1.0f / static_cast<float>(ext.height),
                                      0.24f, 0.85f);
        vkCmdPushConstants(cmd, postPipeLayout_, VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(ppc), &ppc);
        vkCmdDraw(cmd, 3, 1, 0, 0);

        if (uiVertCount > 0 && uiIdxCount > 0) {
            vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, uiPipe_);
            vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS,
                                    uiPipeLayout_, 0, 1, &uiSet_, 0, nullptr);
            UiPushConstants upc{};
            upc.invScreenSize = Vec2(2.0f / static_cast<float>(ext.width), 2.0f / static_cast<float>(ext.height));
            upc.srgbFlag      = Vec2(ctx_->swapchainIsSrgb() ? 1.0f : 0.0f, 0.0f);
            vkCmdPushConstants(cmd, uiPipeLayout_, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                               0, sizeof(upc), &upc);
            VkDeviceSize off = 0;
            vkCmdBindVertexBuffers(cmd, 0, 1, &fr.uiVertexBuf.buffer, &off);
            vkCmdBindIndexBuffer(cmd, fr.uiIndexBuf.buffer, 0, VK_INDEX_TYPE_UINT32);
            vkCmdDrawIndexed(cmd, uiIdxCount, 1, 0, 0, 0);
        }

        vkCmdEndRendering(cmd);
    }

    cmdImageBarrier(cmd, swapImg, VK_IMAGE_ASPECT_COLOR_BIT,
                    VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, VK_IMAGE_LAYOUT_PRESENT_SRC_KHR,
                    VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT, VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,
                    VK_PIPELINE_STAGE_2_BOTTOM_OF_PIPE_BIT, 0);

    vkEndCommandBuffer(cmd);

    VkSemaphore renderDoneSem = ctx_->renderFinishedSemaphoreForImage(imageIndex);
    VkPipelineStageFlags waitStage = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;

    VkSubmitInfo submitInfo{};
    submitInfo.sType                = VK_STRUCTURE_TYPE_SUBMIT_INFO;
    submitInfo.waitSemaphoreCount   = 1;
    submitInfo.pWaitSemaphores      = &fr.imageAvailableSem;
    submitInfo.pWaitDstStageMask    = &waitStage;
    submitInfo.commandBufferCount   = 1;
    submitInfo.pCommandBuffers      = &cmd;
    submitInfo.signalSemaphoreCount = 1;
    submitInfo.pSignalSemaphores    = &renderDoneSem;

    vkQueueSubmit(ctx_->graphicsQueue(), 1, &submitInfo, fr.inFlightFence);

    VkSwapchainKHR swapchain = ctx_->swapchain();
    VkPresentInfoKHR presentInfo{};
    presentInfo.sType              = VK_STRUCTURE_TYPE_PRESENT_INFO_KHR;
    presentInfo.waitSemaphoreCount = 1;
    presentInfo.pWaitSemaphores    = &renderDoneSem;
    presentInfo.swapchainCount     = 1;
    presentInfo.pSwapchains        = &swapchain;
    presentInfo.pImageIndices      = &imageIndex;

    VkResult presRes = vkQueuePresentKHR(ctx_->graphicsQueue(), &presentInfo);
    lastPresentedImageIdx_ = imageIndex;
    if (presRes == VK_ERROR_OUT_OF_DATE_KHR || presRes == VK_SUBOPTIMAL_KHR || suboptimalSwapchain) {
        onResize(ext.width, ext.height, uncappedBenchmark);
    }

    currentFrameIdx_ = (currentFrameIdx_ + 1) % kMaxFramesInFlight;
}

bool VulkanRenderer::saveLastSwapchainImage(const std::wstring& outPath) const {
    if (!ctx_ || ctx_->swapchainImageCount() == 0) return false;
    VkExtent2D ext = ctx_->swapchainExtent();
    if (ext.width == 0 || ext.height == 0) return false;

    vkDeviceWaitIdle(ctx_->device());
    VkImage srcImg = ctx_->swapchainImage(lastPresentedImageIdx_ % ctx_->swapchainImageCount());
    VkDeviceSize byteSize = static_cast<VkDeviceSize>(ext.width) * ext.height * 4u;

    GpuBuffer readBuf;
    if (!ctx_->createBuffer(byteSize, VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                            VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                            readBuf, true))
    {
        return false;
    }

    VkCommandBuffer cmd = ctx_->beginSingleTimeCommands();
    cmdImageBarrier(cmd, srcImg, VK_IMAGE_ASPECT_COLOR_BIT,
                    VK_IMAGE_LAYOUT_PRESENT_SRC_KHR, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                    VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT, 0,
                    VK_PIPELINE_STAGE_2_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_READ_BIT);

    VkBufferImageCopy reg{};
    reg.imageSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    reg.imageSubresource.layerCount = 1;
    reg.imageExtent                 = {ext.width, ext.height, 1};
    vkCmdCopyImageToBuffer(cmd, srcImg, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, readBuf.buffer, 1, &reg);

    cmdImageBarrier(cmd, srcImg, VK_IMAGE_ASPECT_COLOR_BIT,
                    VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, VK_IMAGE_LAYOUT_PRESENT_SRC_KHR,
                    VK_PIPELINE_STAGE_2_TRANSFER_BIT, VK_ACCESS_2_TRANSFER_READ_BIT,
                    VK_PIPELINE_STAGE_2_BOTTOM_OF_PIPE_BIT, 0);
    ctx_->endSingleTimeCommands(cmd);

    const auto* srcPx = static_cast<const uint8_t*>(readBuf.mappedPtr);
    bool isBgra = (ctx_->swapchainFormat() == VK_FORMAT_B8G8R8A8_SRGB ||
                   ctx_->swapchainFormat() == VK_FORMAT_B8G8R8A8_UNORM);

    bool wantPng = false;
    if (outPath.size() >= 4) {
        std::wstring tail = outPath.substr(outPath.size() - 4);
        for (auto& ch : tail) ch = static_cast<wchar_t>(towlower(ch));
        wantPng = (tail == L".png");
    }

    bool ok = false;
    if (wantPng) {
        ok = writeRgbPngFile(outPath, ext.width, ext.height, srcPx, isBgra);
    } else {
        std::ofstream out(outPath, std::ios::binary | std::ios::trunc);
        if (out.is_open()) {
            uint32_t rowStride    = ext.width * 3u;
            uint32_t paddedStride = (rowStride + 3u) & ~3u;
            uint32_t imgDataSize  = paddedStride * ext.height;
            uint32_t fileSize     = 54u + imgDataSize;

            uint8_t header[54]{};
            header[0] = 'B'; header[1] = 'M';
            std::memcpy(&header[2],  &fileSize, 4);
            uint32_t dataOff = 54u;
            std::memcpy(&header[10], &dataOff, 4);
            uint32_t dibSize = 40u;
            std::memcpy(&header[14], &dibSize, 4);
            int32_t w32 = static_cast<int32_t>(ext.width);
            int32_t h32 = static_cast<int32_t>(ext.height);
            std::memcpy(&header[18], &w32, 4);
            std::memcpy(&header[22], &h32, 4);
            uint16_t planes = 1, bpp = 24;
            std::memcpy(&header[26], &planes, 2);
            std::memcpy(&header[28], &bpp, 2);
            std::memcpy(&header[34], &imgDataSize, 4);
            out.write(reinterpret_cast<const char*>(header), 54);

            std::vector<uint8_t> rowBuf(paddedStride, 0u);
            for (int32_t y = h32 - 1; y >= 0; --y) {
                for (uint32_t x = 0; x < ext.width; ++x) {
                    size_t s = static_cast<size_t>((static_cast<uint32_t>(y) * ext.width + x) * 4u);
                    uint8_t b = isBgra ? srcPx[s + 0] : srcPx[s + 2];
                    uint8_t g = srcPx[s + 1];
                    uint8_t r = isBgra ? srcPx[s + 2] : srcPx[s + 0];
                    rowBuf[x * 3 + 0] = b;
                    rowBuf[x * 3 + 1] = g;
                    rowBuf[x * 3 + 2] = r;
                }
                out.write(reinterpret_cast<const char*>(rowBuf.data()), paddedStride);
            }
            out.close();
            ok = true;
        }
    }

    ctx_->destroyBuffer(readBuf);
    return ok;
}

} // namespace cv
