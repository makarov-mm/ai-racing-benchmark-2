// Renderer: everything that happens once per frame.
#include <algorithm>
#include <cstring>

#include "../core/log.h"
#include "renderer.h"

namespace hr {
namespace {

// Cube-map face bases following the Vulkan convention: direction = F + s*S + t*T with s to the
// right and t downwards in the face image.
const Vec3 kFaceF[6] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
const Vec3 kFaceS[6] = {{0, 0, -1}, {0, 0, 1}, {1, 0, 0}, {1, 0, 0}, {1, 0, 0}, {-1, 0, 0}};
const Vec3 kFaceT[6] = {{0, -1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}, {0, -1, 0}, {0, -1, 0}};

// 90 degree view of one cube face from 'e' (reversed depth, infinite far plane).
Mat4 cubeFaceMatrix(int f, Vec3 e, float zNear) {
    Mat4 m;
    std::memset(m.m, 0, sizeof(m.m));
    const Vec3 S = kFaceS[f], T = kFaceT[f], F = kFaceF[f];
    m.at(0, 0) = S.x; m.at(0, 1) = S.y; m.at(0, 2) = S.z; m.at(0, 3) = -dot(S, e);
    m.at(1, 0) = T.x; m.at(1, 1) = T.y; m.at(1, 2) = T.z; m.at(1, 3) = -dot(T, e);
    m.at(2, 3) = zNear;
    m.at(3, 0) = F.x; m.at(3, 1) = F.y; m.at(3, 2) = F.z; m.at(3, 3) = -dot(F, e);
    return m;
}

float distToBox(const Aabb& b, Vec3 p) {
    Vec3 q = vmax(b.lo, vmin(p, b.hi));
    return length(q - p);
}

void setViewport(VkCommandBuffer cmd, uint32_t w, uint32_t h) {
    VkViewport vp{0.0f, 0.0f, static_cast<float>(w), static_cast<float>(h), 0.0f, 1.0f};
    vkCmdSetViewport(cmd, 0, 1, &vp);
    VkRect2D sc{{0, 0}, {w, h}};
    vkCmdSetScissor(cmd, 0, 1, &sc);
}

const float kZNear = 0.12f;
// Cascade i covers a sphere centred kCascadeDist[i] metres ahead of the camera.
const float kCascadeDist[4] = {9.0f, 30.0f, 95.0f, 300.0f};
const float kCascadeRadiusScale = 1.66f;

}  // namespace

// ------------------------------------------------------------------------------------------
void Renderer::beginPass(VkCommandBuffer cmd, VkImageView color, VkImageView depth, uint32_t w, uint32_t h, bool clearColor, bool clearDepth, float depthClear,
                         bool depthReadOnly) {
    VkRenderingAttachmentInfo ca{VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
    ca.imageView = color;
    ca.imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
    ca.loadOp = clearColor ? VK_ATTACHMENT_LOAD_OP_CLEAR : VK_ATTACHMENT_LOAD_OP_LOAD;
    ca.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
    VkRenderingAttachmentInfo da{VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
    da.imageView = depth;
    da.imageLayout = depthReadOnly ? VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL : VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL;
    da.loadOp = clearDepth ? VK_ATTACHMENT_LOAD_OP_CLEAR : VK_ATTACHMENT_LOAD_OP_LOAD;
    da.storeOp = depthReadOnly ? VK_ATTACHMENT_STORE_OP_NONE : VK_ATTACHMENT_STORE_OP_STORE;
    da.clearValue.depthStencil = {depthClear, 0};
    VkRenderingInfo ri{VK_STRUCTURE_TYPE_RENDERING_INFO};
    ri.renderArea = {{0, 0}, {w, h}};
    ri.layerCount = 1;
    if (color) {
        ri.colorAttachmentCount = 1;
        ri.pColorAttachments = &ca;
    }
    if (depth) ri.pDepthAttachment = &da;
    vkCmdBeginRendering(cmd, &ri);
    setViewport(cmd, w, h);
}

void Renderer::bindScene(VkCommandBuffer cmd, bool mainVariant, int view) {
    const FrameRes& fr = frames_[frameIndex_];
    VkDescriptorSet set = mainVariant ? fr.sceneMain : fr.sceneAux;
    uint32_t offset = static_cast<uint32_t>(view) * viewStride_;
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, scenePL_, 0, 1, &set, 1, &offset);
}

void Renderer::pushModel(VkCommandBuffer cmd, const Mat4& m, Vec4 params) {
    ScenePush pc;
    pc.model = m;
    pc.params = params;
    vkCmdPushConstants(cmd, scenePL_, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(pc), &pc);
}

void Renderer::fullscreen(VkCommandBuffer cmd, Pipe pipe, VkDescriptorSet set, const PostPush& pc) {
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipes_[pipe]);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, postPL_, 0, 1, &set, 0, nullptr);
    vkCmdPushConstants(cmd, postPL_, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(pc), &pc);
    vkCmdDraw(cmd, 3, 1, 0, 0);
    ++stats.drawCalls;
}

// ------------------------------------------------------------------------------------------
// Static world: frustum + distance culling per batch, neighbouring batches merged into one draw.
void Renderer::drawStatic(VkCommandBuffer cmd, const DrawArgs& a) {
    static thread_local std::vector<std::pair<uint32_t, uint32_t>> lists[4];
    for (auto& l : lists) l.clear();
    for (const StaticBatch& b : world_->batches) {
        if (a.shadow && !b.castShadow) continue;
        if (a.reflection && !b.inReflections) continue;
        if (!aabbInFrustum(a.frustum, b.box)) continue;
        float maxD = b.maxDistance > 0.0f ? std::min(b.maxDistance, a.staticMax) : a.staticMax;
        if (maxD < 1e8f && distToBox(b.box, a.eye) > maxD) continue;
        lists[a.shadow ? 0 : static_cast<int>(b.pass)].push_back({b.firstIndex, b.indexCount});
    }
    VkDeviceSize zero = 0;
    vkCmdBindVertexBuffers(cmd, 0, 1, &worldVb_.buffer, &zero);
    vkCmdBindIndexBuffer(cmd, worldIb_.buffer, 0, VK_INDEX_TYPE_UINT32);
    const Pipe kPassPipe[4] = {P_World, a.rayTraced ? P_RoadRt : P_Road, P_Terrain, P_Sea};
    bool pushed = false;
    for (int p = 0; p < 4; ++p) {
        auto& l = lists[p];
        if (l.empty()) continue;
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipes_[a.shadow ? P_ShadowMesh : kPassPipe[p]]);
        if (!pushed) { pushModel(cmd, Mat4{}, Vec4{a.shadow ? 1.0f : 0.0f, 0, 0, 0}); pushed = true; }
        std::sort(l.begin(), l.end());
        uint32_t first = l[0].first, count = l[0].second;
        for (size_t i = 1; i <= l.size(); ++i) {
            if (i < l.size() && l[i].first == first + count) { count += l[i].second; continue; }
            vkCmdDrawIndexed(cmd, count, 1, first, 0, 0);
            ++stats.drawCalls;
            stats.triangles += count / 3;
            if (i < l.size()) { first = l[i].first; count = l[i].second; }
        }
    }
}

void Renderer::drawTrees(VkCommandBuffer cmd, const DrawArgs& a) {
    if (world_->trees.empty()) return;
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipes_[a.shadow ? P_ShadowTree : P_Tree]);
    VkBuffer bufs[2] = {treeVb_.buffer, treeInst_.buffer};
    VkDeviceSize offs[2] = {0, 0};
    vkCmdBindVertexBuffers(cmd, 0, 2, bufs, offs);
    vkCmdBindIndexBuffer(cmd, treeIb_.buffer, 0, VK_INDEX_TYPE_UINT32);
    pushModel(cmd, Mat4{});
    for (const TreeBatch& b : world_->treeBatches) {
        if (!aabbInFrustum(a.frustum, b.box)) continue;
        float d = distToBox(b.box, a.eye);
        if (d > (b.type == 3 ? a.bushMax : a.treeMax)) continue;
        const TreeType& t = world_->treeTypes[static_cast<size_t>(b.type)];
        int lod = d > a.lod0Distance ? 1 : 0;
        vkCmdDrawIndexed(cmd, t.indexCount[lod], b.count, t.firstIndex[lod], 0, b.first);
        ++stats.drawCalls;
        stats.triangles += t.indexCount[lod] / 3 * b.count;
    }
}

// All cars except 'skip' (the owner of the probe being captured; -1 = none).
void Renderer::drawCars(VkCommandBuffer cmd, const FrameParams& fp, bool shadow, int skip, bool mainPass) {
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipes_[shadow ? P_ShadowMesh : (mainPass && rtActive_ ? P_CarRt : P_Car)]);
    VkDeviceSize zero = 0;
    vkCmdBindVertexBuffers(cmd, 0, 1, &carVb_.buffer, &zero);
    vkCmdBindIndexBuffer(cmd, carIb_.buffer, 0, VK_INDEX_TYPE_UINT32);
    for (int c = 0; c < fp.carCount; ++c) {
        if (c == skip) continue;
        const CarRender& car = fp.cars[c];
        const CarParts& parts = carParts_[std::clamp(car.model, 0, carModels_ - 1)];
        auto part = [&](const CarPart& p, const Mat4& m) {
            if (p.indexCount == 0) return;
            pushModel(cmd, m, Vec4{0.0f, static_cast<float>(c), 0.0f, 0.0f});
            vkCmdDrawIndexed(cmd, p.indexCount, 1, p.firstIndex, 0, 0);
            ++stats.drawCalls;
            stats.triangles += p.indexCount / 3;
        };
        part(parts.body, car.body);
        for (int i = 0; i < 4; ++i) {
            part(parts.wheel, car.wheel[i]);
            part(parts.caliper, car.caliper[i]);
        }
        part(parts.steering, car.steering);
    }
}

void Renderer::drawGlass(VkCommandBuffer cmd, const FrameParams& fp, bool mainPass) {
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipes_[mainPass && rtActive_ ? P_GlassRt : P_Glass]);
    VkDeviceSize zero = 0;
    vkCmdBindVertexBuffers(cmd, 0, 1, &carVb_.buffer, &zero);
    vkCmdBindIndexBuffer(cmd, carIb_.buffer, 0, VK_INDEX_TYPE_UINT32);
    // furthest car first: the glazing is blended
    int order[kMaxCars];
    for (int c = 0; c < fp.carCount; ++c) order[c] = c;
    std::sort(order, order + fp.carCount, [&](int x, int y) { return lengthSq(fp.cars[x].groundPos - fp.cam.pos) > lengthSq(fp.cars[y].groundPos - fp.cam.pos); });
    for (int k = 0; k < fp.carCount; ++k) {
        const int c = order[k];
        const CarParts& parts = carParts_[std::clamp(fp.cars[c].model, 0, carModels_ - 1)];
        if (parts.glass.indexCount == 0) continue;
        pushModel(cmd, fp.cars[c].body, Vec4{0.0f, static_cast<float>(c), 0.0f, 0.0f});
        vkCmdDrawIndexed(cmd, parts.glass.indexCount, 1, parts.glass.firstIndex, 0, 0);
        ++stats.drawCalls;
        stats.triangles += parts.glass.indexCount / 3;
    }
}

// ------------------------------------------------------------------------------------------
// Four cascades. Every cascade is a fixed-size sphere ahead of the camera, so its shadow map
// keeps the same texel size while the camera turns, and the centre is snapped to whole texels:
// shadow edges do not crawl when the car moves.
void Renderer::computeCascades(const FrameParams& fp, FrameUbo& fu, ViewUbo* views) {
    const Vec3 L = world_->sunDir;
    const Vec3 lx = normalize(cross(Vec3{0, 1, 0}, L), {1, 0, 0});
    const Vec3 ly = cross(L, lx);
    const float res = static_cast<float>(settings.shadowRes);
    for (int c = 0; c < 4; ++c) {
        float radius = kCascadeDist[c] * kCascadeRadiusScale;
        Vec3 centre = fp.cam.pos + mainFwd_ * kCascadeDist[c];
        float texel = 2.0f * radius / res;
        float cx = dot(centre, lx), cy = dot(centre, ly);
        centre += lx * (std::floor(cx / texel) * texel - cx) + ly * (std::floor(cy / texel) * texel - cy);
        const float back = radius + 900.0f;                 // casters up to 900 m towards the sun
        Vec3 eye = centre + L * back;
        Mat4 view;
        view.at(0, 0) = lx.x; view.at(0, 1) = lx.y; view.at(0, 2) = lx.z; view.at(0, 3) = -dot(lx, eye);
        view.at(1, 0) = ly.x; view.at(1, 1) = ly.y; view.at(1, 2) = ly.z; view.at(1, 3) = -dot(ly, eye);
        view.at(2, 0) = L.x; view.at(2, 1) = L.y; view.at(2, 2) = L.z; view.at(2, 3) = -dot(L, eye);
        Mat4 proj = orthoVk(-radius, radius, -radius, radius, 1.0f, back + radius + 250.0f);
        cascadeVP_[c] = proj * view;
        fu.shadowVP[c] = cascadeVP_[c];
        (&fu.cascadeFar.x)[c] = kCascadeDist[c] + radius;
        (&fu.cascadeTexel.x)[c] = texel;
        ViewUbo& v = views[1 + c];
        v.viewProj = cascadeVP_[c];
        v.camPos = Vec4{fp.cam.pos, 3.0f};
        v.clipPlane = Vec4{0, 0, 0, 1};
        v.viewInfo = Vec4{0.0f, 1.0f, 0.0f, 0.0f};
    }
    fu.shadowInfo = Vec4{1.0f / res, 4.0f, kCascadeDist[3] + kCascadeDist[3] * kCascadeRadiusScale, 1.0f};
}

void Renderer::fillUniforms(const FrameParams& fp, FrameUbo& fu, ViewUbo* views) {
    const float aspect = static_cast<float>(width_) / static_cast<float>(height_);
    const CarRender& car = fp.cars[0];      // the player's car: headlights, nearby lamps
    // ---- main view
    Mat4 view = lookAt(fp.cam.pos, fp.cam.target, fp.cam.up);
    Mat4 proj = perspectiveRevZ(fp.cam.fovY, aspect, kZNear);
    mainViewProj_ = proj * view;
    mainFwd_ = normalize(fp.cam.target - fp.cam.pos, {1, 0, 0});
    mainRight_ = normalize(cross(mainFwd_, fp.cam.up), {0, 0, 1});
    mainUp_ = cross(mainRight_, mainFwd_);
    mainTanY_ = std::tan(fp.cam.fovY * 0.5f);
    mainTanX_ = mainTanY_ * aspect;
    {
        ViewUbo& v = views[0];
        v.viewProj = mainViewProj_;
        v.camPos = Vec4{fp.cam.pos, 0.0f};
        v.clipPlane = Vec4{0, 0, 0, 1};
        v.rayX = Vec4{mainRight_ * mainTanX_, 0.0f};
        v.rayY = Vec4{mainUp_ * -mainTanY_, 0.0f};
        v.rayZ = Vec4{mainFwd_, 0.0f};
        v.viewInfo = Vec4{kZNear, 0.0f, 0.0f, 0.0f};
    }
    computeCascades(fp, fu, views);

    // ---- reflection probes, one per car. A round of six faces is captured from one fixed point; the
    // cars take turns, the ones that matter most (visible, close, the player's) come round more often.
    probeFullRefresh_ = fp.resetHistory;
    for (int c = 0; c < fp.carCount; ++c)
        if (!probeValid_[c]) probeFullRefresh_ = true;
    if (probeFullRefresh_) {
        probeNextFace_ = 0;
        for (int c = 0; c < fp.carCount; ++c) probeOrigin_[c] = fp.cars[c].groundPos + fp.cars[c].up * 0.80f;
    } else {
        for (int c = 0; c < fp.carCount; ++c) probeDebt_[c] += std::max(fp.cars[c].importance, 0.02f);
        if (probeNextFace_ == 0) {      // start a new round for the car that has waited longest, weighted by importance
            int best = 0;
            for (int c = 1; c < fp.carCount; ++c)
                if (probeDebt_[c] > probeDebt_[best]) best = c;
            probeCur_ = best;
            probeDebt_[best] = 0.0f;
            probeOrigin_[best] = fp.cars[best].groundPos + fp.cars[best].up * 0.80f;
        }
    }
    for (int c = 0; c < fp.carCount; ++c)
        for (int f = 0; f < 6; ++f) {
            cubeVP_[c][f] = cubeFaceMatrix(f, probeOrigin_[c], 0.1f);
            ViewUbo& v = views[kViewProbe + c * 6 + f];
            v.viewProj = cubeVP_[c][f];
            v.camPos = Vec4{probeOrigin_[c], 1.0f};
            v.clipPlane = Vec4{0, 0, 0, 1};
            v.rayX = Vec4{kFaceS[f], 0.0f};
            v.rayY = Vec4{kFaceT[f], 0.0f};
            v.rayZ = Vec4{kFaceF[f], 0.0f};
            v.viewInfo = Vec4{0.1f, 1.0f, 0.0f, 0.0f};
        }

    // ---- mirrored camera for the nearest group of pools (raster path only: with ray tracing the water traces its own rays)
    activeWet_ = -1;
    if (settings.planarReflection && !rtActive_) {
        float best = 1e9f;
        Vec3 ref = fp.cam.pos + mainFwd_ * 14.0f;
        for (size_t i = 0; i < world_->wetPlanes.size(); ++i) {
            const WetPlane& wp = world_->wetPlanes[i];
            float d = length(wp.center - ref) - wp.radius;
            float above = dot(fp.cam.pos - wp.center, wp.normal);
            if (d < 75.0f && d < best && above > 0.25f) { best = d; activeWet_ = static_cast<int>(i); }
        }
    }
    stats.planarActive = activeWet_ >= 0;
    if (activeWet_ >= 0) {
        const WetPlane& wp = world_->wetPlanes[static_cast<size_t>(activeWet_)];
        Vec3 n = wp.normal;
        float d = -dot(n, wp.center);
        Mat4 refl = reflectionMatrix(n, d);
        planarVP_ = mainViewProj_ * refl;
        auto reflDir = [&](Vec3 v) { return v - n * (2.0f * dot(n, v)); };
        planarEye_ = fp.cam.pos - n * (2.0f * (dot(n, fp.cam.pos) + d));
        ViewUbo& v = views[kViewPlanar];
        v.viewProj = planarVP_;
        v.camPos = Vec4{planarEye_, 2.0f};
        v.clipPlane = Vec4{n, d + 0.03f};
        v.rayX = Vec4{reflDir(mainRight_ * mainTanX_), 0.0f};
        v.rayY = Vec4{reflDir(mainUp_ * -mainTanY_), 0.0f};
        v.rayZ = Vec4{reflDir(mainFwd_), 0.0f};
        v.viewInfo = Vec4{kZNear, 1.0f, 0.0f, 0.0f};
        fu.wetPlane = Vec4{n, d};
        fu.wetCenter = Vec4{wp.center, wp.radius + 30.0f};
    } else {
        views[kViewPlanar] = views[0];
        fu.wetPlane = Vec4{0, 1, 0, 0};
        fu.wetCenter = Vec4{0, 0, 0, 0};
    }

    // ---- lighting: late sunny afternoon, warm sun, cool sky fill
    const Vec3 sun = world_->sunDir;
    fu.sunDir = Vec4{sun, 0.0f};
    fu.sunColor = Vec4{6.3f, 5.05f, 3.55f, 0.0f};
    fu.ambSky = Vec4{0.33f, 0.46f, 0.72f, 1.0f};
    fu.ambGround = Vec4{0.24f, 0.20f, 0.145f, 0.0f};
    fu.fogColor = Vec4{0.60f, 0.73f, 0.92f, 0.00040f};
    fu.fogParams = Vec4{1.0f / 170.0f, 0.0f, 0.85f, 0.93f};
    fu.timeInfo = Vec4{fp.time, fp.dt, static_cast<float>(frameCounter_ & 0xFFFF), fp.trackLength};
    for (int c = 0; c < kMaxCars; ++c) {
        const CarRender& cr = fp.cars[std::min(c, fp.carCount - 1)];
        fu.carPos[c] = Vec4{cr.groundPos, cr.speed};
        fu.carFwd[c] = Vec4{cr.fwd, cr.half.x};
        fu.carUp[c] = Vec4{cr.up, cr.half.y};
        fu.carRight[c] = Vec4{cr.right, cr.half.z};
        fu.carLights[c] = Vec4{cr.head, cr.brake, cr.reverse, cr.tail};
        fu.carPaint[c] = cr.paint;
    }
    fu.waterInfo = Vec4{1.0f / trackLength_, -waterDMin_, 1.0f / (waterDMax_ - waterDMin_), static_cast<float>(fp.carCount)};
    fu.rtInfo = Vec4{rtActive_ ? 1.0f : 0.0f, settings.rtRayLength, settings.rtRange, 0.0f};
    fu.screenInfo = Vec4{static_cast<float>(width_), static_cast<float>(height_), 1.0f / static_cast<float>(width_), 1.0f / static_cast<float>(height_)};
    fu.misc = Vec4{static_cast<float>(envMips_ - 1), static_cast<float>(planarMips_ - 1), fp.startLights, activeWet_ >= 0 ? 1.0f : 0.0f};
    const float cell = world_->hCell;
    fu.terrainInfo = Vec4{world_->hX0 - 0.5f * cell, world_->hZ0 - 0.5f * cell, 1.0f / (static_cast<float>(world_->hW) * cell), 1.0f / (static_cast<float>(world_->hH) * cell)};
    fu.mainViewProj = mainViewProj_;
    {
        Vec4 c = mainViewProj_ * Vec4{sun, 0.0f};
        sunInFront_ = c.w > 1e-4f ? 1.0f : 0.0f;
        sunUv_ = c.w > 1e-4f ? Vec2{c.x / c.w * 0.5f + 0.5f, c.y / c.w * 0.5f + 0.5f} : Vec2{-5.0f, -5.0f};
        fu.sunScreen = Vec4{sunUv_.x, sunUv_.y, sunInFront_, aspect};
    }

    // ---- local lights: the car's headlights and the nearest lamps
    int n = 0;
    auto add = [&](Vec3 pos, float radius, Vec3 color, Vec3 dir, float cone) {
        if (n >= 8) return;
        fu.lights[n].posRadius = Vec4{pos, radius};
        fu.lights[n].color = Vec4{color, 0.0f};
        fu.lights[n].dirCone = Vec4{dir, cone};
        ++n;
    };
    if (car.head > 0.01f) {
        Vec3 dir = normalize(car.fwd - car.up * 0.10f);
        for (int i = 0; i < 2; ++i) add(car.headPos[i] + car.fwd * 0.05f, 60.0f, Vec3{1.0f, 0.95f, 0.86f} * (58.0f * car.head * car.beam), dir, 0.80f);
    }
    {
        std::vector<std::pair<float, int>> order;
        for (size_t i = 0; i < world_->lights.size(); ++i) {
            float d = length(world_->lights[i].pos - car.groundPos);
            if (d < 90.0f) order.push_back({d, static_cast<int>(i)});
        }
        std::sort(order.begin(), order.end());
        for (auto& o : order) {
            const LightDef& l = world_->lights[static_cast<size_t>(o.second)];
            add(l.pos, l.radius, l.color, Vec3{0, -1, 0}, -2.0f);
        }
    }
    fu.lightCount = Vec4{static_cast<float>(n), 0, 0, 0};
}

// ------------------------------------------------------------------------------------------
// Faces [firstFace, lastFace) of one car's probe into the shared capture cube.
void Renderer::captureProbe(VkCommandBuffer cmd, const FrameParams& fp, int probe, int firstFace, int lastFace) {
    Gpu& g = *gpu_;
    const uint32_t size = static_cast<uint32_t>(settings.cubeSize);
    g.transition(cmd, envCapture_, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL);
    g.transition(cmd, envDepth_, VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL);
    vkCmdSetFrontFace(cmd, VK_FRONT_FACE_CLOCKWISE);   // the cube-face bases are mirrored
    for (int f = firstFace; f < lastFace; ++f) {
        beginPass(cmd, envCaptureFace_[f], envDepth_.view, size, size, false, true, 0.0f);
        bindScene(cmd, false, kViewProbe + probe * 6 + f);
        DrawArgs a;
        a.frustum = frustumFromViewProj(cubeVP_[probe][f], true);
        a.eye = probeOrigin_[probe];
        a.reflection = true;
        a.lod0Distance = 25.0f;
        a.treeMax = 520.0f;
        a.bushMax = 110.0f;
        drawStatic(cmd, a);
        drawTrees(cmd, a);
        if (fp.carCount > 1) drawCars(cmd, fp, false, probe, false);   // the other cars; never the owner (no recursion, no HUD)
        vkCmdSetCullMode(cmd, VK_CULL_MODE_NONE);
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipes_[P_Sky]);
        vkCmdDraw(cmd, 3, 1, 0, 0);
        ++stats.drawCalls;
        vkCmdSetCullMode(cmd, VK_CULL_MODE_BACK_BIT);
        vkCmdEndRendering(cmd);
        ++stats.cubeFaces;
        ++probeFacesThisFrame_;
    }
    vkCmdSetFrontFace(cmd, VK_FRONT_FACE_COUNTER_CLOCKWISE);
}

// A complete round: copy the capture cube into the car's probe and rebuild its roughness levels.
void Renderer::filterProbe(VkCommandBuffer cmd, int probe) {
    Gpu& g = *gpu_;
    const VkImageLayout kColor = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, kRead = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    const uint32_t size = static_cast<uint32_t>(settings.cubeSize);
    GpuImage& dst = envFiltered_[probe];
    g.transition(cmd, envCapture_, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL);
    g.transitionRange(cmd, dst, kRead, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 0, 1, 0, 6);
    VkImageCopy region{};
    region.srcSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 6};
    region.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 6};
    region.extent = {size, size, 1};
    vkCmdCopyImage(cmd, envCapture_.image, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, dst.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &region);
    g.transitionRange(cmd, dst, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, kRead, 0, 1, 0, 6);
    vkCmdSetCullMode(cmd, VK_CULL_MODE_NONE);
    for (uint32_t m = 1; m < envMips_; ++m) {
        uint32_t sz = std::max(1u, size >> m);
        g.transitionRange(cmd, dst, kRead, kColor, m, 1, 0, 6);
        for (uint32_t f = 0; f < 6; ++f) {
            beginPass(cmd, envFilteredFace_[probe][static_cast<size_t>(m) * 6 + f], VK_NULL_HANDLE, sz, sz, false, false, 0.0f);
            PostPush pc{};
            pc.p0 = Vec4{kFaceS[f], 0.0f};
            pc.p1 = Vec4{kFaceT[f], 0.0f};
            pc.p2 = Vec4{kFaceF[f], 0.0f};
            pc.p3 = Vec4{std::min(1.6f, 2.4f * 2.0f / static_cast<float>(sz)), 0, 0, 0};
            fullscreen(cmd, P_CubeFilter, cubeFilterSet_[probe][m], pc);
            vkCmdEndRendering(cmd);
        }
        g.transitionRange(cmd, dst, kColor, kRead, m, 1, 0, 6);
    }
    vkCmdSetCullMode(cmd, VK_CULL_MODE_BACK_BIT);
}

// ------------------------------------------------------------------------------------------
void Renderer::recordFrame(VkCommandBuffer cmd, const FrameParams& fp, GpuImage& target) {
    Gpu& g = *gpu_;
    const VkImageLayout kColor = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL, kRead = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    const VkImageLayout kDepth = VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL;
    vkCmdSetFrontFace(cmd, VK_FRONT_FACE_COUNTER_CLOCKWISE);
    const uint32_t q0 = static_cast<uint32_t>(frameIndex_) * kQueries;
    auto stamp = [&](uint32_t i) {
        if (queryPool_) vkCmdWriteTimestamp2(cmd, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, queryPool_, q0 + i);
    };
    if (queryPool_) vkCmdResetQueryPool(cmd, queryPool_, q0, kQueries);
    stamp(0);
    // ---------------- 0. ray tracing: this frame's top-level structure (static instances + the moving cars)
    if (rtActive_) updateTopLevel(cmd, fp);
    stamp(1);
    auto drawSky = [&]() {
        vkCmdSetCullMode(cmd, VK_CULL_MODE_NONE);
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipes_[P_Sky]);
        vkCmdDraw(cmd, 3, 1, 0, 0);
        ++stats.drawCalls;
        vkCmdSetCullMode(cmd, VK_CULL_MODE_BACK_BIT);
    };

    // ---------------- 1. cascaded shadow maps
    {
        const uint32_t res = static_cast<uint32_t>(settings.shadowRes);
        g.transition(cmd, shadow_, kDepth);
        vkCmdSetCullMode(cmd, VK_CULL_MODE_NONE);
        for (int c = 0; c < 4; ++c) {
            beginPass(cmd, VK_NULL_HANDLE, shadowLayer_[c], res, res, false, true, 1.0f);
            vkCmdSetDepthBias(cmd, 1.25f, 0.0f, 2.0f);
            bindScene(cmd, false, 1 + c);
            DrawArgs a;
            a.frustum = frustumFromViewProj(cascadeVP_[c], false);
            a.eye = fp.cam.pos;
            a.shadow = true;
            a.lod0Distance = c < 2 ? 45.0f : 0.0f;
            a.bushMax = c < 3 ? 1e9f : 0.0f;
            drawStatic(cmd, a);
            drawTrees(cmd, a);
            if (c < 3) drawCars(cmd, fp, true, -1, false);
            vkCmdEndRendering(cmd);
        }
        g.transition(cmd, shadow_, kRead);
        vkCmdSetCullMode(cmd, VK_CULL_MODE_BACK_BIT);
    }

    // ---------------- 2. reflection probes (each car's probe shows the world and the other cars, not the car itself)
    stamp(2);
    probeFacesThisFrame_ = 0;
    if (probeFullRefresh_) {
        for (int c = 0; c < fp.carCount; ++c) {
            captureProbe(cmd, fp, c, 0, 6);
            filterProbe(cmd, c);
            probeValid_[c] = true;
            probeDebt_[c] = 0.0f;
        }
        probeNextFace_ = 0;
    } else {
        // with ray tracing the probes only feed the rough lobes and the distant fallback: one face per frame is enough
        int count = rtActive_ ? 1 : std::clamp(settings.cubeFacesPerFrame, 1, 6);
        int last = std::min(6, probeNextFace_ + count);
        captureProbe(cmd, fp, probeCur_, probeNextFace_, last);
        probeNextFace_ = last;
        if (probeNextFace_ >= 6) {
            filterProbe(cmd, probeCur_);
            probeNextFace_ = 0;
        }
    }

    // ---------------- 3. planar reflection of the active damp patch (mirrored camera, clip plane)
    if (activeWet_ >= 0) {
        const uint32_t pw = planar_.width, ph = planar_.height;
        g.transition(cmd, planar_, kColor);
        g.transition(cmd, planarDepth_, kDepth);
        vkCmdSetFrontFace(cmd, VK_FRONT_FACE_CLOCKWISE);
        beginPass(cmd, planarMip0_, planarDepth_.view, pw, ph, false, true, 0.0f);
        bindScene(cmd, false, kViewPlanar);
        DrawArgs a;
        a.frustum = frustumFromViewProj(planarVP_, true);
        a.eye = planarEye_;
        a.reflection = true;
        a.lod0Distance = 40.0f;
        a.treeMax = 650.0f;
        a.bushMax = 140.0f;
        drawStatic(cmd, a);
        drawTrees(cmd, a);
        drawCars(cmd, fp, false, -1, false);        // every car, including ones outside the main view
        drawSky();
        vkCmdEndRendering(cmd);
        vkCmdSetFrontFace(cmd, VK_FRONT_FACE_COUNTER_CLOCKWISE);
        // blur levels for rough / distant reflections
        g.transitionRange(cmd, planar_, kColor, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, 0, 1, 0, 1);
        for (uint32_t m = 1; m < planarMips_; ++m) {
            g.transitionRange(cmd, planar_, kColor, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, m, 1, 0, 1);
            VkImageBlit blit{};
            blit.srcSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, m - 1, 0, 1};
            blit.dstSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, m, 0, 1};
            blit.srcOffsets[1] = {static_cast<int32_t>(std::max(1u, pw >> (m - 1))), static_cast<int32_t>(std::max(1u, ph >> (m - 1))), 1};
            blit.dstOffsets[1] = {static_cast<int32_t>(std::max(1u, pw >> m)), static_cast<int32_t>(std::max(1u, ph >> m)), 1};
            vkCmdBlitImage(cmd, planar_.image, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, planar_.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &blit, VK_FILTER_LINEAR);
            g.transitionRange(cmd, planar_, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, m, 1, 0, 1);
        }
        planar_.layout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
        g.transition(cmd, planar_, kRead);
    }

    // ---------------- 4. main view: opaque geometry and sky into the HDR target
    stamp(3);
    g.transition(cmd, hdr_, kColor);
    g.transition(cmd, depth_, kDepth);
    beginPass(cmd, hdr_.view, depth_.view, width_, height_, false, true, 0.0f);
    bindScene(cmd, true, 0);
    if (rtActive_) vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, sceneRtPL_, 1, 1, &frames_[frameIndex_].rtSet, 0, nullptr);
    {
        DrawArgs a;
        a.frustum = frustumFromViewProj(mainViewProj_, true);
        a.eye = fp.cam.pos;
        a.lod0Distance = 95.0f;
        a.treeMax = settings.treeDistance;
        a.bushMax = 420.0f;
        a.rayTraced = rtActive_;
        drawStatic(cmd, a);
        drawTrees(cmd, a);
        drawCars(cmd, fp, false, -1, true);
        drawSky();
    }
    vkCmdEndRendering(cmd);

    // ---------------- 5. blended geometry: tyre marks, glass, particles (depth is read-only and sampled)
    g.transition(cmd, depth_, VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL);
    beginPass(cmd, hdr_.view, depth_.view, width_, height_, false, false, 0.0f, true);
    bindScene(cmd, true, 0);
    if (rtActive_) vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, sceneRtPL_, 1, 1, &frames_[frameIndex_].rtSet, 0, nullptr);
    if (skidWritten_ > 0) {
        vkCmdSetCullMode(cmd, VK_CULL_MODE_NONE);
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipes_[P_Skid]);
        vkCmdSetDepthBias(cmd, 1500.0f, 0.0f, 2.0f);   // reversed depth: positive = towards the camera
        VkDeviceSize zero = 0;
        vkCmdBindVertexBuffers(cmd, 0, 1, &skidVb_.buffer, &zero);
        vkCmdBindIndexBuffer(cmd, skidIb_.buffer, 0, VK_INDEX_TYPE_UINT32);
        const uint32_t cap = SkidMarks::kCapacity;
        pushModel(cmd, Mat4{}, Vec4{static_cast<float>(skidWritten_), static_cast<float>(cap), 0, 0});
        auto range = [&](uint32_t first, uint32_t count) {
            if (count == 0) return;
            vkCmdDrawIndexed(cmd, count * 6, 1, first * 6, 0, 0);
            ++stats.drawCalls;
            stats.triangles += count * 2;
        };
        if (skidWritten_ <= cap) {
            range(0, static_cast<uint32_t>(skidWritten_));
        } else {
            // the ring is full: leave out the oldest quads (already faded out), which are the ones
            // being overwritten while an earlier frame may still be drawing
            const uint32_t guard = 512;
            uint32_t head = static_cast<uint32_t>(skidWritten_ % cap);
            uint32_t first = (head + guard) % cap, count = cap - guard;
            uint32_t n1 = std::min(count, cap - first);
            range(first, n1);
            range(0, count - n1);
        }
        vkCmdSetCullMode(cmd, VK_CULL_MODE_BACK_BIT);
    }
    drawGlass(cmd, fp, true);
    if (particleCount_ > 0) {
        vkCmdSetCullMode(cmd, VK_CULL_MODE_NONE);
        vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipes_[P_Particle]);
        VkDeviceSize zero = 0;
        vkCmdBindVertexBuffers(cmd, 0, 1, &frames_[frameIndex_].particleVb.buffer, &zero);
        vkCmdDraw(cmd, 6, particleCount_, 0, 0);
        ++stats.drawCalls;
        stats.triangles += particleCount_ * 2;
    }
    vkCmdEndRendering(cmd);
    stamp(4);

    // ---------------- 6. post-processing
    vkCmdSetCullMode(cmd, VK_CULL_MODE_NONE);
    g.transition(cmd, hdr_, kRead);
    for (int i = 0; i < kBloomLevels; ++i) {
        const GpuImage& src = i == 0 ? hdr_ : bloom_[i - 1];
        g.transition(cmd, bloom_[i], kColor);
        beginPass(cmd, bloom_[i].view, VK_NULL_HANDLE, bloom_[i].width, bloom_[i].height, false, false, 0.0f);
        PostPush pc{};
        pc.p0 = Vec4{1.0f / static_cast<float>(src.width), 1.0f / static_cast<float>(src.height), i == 0 ? 1.0f : 0.0f, 0.0f};
        fullscreen(cmd, P_BloomDown, bloomDownSet_[i], pc);
        vkCmdEndRendering(cmd);
        g.transition(cmd, bloom_[i], kRead);
    }
    for (int i = kBloomLevels - 2; i >= 0; --i) {
        const GpuImage& src = bloom_[i + 1];
        g.transition(cmd, bloom_[i], kColor);
        beginPass(cmd, bloom_[i].view, VK_NULL_HANDLE, bloom_[i].width, bloom_[i].height, false, false, 0.0f);
        PostPush pc{};
        pc.p0 = Vec4{1.0f / static_cast<float>(src.width), 1.0f / static_cast<float>(src.height), 1.0f, 1.0f};
        fullscreen(cmd, P_BloomUp, bloomUpSet_[i], pc);
        vkCmdEndRendering(cmd);
        g.transition(cmd, bloom_[i], kRead);
    }
    const float aspect = static_cast<float>(width_) / static_cast<float>(height_);
    const int cur = static_cast<int>(frameCounter_ & 1u);
    {   // eye adaptation + sun visibility, both kept on the GPU in a 1x1 target
        g.transition(cmd, adapt_[cur], kColor);
        beginPass(cmd, adapt_[cur].view, VK_NULL_HANDLE, 1, 1, false, false, 0.0f);
        PostPush pc{};
        pc.p0 = Vec4{fp.dt, sunUv_.x, sunUv_.y, sunInFront_};
        pc.p1 = Vec4{aspect, 2.6f, 1.1f, (!adaptValid_ || fp.resetHistory) ? 1.0f : 0.0f};
        fullscreen(cmd, P_Adapt, adaptSet_[cur], pc);
        vkCmdEndRendering(cmd);
        g.transition(cmd, adapt_[cur], kRead);
        adaptValid_ = true;
    }
    {   // exposure, bloom, lens flare, tone curve
        g.transition(cmd, ldr_, kColor);
        beginPass(cmd, ldr_.view, VK_NULL_HANDLE, width_, height_, false, false, 0.0f);
        PostPush pc{};
        pc.p0 = Vec4{settings.bloom, settings.exposureKey, settings.exposureMin, settings.exposureMax};
        pc.p1 = Vec4{sunUv_.x, sunUv_.y, settings.flare > 0.0f ? 1.0f : 0.0f, aspect};
        pc.p2 = Vec4{settings.flare, 0.0f, settings.vignette, 0.0f};
        pc.p3 = Vec4{1.0f / static_cast<float>(kBloomLevels), 0, 0, 0};
        fullscreen(cmd, P_Tonemap, tonemapSet_[cur], pc);
        vkCmdEndRendering(cmd);
        g.transition(cmd, ldr_, kRead);
    }
    {   // anti-aliasing into the output image, then the HUD on top (sharp, after all filtering)
        g.transition(cmd, target, kColor);
        beginPass(cmd, target.view, VK_NULL_HANDLE, width_, height_, false, false, 0.0f);
        PostPush pc{};
        pc.p0 = Vec4{1.0f / static_cast<float>(width_), 1.0f / static_cast<float>(height_), targetSrgb_ ? 1.0f : 0.0f, settings.fxaa ? 1.0f : 0.0f};
        fullscreen(cmd, P_Final, finalSet_, pc);
        if (hudCount_ > 0) {
            vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipes_[P_Hud]);
            vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, postPL_, 0, 1, &hudSet_, 0, nullptr);
            PostPush hp{};
            hp.p0 = Vec4{2.0f / static_cast<float>(width_), 2.0f / static_cast<float>(height_), targetSrgb_ ? 1.0f : 0.0f, 0.0f};
            vkCmdPushConstants(cmd, postPL_, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(hp), &hp);
            VkDeviceSize zero = 0;
            vkCmdBindVertexBuffers(cmd, 0, 1, &frames_[frameIndex_].hudVb.buffer, &zero);
            vkCmdDraw(cmd, hudCount_, 1, 0, 0);
            ++stats.drawCalls;
        }
        vkCmdEndRendering(cmd);
    }
    stamp(5);
    if (offscreen()) {
        g.transition(cmd, target, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL);
        VkBufferImageCopy copy{};
        copy.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
        copy.imageExtent = {width_, height_, 1};
        vkCmdCopyImageToBuffer(cmd, target.image, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, readback_.buffer, 1, &copy);
        readbackValid_ = true;
    } else {
        g.transition(cmd, target, VK_IMAGE_LAYOUT_PRESENT_SRC_KHR);
    }
}

// ------------------------------------------------------------------------------------------
Renderer::Result Renderer::render(const FrameParams& fp) {
    Gpu& g = *gpu_;
    if (width_ == 0 || height_ == 0) return Result::NeedResize;
    VkDevice dev = g.dev;
    FrameRes& fr = frames_[frameIndex_];
    vkWaitForFences(dev, 1, &fr.fence, VK_TRUE, UINT64_MAX);
    // GPU timings of the frame that used this slot last (finished: its fence is signalled)
    float gpuMs[4] = {-1.0f, -1.0f, -1.0f, -1.0f};
    if (queryPool_ && fr.queriesValid) {
        uint64_t t[kQueries] = {};
        if (vkGetQueryPoolResults(dev, queryPool_, static_cast<uint32_t>(frameIndex_) * kQueries, kQueries, sizeof(t), t, sizeof(uint64_t), VK_QUERY_RESULT_64_BIT) == VK_SUCCESS) {
            const double ms = static_cast<double>(g.timestampPeriod) * 1e-6;
            gpuMs[0] = static_cast<float>(static_cast<double>(t[5] - t[0]) * ms);     // whole frame
            gpuMs[1] = static_cast<float>(static_cast<double>(t[1] - t[0]) * ms);     // acceleration-structure update
            gpuMs[2] = static_cast<float>(static_cast<double>(t[3] - t[2]) * ms);     // probes + mirrored puddle pass (raster reflections)
            gpuMs[3] = static_cast<float>(static_cast<double>(t[4] - t[3]) * ms);     // main view (contains the inline reflection rays)
        }
    }

    uint32_t imageIndex = 0;
    bool suboptimal = false;
    GpuImage* target = &offscreen_;
    if (!offscreen()) {
        VkResult r = vkAcquireNextImageKHR(dev, g.swap.handle, UINT64_MAX, fr.acquired, VK_NULL_HANDLE, &imageIndex);
        if (r == VK_ERROR_OUT_OF_DATE_KHR) return Result::NeedResize;
        if (r == VK_SUBOPTIMAL_KHR) {
            suboptimal = true;
        } else if (r != VK_SUCCESS) {
            logf("vkAcquireNextImageKHR failed (%d)", static_cast<int>(r));
            return Result::Error;
        }
        target = &g.swap.images[imageIndex];
        target->layout = VK_IMAGE_LAYOUT_UNDEFINED;   // previous contents are not needed
    }
    vkResetFences(dev, 1, &fr.fence);

    // ---- dynamic vertex data
    if (fp.skids) {
        SkidMarks& s = *fp.skids;
        const size_t quadBytes = 4 * sizeof(SkidVertex);
        uint8_t* dst = static_cast<uint8_t*>(skidVb_.mapped);
        const uint8_t* src = reinterpret_cast<const uint8_t*>(s.verts.data());
        if (s.dirtyAll) {
            std::memcpy(dst, src, static_cast<size_t>(SkidMarks::kCapacity) * quadBytes);
        } else if (s.dirtyCount > 0) {
            uint32_t first = s.dirtyFirst % SkidMarks::kCapacity;
            uint32_t n1 = std::min(s.dirtyCount, SkidMarks::kCapacity - first);
            std::memcpy(dst + first * quadBytes, src + first * quadBytes, n1 * quadBytes);
            if (s.dirtyCount > n1) std::memcpy(dst, src, (s.dirtyCount - n1) * quadBytes);
        }
        s.clearDirty();
        skidWritten_ = s.written;
    } else {
        skidWritten_ = 0;
    }
    particleCount_ = 0;
    if (fp.particles && !fp.particles->empty()) {
        particleCount_ = static_cast<uint32_t>(std::min<size_t>(fp.particles->size(), kMaxParticles));
        std::memcpy(fr.particleVb.mapped, fp.particles->data(), particleCount_ * sizeof(ParticleInstance));
    }
    hudCount_ = 0;
    if (fp.hud && !fp.hud->v.empty()) {
        hudCount_ = static_cast<uint32_t>(std::min<size_t>(fp.hud->v.size(), kMaxHudVerts)) / 3 * 3;
        std::memcpy(fr.hudVb.mapped, fp.hud->v.data(), hudCount_ * sizeof(HudVertex));
    }

    // ---- uniforms
    stats = RenderStats{};
    stats.gpuFrameMs = gpuMs[0];
    stats.gpuAsMs = rtActive_ ? gpuMs[1] : -1.0f;
    stats.gpuReflectionMs = gpuMs[2];
    stats.gpuMainMs = gpuMs[3];
    stats.rtInstances = rtActive_ ? static_cast<uint32_t>(rtStatic_.size()) + static_cast<uint32_t>(fp.carCount) * 6u : 0u;
    stats.rtBlas = static_cast<uint32_t>(blas_.size());
    stats.rtMemoryBytes = rtMemory_;
    FrameUbo fu{};
    ViewUbo views[kViews]{};
    fillUniforms(fp, fu, views);
    std::memcpy(fr.frameUbo.mapped, &fu, sizeof(fu));
    for (int i = 0; i < kViews; ++i) std::memcpy(static_cast<uint8_t*>(fr.viewUbo.mapped) + static_cast<size_t>(i) * viewStride_, &views[i], sizeof(ViewUbo));

    // ---- commands
    vkResetCommandBuffer(fr.cmd, 0);
    VkCommandBufferBeginInfo bi{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
    bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    vkBeginCommandBuffer(fr.cmd, &bi);
    recordFrame(fr.cmd, fp, *target);
    vkEndCommandBuffer(fr.cmd);
    fr.queriesValid = queryPool_ != VK_NULL_HANDLE;

    VkSemaphoreSubmitInfo waitInfo{VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO};
    waitInfo.semaphore = fr.acquired;
    waitInfo.stageMask = VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT;
    VkSemaphoreSubmitInfo signalInfo{VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO};
    signalInfo.semaphore = renderDone_[imageIndex % 16];
    signalInfo.stageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
    VkCommandBufferSubmitInfo cbi{VK_STRUCTURE_TYPE_COMMAND_BUFFER_SUBMIT_INFO};
    cbi.commandBuffer = fr.cmd;
    VkSubmitInfo2 si{VK_STRUCTURE_TYPE_SUBMIT_INFO_2};
    si.commandBufferInfoCount = 1;
    si.pCommandBufferInfos = &cbi;
    if (!offscreen()) {
        si.waitSemaphoreInfoCount = 1;
        si.pWaitSemaphoreInfos = &waitInfo;
        si.signalSemaphoreInfoCount = 1;
        si.pSignalSemaphoreInfos = &signalInfo;
    }
    VkResult sr = vkQueueSubmit2(g.queue, 1, &si, fr.fence);
    if (sr != VK_SUCCESS) {
        logf("vkQueueSubmit2 failed (%d)", static_cast<int>(sr));
        return Result::Error;
    }
    Result result = Result::Ok;
    if (!offscreen()) {
        VkPresentInfoKHR pi{VK_STRUCTURE_TYPE_PRESENT_INFO_KHR};
        pi.waitSemaphoreCount = 1;
        pi.pWaitSemaphores = &signalInfo.semaphore;
        pi.swapchainCount = 1;
        pi.pSwapchains = &g.swap.handle;
        pi.pImageIndices = &imageIndex;
        VkResult pr = vkQueuePresentKHR(g.queue, &pi);
        if (pr == VK_ERROR_OUT_OF_DATE_KHR || pr == VK_SUBOPTIMAL_KHR || suboptimal) {
            result = Result::NeedResize;
        } else if (pr != VK_SUCCESS) {
            logf("vkQueuePresentKHR failed (%d)", static_cast<int>(pr));
            result = Result::Error;
        }
    }
    frameIndex_ = (frameIndex_ + 1) % kFrames;
    ++frameCounter_;
    return result;
}

bool Renderer::readPixels(std::vector<uint8_t>& rgba, uint32_t& w, uint32_t& h) {
    if (!offscreen() || !readbackValid_) return false;
    for (FrameRes& f : frames_) vkWaitForFences(gpu_->dev, 1, &f.fence, VK_TRUE, UINT64_MAX);
    w = width_;
    h = height_;
    rgba.resize(static_cast<size_t>(w) * h * 4);
    std::memcpy(rgba.data(), readback_.mapped, rgba.size());
    return true;
}

}  // namespace hr
