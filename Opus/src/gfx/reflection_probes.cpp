#include "gfx/reflection_probes.hpp"

#include <algorithm>
#include <cmath>

namespace kromka::gfx {
namespace {

constexpr VkFormat kColorFormat = VK_FORMAT_R16G16B16A16_SFLOAT, kDepthFormat = VK_FORMAT_D32_SFLOAT;

struct FaceAxes {
    Vec3 forward, up;
};
constexpr std::array<FaceAxes, 6> kFaces{{{{1, 0, 0}, {0, 1, 0}}, {{-1, 0, 0}, {0, 1, 0}}, {{0, 1, 0}, {0, 0, -1}}, {{0, -1, 0}, {0, 0, 1}}, {{0, 0, 1}, {0, 1, 0}}, {{0, 0, -1}, {0, 1, 0}}}};
// The top face shows on roofs and bonnets, the bottom one hardly anywhere.
constexpr std::array<float, 6> kFaceWeight{1.0f, 1.0f, 1.8f, 0.35f, 1.0f, 1.0f};

ViewData faceView(const Vec3& center, std::size_t face, std::uint32_t size) {
    const auto& [forward, up] = kFaces[face];
    ViewData v;
    // Cube maps are left-handed: the picture is mirrored, and the winding of the triangles flips with it.
    v.viewProj = Mat4::scale({-1, 1, 1}) * perspectiveReversedInfinite(kPi<float> / 2, 1.0f, ReflectionProbes::kNear) * viewMatrix(center, forward, up);
    v.inverseViewProj = inverse(v.viewProj);
    v.cameraPosition = {center, ReflectionProbes::kNear};
    const Vec3 right = normalize(cross(forward, up));
    v.cameraForward = {forward, 1};
    v.cameraRight = {right, 1};
    v.cameraUp = {cross(right, forward), 1};
    v.viewport = {float(size), float(size), 1.0f / float(size), 1.0f / float(size)};
    return v;
}

}  // namespace

ReflectionProbes::ReflectionProbes(Device& device, PipelineLibrary& pipelines, const Samplers& samplers, std::span<const std::uint32_t, kMaxCars> sizes) : device_(device), pipelines_(pipelines) {
    filter_ = pipelines.compute("cube_filter.comp");
    for (std::size_t car = 0; car < kMaxCars; ++car) {
        const std::uint32_t size = sizes[car];
        images_[car] = device.createImage({kColorFormat, size, size, kLevels, 6, VK_SAMPLE_COUNT_1_BIT, VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_STORAGE_BIT, true,
                                           true, VK_FORMAT_UNDEFINED, "Car cube map"});
        depths_[car] = device.createImage({kDepthFormat, size, size, 1, 1, VK_SAMPLE_COUNT_1_BIT, VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT, false, false, VK_FORMAT_UNDEFINED, "Cube map depth"});
        for (std::uint32_t face = 0; face < 6; ++face) faceViews_[car][face] = device.createView(images_[car], VK_IMAGE_VIEW_TYPE_2D, {0, 1, face, 1});
        for (std::uint32_t mip = 1; mip < kLevels; ++mip) {
            const VkImageView source = device.createView(images_[car], VK_IMAGE_VIEW_TYPE_CUBE, {mip - 1, 1});
            const VkImageView target = device.createView(images_[car], VK_IMAGE_VIEW_TYPE_2D_ARRAY, {mip, 1});
            filterSets_[car][mip - 1] = pipelines.allocatePassSet();
            pipelines.writePass(filterSets_[car][mip - 1], std::array{PassInput::sampled(0, source, samplers.clamp), PassInput::storage(6, target)});
        }
    }
    device.immediate([&](VkCommandBuffer cmd) {
        for (const Image& image : images_) barrier(cmd, image, use::kNone, use::kSampled);
    });
}

ReflectionProbes::~ReflectionProbes() {
    for (auto& sets : filterSets_)
        for (const VkDescriptorSet set : sets) pipelines_.freePassSet(set);
    for (std::size_t car = 0; car < kMaxCars; ++car) {
        device_.destroy(images_[car]);
        device_.destroy(depths_[car]);
    }
}

std::span<const ReflectionProbes::Face> ReflectionProbes::plan(std::span<const Subject> subjects, int budget) {
    planned_.clear();
    const auto add = [&](std::size_t car, std::size_t face) {
        Car& c = cars_[car];
        c.positions[face] = {subjects[car].center, 0};
        c.age[face] = 0;
        planned_.push_back({std::uint32_t(car), std::uint32_t(face), faceView(subjects[car].center, face, images_[car].desc.width)});
    };
    struct Candidate {
        float score{};
        std::size_t car{}, face{};
    };
    std::vector<Candidate> candidates;
    for (std::size_t i = 0; i < std::min(subjects.size(), std::size_t(kMaxCars)); ++i) {
        Car& c = cars_[i];
        if (c.generation != subjects[i].generation) c.ready = false;
        if (subjects[i].importance <= 0) continue;
        if (!c.ready) {
            c.ready = true;
            c.generation = subjects[i].generation;
            for (std::size_t face = 0; face < 6; ++face) add(i, face);
            continue;
        }
        for (std::size_t face = 0; face < 6; ++face) candidates.push_back({float(++c.age[face]) * kFaceWeight[face] * std::sqrt(subjects[i].importance), i, face});
    }
    if (!planned_.empty()) return planned_;  // a fresh car already costs six faces
    std::ranges::sort(candidates, std::greater{}, &Candidate::score);
    for (std::size_t k = 0; k < std::min(candidates.size(), std::size_t(std::max(budget, 1))); ++k) add(candidates[k].car, candidates[k].face);
    return planned_;
}

void ReflectionProbes::record(VkCommandBuffer cmd, const std::function<void(std::size_t, const Target&)>& draw) {
    if (planned_.empty()) return;
    for (std::size_t k = 0; k < planned_.size(); ++k) {
        const Face& f = planned_[k];
        const Image& image = images_[f.car];
        barrier(cmd, image, use::kSampled, use::kColorWrite, {0, 1, f.face, 1});
        barrier(cmd, depths_[f.car], use::kDiscard, use::kDepthWrite);
        draw(k, {faceViews_[f.car][f.face], depths_[f.car].view, image.extent()});
        barrier(cmd, image, use::kColorWrite, use::kSampled, {0, 1, f.face, 1});
    }
    // Roughness levels: each one is built from the previous with extra lobe width.
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, filter_);
    const auto alpha = [](std::uint32_t mip) { return sq(sq(float(mip) / float(kLevels - 1))); };
    for (std::size_t car = 0; car < kMaxCars; ++car) {
        // All refreshed faces of a level are computed by one dispatch, their numbers are packed three bits each.
        std::uint32_t faces = 0, count = 0;
        for (const Face& f : planned_)
            if (f.car == car) faces |= f.face << (3 * count++);
        if (count == 0) continue;
        for (std::uint32_t mip = 1; mip < kLevels; ++mip) {
            vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, pipelines_.layout(), 1, 1, &filterSets_[car][mip - 1], 0, nullptr);
            const std::uint32_t side = std::max(images_[car].desc.width >> mip, 1u);
            const float extra = std::sqrt(std::max(sq(alpha(mip)) - sq(alpha(mip - 1)), 1e-8f));
            barrier(cmd, images_[car], use::kSampled, use::kStorage, {mip, 1});
            const std::array<Vec4, 2> push{Vec4{float(side), float(faces), std::sqrt(extra), mip < 3 ? 12.0f : 24.0f}, Vec4{60, 0, 0, 0}};
            vkCmdPushConstants(cmd, pipelines_.layout(), VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT | VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(push), push.data());
            vkCmdDispatch(cmd, (side + 7) / 8, (side + 7) / 8, count);
            barrier(cmd, images_[car], use::kStorage, use::kSampled, {mip, 1});
        }
    }
}

}  // namespace kromka::gfx
