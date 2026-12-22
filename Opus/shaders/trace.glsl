// Reflections by hardware ray queries: one to four rays per pixel; the hit is shaded with its own material, shadow, local lights and haze.
// Only the shaders of the ray-traced mode include this file, the raster mode never loads them.
#ifndef TRACE_GLSL
#define TRACE_GLSL

#extension GL_EXT_ray_query : require

// Hits use the light variants of the materials and choose mip levels by the width of the ray.
#define LITE
#define TRACED
#include "car_surface.glsl"
#include "foliage_surface.glsl"
#include "ground_surface.glsl"
#include "prop_surface.glsl"
#include "sea_surface.glsl"
#include "terrain_surface.glsl"

layout(set = 2, binding = 0) uniform accelerationStructureEXT sceneStructure;
layout(set = 2, binding = 1, std430) readonly buffer VertexBlock { uint vertexWords[]; };  // 8 words per vertex, see Vertex in src/world/mesh.hpp
layout(set = 2, binding = 2, std430) readonly buffer IndexBlock { uint indexWords[]; };
layout(set = 2, binding = 3, std430) readonly buffer RecordBlock { uvec2 records[]; };     // first index and kind of every geometry
layout(set = 2, binding = 4, std430) readonly buffer PlantBlock { vec4 plantWords[]; };    // position with scale; cos, sin, tint, sky

// Kinds of geometry; they match HitKind in src/gfx/ray_tracer.cpp.
const uint HIT_GROUND = 0u, HIT_TERRAIN = 1u, HIT_PROP = 2u, HIT_PLANT = 3u, HIT_CAR = 4u, HIT_GLASS = 5u;
const float REACH = 2500.0;    // m
const int MAX_CANDIDATES = 48;  // cut-out triangles examined along one ray

int cutouts = 0;               // cut-out triangles met by the last ray

struct Hit {
    float t;       // m, negative for a miss
    uint kind;
    uint object;   // number of the plant or the car
    vec3 position, normal;
    float ao;
    vec2 uv;
    vec4 color;
    vec3 local;    // position in the axes of the mesh
    float tile;    // size of the whole texture on this triangle, m
};

uvec3 triangleWords(uint record, uint primitive) {
    uint first = records[record].x + primitive * 3u;
    return uvec3(indexWords[first], indexWords[first + 1u], indexWords[first + 2u]) * 8u;
}
vec3 positionAt(uint word) { return uintBitsToFloat(uvec3(vertexWords[word], vertexWords[word + 1u], vertexWords[word + 2u])); }
vec4 normalAt(uint word) { return vec4(unpackSnorm2x16(vertexWords[word + 3u]), unpackSnorm2x16(vertexWords[word + 4u])); }
vec2 uvAt(uint word) { return uintBitsToFloat(uvec2(vertexWords[word + 5u], vertexWords[word + 6u])); }
vec4 colorAt(uint word) { return unpackUnorm4x8(vertexWords[word + 7u]); }

float levelFor(float width, float tile, float texels) { return log2(max(width * texels / tile, 1.0)); }

// Leaves and wire mesh: a candidate counts only where its texture is opaque. Clear lamp covers let the ray through to the lamps.
bool opaqueAt(uint record, uint primitive, vec2 b, float width) {
    uvec3 at = triangleWords(record, primitive);
    if (records[record].y == HIT_GLASS) return colorAt(at.x).a > WINDOW_OPACITY;
    vec2 uv = uvAt(at.x) * (1.0 - b.x - b.y) + uvAt(at.y) * b.x + uvAt(at.z) * b.y;
    if (records[record].y == HIT_PLANT) {
        float level = min(levelFor(width, 1.3, float(textureSize(foliageMaps, 0).x)), 4.0);
        return textureLod(foliageMaps, vec3(uv, colorAt(at.x).a * 255.0), level).a > 0.45;
    }
    // The wire mesh is thin: once its threads are finer than the ray, the averaged alpha lets everything through.
    return textureLod(signMap, uv, levelFor(width, 8.0, float(textureSize(signMap, 0).x))).a > 0.5;
}

// width is the footprint of the pixel on the reflecting surface, spread its growth per metre of the ray.
Hit follow(vec3 origin, vec3 dir, float width, float spread) {
    rayQueryEXT ray;
    rayQueryInitializeEXT(ray, sceneStructure, gl_RayFlagsNoneEXT, 0xFF, origin, 0.0, dir, REACH);
    int candidates = 0;
    while (rayQueryProceedEXT(ray)) {
        if (rayQueryGetIntersectionTypeEXT(ray, false) != gl_RayQueryCandidateIntersectionTriangleEXT) continue;
        uint record = rayQueryGetIntersectionInstanceShaderBindingTableRecordOffsetEXT(ray, false) + uint(rayQueryGetIntersectionGeometryIndexEXT(ray, false));
        if (++candidates > MAX_CANDIDATES ||
            opaqueAt(record, uint(rayQueryGetIntersectionPrimitiveIndexEXT(ray, false)), rayQueryGetIntersectionBarycentricsEXT(ray, false), width + spread * rayQueryGetIntersectionTEXT(ray, false)))
            rayQueryConfirmIntersectionEXT(ray);
    }
    cutouts = candidates;
    Hit hit;
    hit.t = -1.0;
    if (rayQueryGetIntersectionTypeEXT(ray, true) != gl_RayQueryCommittedIntersectionTriangleEXT) return hit;

    uint record = rayQueryGetIntersectionInstanceShaderBindingTableRecordOffsetEXT(ray, true) + uint(rayQueryGetIntersectionGeometryIndexEXT(ray, true));
    uvec3 at = triangleWords(record, uint(rayQueryGetIntersectionPrimitiveIndexEXT(ray, true)));
    vec2 b = rayQueryGetIntersectionBarycentricsEXT(ray, true);
    vec3 weight = vec3(1.0 - b.x - b.y, b);
    mat4x3 toWorld = rayQueryGetIntersectionObjectToWorldEXT(ray, true);
    vec3 p0 = positionAt(at.x), p1 = positionAt(at.y), p2 = positionAt(at.z);
    vec2 uv0 = uvAt(at.x), uv1 = uvAt(at.y), uv2 = uvAt(at.z);
    vec4 normal = normalAt(at.x) * weight.x + normalAt(at.y) * weight.y + normalAt(at.z) * weight.z;

    hit.t = rayQueryGetIntersectionTEXT(ray, true);
    hit.kind = records[record].y;
    hit.object = uint(rayQueryGetIntersectionInstanceCustomIndexEXT(ray, true));
    hit.position = origin + dir * hit.t;
    hit.local = p0 * weight.x + p1 * weight.y + p2 * weight.z;
    hit.normal = normalize(mat3(toWorld) * normal.xyz);
    // Props and cars are two-sided. The road, the slopes and the soft normals of the crowns keep their side.
    vec3 cross01 = cross(p1 - p0, p2 - p0);
    if ((hit.kind == HIT_PROP || hit.kind >= HIT_CAR) && dot(mat3(toWorld) * cross01, dir) > 0.0) hit.normal = -hit.normal;
    hit.ao = normal.w;
    hit.uv = uv0 * weight.x + uv1 * weight.y + uv2 * weight.z;
    hit.color = colorAt(at.x) * weight.x + colorAt(at.y) * weight.y + colorAt(at.z) * weight.z;
    vec2 du = uv1 - uv0, dv = uv2 - uv0;
    hit.tile = sqrt(length(cross01) / max(abs(du.x * dv.y - du.y * dv.x), 1e-9));
    return hit;
}

// Light that leaves the hit towards the reflecting surface. A second reflection is not traced: hits mirror only a plain picture of the surroundings.
vec3 shadeHit(Hit hit, vec3 dir) {
    vec3 v = -dir;
    float away = length(hit.position - view.cameraPosition.xyz);
    float baked = smoothstep(frame.cascadeInfo[3].x * 0.8, frame.cascadeInfo[3].x, away);  // beyond the shadow maps the vertices know the sun
    if (hit.kind == HIT_GROUND) {
        Ground g = groundSurface(hit.uv, hit.position, hit.normal, hit.color);
        vec3 color = shadeSurface(g.surface, hit.position, v, mix(1.0, hit.color.g, baked));
        return g.cover > 0.002 ? waterLayer(color, g.cover, hit.position, v, hit.normal, hit.normal, g.surface.sky, 0.0) : color;
    }
    if (hit.kind == HIT_TERRAIN) return shadeSurface(terrainSurface(hit.position, hit.normal, hit.uv, hit.color, away), hit.position, v, mix(1.0, hit.color.g, baked));
    if (hit.kind == HIT_PROP) return shadeSurface(propSurface(hit.color, hit.position, hit.normal, hit.uv, hit.ao, hit.tile), hit.position, v, 1.0);
    if (hit.kind == HIT_PLANT) {
        vec4 turn = plantWords[hit.object * 2u + 1u];
        float layer = hit.color.a * 255.0, level = min(levelFor(rayWidth, 1.3, float(textureSize(foliageMaps, 0).x)), 6.0);
        vec3 at = vec3(hit.uv, layer);
        return shadeSurface(foliageSurface(textureLod(foliageMaps, at, level).rgb, textureLod(foliageNormals, at, level), hit.normal, v, vec3(hit.color.r, turn.z, turn.w), layer), hit.position, v, 1.0);
    }
    float sky = frame.cars[hit.object].center.w;
    vec3 r = reflect(dir, hit.normal);
    if (hit.kind == HIT_GLASS) return windowRadiance(hit.normal, v, sky);
    CarPoint p;
    p.material = int(hit.color.a * 255.0 + 0.5);
    p.world = hit.position;
    p.view = v;
    p.normal = hit.normal;
    p.look = carLook(p.material, hit.color.rgb * hit.color.rgb, hit.uv, hit.local, frame.cars[hit.object].lamps.xyz, hit.tile, p.sheen);
    p.occlusion = abs(hit.ao);
    p.sky = sky;
    p.shadow = sunShadow(hit.position, hit.normal);
    p.alpha = max(sq(p.look.roughness), 0.003);
    return shadeCar(p, surroundings(r, p.look.roughness) * sky, surroundings(r, 0.06) * sky, mix(1.0, p.occlusion, 0.65), vec3(0.0));
}

// Radiance that arrives from the direction dir. The ray starts above the face of the surface by a margin that grows with the distance to the eye.
vec3 reflectedRadiance(vec3 surface, vec3 face, vec3 dir, float depth, float width, float spread) {
    vec3 origin = surface + face * (0.0015 + 0.0004 * depth);
    Hit hit = follow(origin, dir, width, spread);
    // The sea is a plane, not a mesh: whatever lies below it, the bed included, is covered.
    float sea = dir.y < -1e-4 ? -origin.y / dir.y : -1.0;
    if (sea > 0.0 && (hit.t < 0.0 || sea < hit.t)) {
        rayWidth = width + spread * sea;
        vec3 p = origin + dir * sea;
        return hazeBetween(seaRadiance(p, -dir, sea), origin, p);
    }
    if (hit.t < 0.0) return skyWithoutSun(dir, log2(max(spread * float(textureSize(skyMap, 0).x) / 1.57, 1.0)));
    rayWidth = width + spread * hit.t;
    return hazeBetween(shadeHit(hit, dir), origin, hit.position);
}

// ---------------------------------------------------------------- the reflecting surface

layout(location = 0) out vec4 outRadiance;  // a marks car bodies: only they feed the blurred levels
layout(location = 1) out vec4 outGuide;     // normal and view depth: the key for the reconstruction in the main pass

// The resolved depth of the picture tells whether this surface is visible at all. The tolerance covers the other sample position and the lower resolution.
bool hiddenBehindScene(float depth, float slope) {
    float front = view.cameraPosition.w / max(textureLod(depthMap, gl_FragCoord.xy * view.viewport.zw, 0.0).r, 1e-7);
    return depth > front + 0.02 + 0.004 * depth + 2.0 * slope;
}

float viewDepth(vec3 world) { return dot(world - view.cameraPosition.xyz, view.cameraForward.xyz); }

// The reflecting surface inside one pixel, all derivatives taken before any fragment is discarded.
struct Mirror {
    vec3 position, dx, dy;       // surface and its change over the pixel
    vec3 dir, dirX, dirY;        // reflected direction and its change
    vec3 face;                   // normal of the triangle, towards the viewer
    float depth, slope;
};
Mirror mirrorAt(vec3 world, vec3 v, vec3 n) {
    Mirror m;
    m.position = world;
    m.dx = dFdx(world);
    m.dy = dFdy(world);
    m.dir = reflect(-v, n);
    m.dirX = dFdx(m.dir);
    m.dirY = dFdy(m.dir);
    m.face = normalize(cross(m.dx, m.dy));
    if (dot(m.face, v) < 0.0) m.face = -m.face;
    m.depth = viewDepth(world);
    m.slope = fwidth(m.depth);
    return m;
}

// A flat mirror needs one ray per pixel. Up to four share it where a curved panel squeezes a wide view into a few pixels,
// and where the first ray meets leaves or wire mesh, which are finer than a pixel and would sparkle.
vec3 traceMirror(Mirror m) {
    const vec2 grid[4] = vec2[4](vec2(-0.125, -0.375), vec2(0.375, -0.125), vec2(-0.375, 0.125), vec2(0.125, 0.375));
    float width = max(length(m.dx), length(m.dy)), spread = max(length(m.dirX), length(m.dirY));
    float pixel = 2.0 * view.cameraForward.w * view.viewport.w;  // angle between neighbouring view rays
    int most = int(push.params2.x + 0.5), count = min(spread > 6.0 * pixel ? 4 : spread > 2.5 * pixel ? 2 : 1, most);
    vec3 sum = vec3(0.0);
    for (int i = 0; i < count; ++i) {
        float share = count == 4 ? 0.5 : count == 2 ? 0.7 : 1.0;
        vec2 o = count == 1 ? vec2(0.0) : count == 2 ? grid[i * 3] : grid[i];
        vec3 dir = m.dir + m.dirX * o.x + m.dirY * o.y;
        // Interpolated normals may send a ray below its own triangle: it is lifted back above the face.
        dir = normalize(dir + m.face * max(0.02 - dot(dir, m.face), 0.0));
        sum += min(reflectedRadiance(m.position + m.dx * o.x + m.dy * o.y, m.face, dir, m.depth, width * share, spread * share), vec3(48.0));
        if (i == 0 && cutouts > 0) count = most;
    }
    return sum / float(count);
}

void store(vec3 radiance, vec3 normal, float depth, float body) {
    outRadiance = vec4(radiance, body);
    outGuide = vec4(normal, depth);
}

#endif
