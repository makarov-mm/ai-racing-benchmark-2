// Ray-traced reflections with inline ray queries (included only by the *_rt shader variants;
// the raster variants never see this file, the acceleration structure or these buffers).
// One bounce: the surface that the reflected ray hits is shaded here with its own material,
// normal, sun light, shadow and ambient light; rays that leave the scene return the sky.
#extension GL_EXT_ray_query : require

struct RtEntry {        // one per bottom-level structure: static world, each tree type, each car part
    uvec4 indexBase;    // first index of geometry 0..2 in uRtIdx
    uvec4 info;         // x = first vertex in uRtVtx, y = kind (0 world, 1 vegetation, 2 car body / wheel, 3 glazing), z = car index
};
layout(set = 1, binding = 0) uniform accelerationStructureEXT uTlas;
layout(set = 1, binding = 1, std430) readonly buffer RtEntries { RtEntry e[]; } uRtEntries;
layout(set = 1, binding = 2, std430) readonly buffer RtIndices { uint i[]; } uRtIdx;
layout(set = 1, binding = 3, std430) readonly buffer RtVertices { uint w[]; } uRtVtx;   // 8 words per vertex (struct Vertex in mesh.h)

const uint RT_MASK_WORLD = 1u, RT_MASK_TREES = 2u, RT_MASK_CARS = 4u, RT_MASK_GLASS = 8u, RT_MASK_ALL = 255u;

struct RtVertex {
    vec3 p;
    vec3 n;
    vec2 uv;
    vec4 color;
    uvec4 mat;
};
RtVertex rtVertex(uint index) {
    uint b = index * 8u;
    RtVertex v;
    v.p = vec3(uintBitsToFloat(uRtVtx.w[b]), uintBitsToFloat(uRtVtx.w[b + 1u]), uintBitsToFloat(uRtVtx.w[b + 2u]));
    v.n = unpackSnorm4x8(uRtVtx.w[b + 3u]).xyz;
    v.uv = vec2(uintBitsToFloat(uRtVtx.w[b + 4u]), uintBitsToFloat(uRtVtx.w[b + 5u]));
    v.color = unpackUnorm4x8(uRtVtx.w[b + 6u]);
    uint m = uRtVtx.w[b + 7u];
    v.mat = uvec4(m & 255u, (m >> 8) & 255u, (m >> 16) & 255u, m >> 24);
    return v;
}

// Material and lighting of the hit point. 'dir' is the direction of the reflected ray.
vec3 rtShadeHit(vec3 P, vec3 dir, float t, uint custom, int geom, int prim, vec2 bary, mat4x3 w2o) {
    RtEntry e = uRtEntries.e[custom & 255u];
    uint ib = e.indexBase[geom] + uint(prim) * 3u;
    uint vb = e.info.x;
    RtVertex a = rtVertex(vb + uRtIdx.i[ib]), b = rtVertex(vb + uRtIdx.i[ib + 1u]), c = rtVertex(vb + uRtIdx.i[ib + 2u]);
    float w0 = 1.0 - bary.x - bary.y;
    vec3 Ns = normalize(normalize(a.n * w0 + b.n * bary.x + c.n * bary.y) * mat3(w2o));   // inverse transpose of the instance matrix
    // Which side was hit is decided by the triangle itself, not by the smooth normal: a ray that
    // skims a rounded bank can see a vertex normal that leans away from it although it hit the front.
    vec3 Ng = normalize(cross(b.p - a.p, c.p - a.p) * mat3(w2o));
    if (dot(Ng, Ns) < 0.0) Ng = -Ng;                      // winding does not matter: the side the vertex normals describe
    vec3 N = dot(Ng, dir) > 0.0 ? -Ns : Ns;               // back of a single-sided surface: shade it like the front
    float lean = dot(N, dir);
    if (lean > -0.03) N = normalize(N - dir * (lean + 0.03));   // keep the shading normal on the visible side
    vec2 uv = a.uv * w0 + b.uv * bary.x + c.uv * bary.y;
    vec4 col = a.color * w0 + b.color * bary.x + c.color * bary.y;
    uvec4 mat = a.mat;
    uint kind = e.info.y;
    vec3 albedo = toLinear(col.rgb), emissive = vec3(0.0);
    float rough = 0.85, metal = 0.0, vis = 1.0, gloss = 0.35;

    if (kind == 0u) {
        vis = col.a;
        if (geom == 0) {                            // barriers, buildings, gallery, signs (world.frag)
            uint mode = mat.x;
            float layer = float(mat.y);
            rough = float(mat.z) / 255.0;
            metal = float(mat.w) / 255.0;
            if (mode == 0u) {
                albedo *= textureLod(uAlbedo, vec3(uv, layer), 3.0).rgb;
                rough = saturate(rough * 2.0 * 0.7);
            } else if (mode == 1u) {
                vec3 bw = abs(N);
                vec2 puv = bw.y > max(bw.x, bw.z) ? P.xz : (bw.x > bw.z ? P.zy : P.xy);
                albedo *= textureLod(uAlbedo, vec3(puv / 4.0, layer), 3.0).rgb;
                rough = saturate(rough * 2.0 * 0.7);
            } else if (mode == 3u) {
                emissive = albedo * (rough * 16.0);
                if (mat.w > 0u) emissive *= mix(0.012, 1.0, step(float(mat.w) - 0.5, F.misc.z));
                albedo = vec3(0.02);
                rough = 0.35;
                metal = 0.0;
            } else if (mode == 6u || mode == 7u) {
                rough = 0.9;
                metal = 0.0;
            }
        } else if (geom == 1) {                     // road surfaces (road.frag); uv = (d, s)
            uint rk = mat.x;
            float d = uv.x, s = uv.y;
            if (rk == 0u) {
                albedo = textureLod(uAlbedo, vec3(uv / 4.0, 0.0), 3.0).rgb * 1.2;
                float hw = col.r * 2.5 + 4.0;
                float line = max(1.0 - smoothstep(0.06, 0.10, abs(abs(d) - (hw - 0.28))), (1.0 - smoothstep(0.05, 0.08, abs(d))) * step(fract(s / 9.0), 0.333));
                albedo = mix(albedo, vec3(0.70), line * 0.8);
                float mm = waterDepthMm(s, d);
                float damp = smoothstep(-4.0, -0.4, mm), cover = smoothstep(0.0, 1.5, mm);
                albedo *= mix(1.0, 0.5, damp);
                rough = mix(0.9, 0.08, cover);
                gloss = mix(0.25, 1.0, cover);
            } else if (rk == 1u) {
                albedo = mix(vec3(0.80, 0.80, 0.78), vec3(0.62, 0.035, 0.03), step(fract(s / 2.0), 0.5)) * 0.85;
                rough = 0.6;
            } else if (rk == 2u || rk == 3u) {
                albedo = textureLod(uAlbedo, vec3(P.xz / 3.0, rk == 2u ? 4.0 : 3.0), 3.0).rgb;
            } else {
                albedo = textureLod(uAlbedo, vec3(uv / 3.0, 1.0), 3.0).rgb * 0.9;
            }
        } else {                                    // terrain (terrain.frag): grass on the flats, rock on the cuts
            float slope = 1.0 - abs(Ns.y);
            float rockW = smoothstep(0.26, 0.46, slope);
            vec3 grass = textureLod(uAlbedo, vec3(P.xz / 13.7, 3.0), 3.0).rgb * vec3(1.0, 1.06, 0.75);
            vec3 rock = textureLod(uAlbedo, vec3(P.xz / 23.0 + P.y * 0.05, 2.0), 3.0).rgb;
            albedo = mix(grass, rock, rockW);
            rough = 0.9;
            gloss = 0.0;
        }
    } else if (kind == 1u) {                        // vegetation (tree.frag); the instance hue travels in the custom index
        float hue = float((custom >> 8) & 255u) / 255.0;
        albedo = toLinear(col.rgb * mix(vec3(0.80, 0.88, 0.78), vec3(1.16, 1.08, 0.86), hue));
        vec3 Pl = w2o * vec4(P, 1.0);               // position in the model of the tree: the same noise as the rasterised crown
        vec3 L = F.sunDir.xyz;
        vec3 lit;
        if (mat.x == 7u) {                          // bark
            albedo *= 0.65 + 0.7 * textureLod(uNoise, vec2(Pl.x + Pl.z, Pl.y) * 0.9, 0.0).r;
            lit = brdf(N, -dir, L, albedo, 0.9, 0.0, F.sunColor.rgb * sunShadow(P, N)) + albedo * ambientLight(N, 1.0) * col.a;
        } else {                                    // clumps of needles / leaves
            vec3 nz = textureLod(uNoise, Pl.xz * 0.9 + Pl.y * 0.37, 0.0).rgb - 0.5;
            vec3 nz2 = textureLod(uNoise, Pl.zy * 2.7 + Pl.x * 1.3, 0.0).gbr - 0.5;
            N = normalize(N + nz * 1.1 + nz2 * 0.5);
            albedo *= 0.75 + 0.5 * (nz.x + 0.5) * (nz2.y + 0.5) * 2.0;
            float wrap = saturate((dot(N, L) + 0.4) / 1.4);
            float back = pow(saturate(dot(dir, L)), 3.0) * 0.35;
            vec3 sun = F.sunColor.rgb * sunShadow(P, N) / PI;
            lit = albedo * sun * (wrap + back * vec3(1.1, 1.25, 0.6)) + albedo * ambientLight(N, 1.0) * (0.35 + 0.65 * col.a);
        }
        float fogV = min(1.0 - exp(-F.fogColor.w * t * 0.8), F.fogParams.w);
        return mix(lit, F.fogColor.rgb, fogV);
    } else if (kind == 2u) {                        // another car (car.frag)
        int ci = int(e.info.z);
        uint id = mat.x;
        rough = float(mat.y) / 255.0;
        metal = float(mat.z) / 255.0;
        vis = 0.4 + 0.6 * col.a;
        gloss = 1.0;
        if (id == 0u) {                             // paint under clear coat
            albedo *= F.carPaint[ci].rgb;
            vec3 base = albedo;
            // the same layers as car.frag: metallic base coat lit by the sun and mirroring its surroundings in
            // its own colour, pigment body colour, clear coat on top (sky only: there is no second bounce)
            float NoV = saturate(dot(N, -dir));
            float Fc = 0.04 + 0.96 * pow(1.0 - NoV, 5.0);
            vec3 sunP = F.sunColor.rgb * sunShadow(P, N);
            vec3 R2 = reflect(dir, N);
            vec3 around = skyRadiance(normalize(vec3(R2.x, abs(R2.y) * 0.6 + 0.12, R2.z)));
            vec3 lit = brdf(N, -dir, F.sunDir.xyz, base, 0.34, 0.85, sunP) + brdf(N, -dir, F.sunDir.xyz, base, 0.6, 0.0, sunP) * 0.55;
            lit += around * mix(vec3(0.04), base, 0.85) * vis;
            lit += base * ambientLight(N, vis) * 0.55;
            lit = lit * (1.0 - Fc) + skyRadiance(R2) * Fc * vis;
            float fogP = min(1.0 - exp(-F.fogColor.w * t * 0.8), F.fogParams.w);
            return mix(lit, F.fogColor.rgb, fogP);
        } else if (id == 6u) {                      // lamps
            uint ch = mat.w;
            vec4 Lc = F.carLights[ci];
            float k = ch == 1u ? Lc.x : (ch == 2u ? Lc.w + Lc.y * 2.6 : (ch == 3u ? Lc.y * 3.0 : Lc.z * 1.6));
            emissive = albedo * k * 7.0;
            albedo *= 0.15;
            rough = 0.12;
        } else if (id == 1u) {
            rough = 0.82;
            gloss = 0.2;
        }
    } else {                                        // glazing of another car
        albedo = toLinear(col.rgb) * 0.4;
        rough = 0.05;
        gloss = 1.0;
        vis = 1.0;
    }

    float shadow = sunShadow(P, N) * (kind == 0u ? smoothstep(0.25, 0.6, vis) : 1.0);
    float contact = kind == 0u ? carContact(P) : 1.0;
    vec3 color = brdf(N, -dir, F.sunDir.xyz, albedo, max(rough, 0.2), metal, F.sunColor.rgb * shadow * mix(contact, 1.0, 0.25));
    color += albedo * (1.0 - metal) * ambientLight(N, vis) * contact;
    // the hit surface's own gloss sees the analytic sky (no second bounce)
    vec3 f0 = mix(vec3(0.04), albedo, metal);
    float NoV = saturate(dot(N, -dir));
    vec3 R2 = reflect(dir, N);
    color += skyRadiance(normalize(mix(R2, N, rough * rough))) * envBRDF(f0, rough, NoV) * vis * gloss * contact;
    color += emissive;
    float fog = min(1.0 - exp(-F.fogColor.w * t * 0.8), F.fogParams.w);   // haze along the reflected ray
    return mix(color, F.fogColor.rgb, fog);
}

// Radiance arriving at 'origin' from direction 'dir'. hitT is the hit distance, or -1 for the sky.
// The origin is moved off the surface by an amount that grows with the distance to the camera
// (depth precision and tessellation errors grow with it too).
vec3 rtReflection(vec3 origin, vec3 Ng, vec3 dir, float tMin, float tMax, uint mask, out float hitT) {
    float camDist = length(V.camPos.xyz - origin);
    vec3 o = origin + Ng * (0.004 + camDist * 0.0006);
    rayQueryEXT rq;
    rayQueryInitializeEXT(rq, uTlas, gl_RayFlagsOpaqueEXT, mask, o, tMin, dir, tMax);
    while (rayQueryProceedEXT(rq)) {}
    if (rayQueryGetIntersectionTypeEXT(rq, true) == gl_RayQueryCommittedIntersectionTriangleEXT) {
        hitT = rayQueryGetIntersectionTEXT(rq, true);
        return rtShadeHit(o + dir * hitT, dir, hitT, uint(rayQueryGetIntersectionInstanceCustomIndexEXT(rq, true)), rayQueryGetIntersectionGeometryIndexEXT(rq, true),
                          rayQueryGetIntersectionPrimitiveIndexEXT(rq, true), rayQueryGetIntersectionBarycentricsEXT(rq, true),
                          rayQueryGetIntersectionWorldToObjectEXT(rq, true));
    }
    hitT = -1.0;
    return skyWithClouds(dir, 0.0);
}
