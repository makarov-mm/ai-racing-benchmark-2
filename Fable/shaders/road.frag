#version 460
#extension GL_GOOGLE_include_directive : require
#define HR_FRAGMENT
#include "common.glsl"
// Road surface: asphalt with paint, wear, cracks, patches, rubber and standing water; kerbs; verges.
// vUV = (lateral position d, arc length s) in metres. vMat.x = surface kind.
// vColor: r = (half width - 4) / 2.5, g = coarse dampness (unused here), b = rubber on the driving line, a = sky visibility.
// Water comes from the shared depth field (uWater, millimetres): the same numbers the tyres, the AI
// and the spray use. It is shaded in three stages: damp stone (darker, texture intact), a film that
// drowns the fine relief first, and smooth pools that mirror the scene by the Fresnel law.
// The RT variant (-DRT) traces the mirror ray of the water; the raster variant uses the mirrored-
// camera texture of the nearest group of pools and falls back to the sky elsewhere.
#ifdef RT
#include "rt.glsl"
#endif
layout(location = 0) in vec3 vWorld;
layout(location = 1) in vec3 vNormal;
layout(location = 2) in vec2 vUV;
layout(location = 3) in vec4 vColor;
layout(location = 4) flat in uvec4 vMat;
layout(location = 5) in vec3 vLocal;
layout(location = 0) out vec4 outColor;

float box(float x, float c, float hw, float aa) { return 1.0 - smoothstep(hw - aa, hw + aa, abs(x - c)); }

void main() {
    uint kind = vMat.x;
    float d = vUV.x, s = vUV.y;
    float trackLen = F.timeInfo.w;
    float sRel = s > trackLen * 0.5 ? s - trackLen : s;   // signed distance from the start line
    vec3 Ng = normalize(vNormal);
    vec3 N = Ng;
    vec3 Vv = normalize(V.camPos.xyz - vWorld);
    float vis = vColor.a;
    float dist = length(V.camPos.xyz - vWorld);
    vec2 aa = vec2(fwidth(d), fwidth(s)) * 0.75 + 0.004;
    float n1 = texture(uNoise, vec2(d, s) * 0.011).r;
    float n2 = texture(uNoise, vec2(d, s) * 0.057 + 0.31).g;
    float n3 = texture(uNoise, vec2(d, s) * 0.31).b;
    float grain = texture(uNoise, vec2(d, s) * 1.7).a;

    vec3 albedo;
    float rough = 0.9, ao = 1.0;
    float damp = 0.0, film = 0.0, pool = 0.0, depthMm = -4.0;
    vec2 nxy = vec2(0.0);
    float nStrength = 1.0;

    if (kind == 0u) {
        // --- asphalt: two rotated scales blended by noise hide the tiling
        vec2 uvA = vec2(d, s) / 4.0;
        vec2 uvB = vec2(0.82 * d - 0.57 * s, 0.57 * d + 0.82 * s) / 6.7 + 0.37;
        float m = smoothstep(0.35, 0.65, n2);
        vec4 a = mix(texture(uAlbedo, vec3(uvA, 0.0)), texture(uAlbedo, vec3(uvB, 0.0)), m);
        vec4 nm = mix(texture(uNormalMap, vec3(uvA, 0.0)), texture(uNormalMap, vec3(uvB, 0.0)), m);
        albedo = a.rgb * (1.05 + 0.34 * n1);
        rough = a.a;
        nxy = nm.xy * 2.0 - 1.0;
        ao = nm.a;
        // --- repair patches: rectangles of fresher, darker asphalt with tar-sealed edges
        vec2 cell = vec2(d / 2.9, s / 13.0);
        vec2 id = floor(cell);
        float pick = hash12(id + 17.0);
        vec2 f = fract(cell);
        vec2 lo = vec2(0.10 + 0.25 * hash12(id + 3.0), 0.08 + 0.3 * hash12(id + 5.0));
        vec2 hi = vec2(0.90 - 0.25 * hash12(id + 7.0), 0.92 - 0.3 * hash12(id + 9.0));
        float inside = step(lo.x, f.x) * step(f.x, hi.x) * step(lo.y, f.y) * step(f.y, hi.y) * step(0.90, pick);
        vec2 edge = min(abs(f - lo), abs(f - hi)) * vec2(2.9, 13.0);
        float seam = inside * (1.0 - smoothstep(0.02, 0.05, min(edge.x, edge.y)));
        albedo *= mix(1.0, 0.72, inside);
        // --- cracks: thin noise contours, sealed dark
        float cr = abs(texture(uNoise, vec2(d, s) * 0.043 + 0.7).r - 0.5);
        float crack = (1.0 - smoothstep(0.004, 0.011 + aa.x * 0.05, cr)) * smoothstep(0.55, 0.75, n1) * (1.0 - smoothstep(60.0, 140.0, dist));
        float tar = max(seam, crack);
        albedo = mix(albedo, vec3(0.012), tar * 0.85);
        rough = mix(rough, 0.72, tar);        // matt bitumen: a glossy seal turned into white lines against the low sun
        // --- rubber laid down on the driving line
        float rubber = vColor.b;
        rubber *= 0.65 + 0.7 * n2;
        albedo *= 1.0 - 0.48 * saturate(rubber);
        rough = mix(rough, 0.62, 0.5 * saturate(rubber));

        // --- paint
        float hw = vColor.r * 2.5 + 4.0;
        float paint = 0.0;
        paint = max(paint, box(abs(d), hw - 0.28, 0.075, aa.x));                       // edge lines
        float dash = step(fract(s / 9.0), 0.333);
        paint = max(paint, box(d, 0.0, 0.06, aa.x) * dash);                            // centre dashes
        vec3 paintCol = vec3(0.80, 0.80, 0.77);
        // start / finish: chequered band and grid boxes
        float chk = box(sRel, 0.0, 0.5, aa.y) * step(abs(d), hw - 0.05);
        if (chk > 0.0) {
            float c = mod(floor(d / 0.5) + floor((sRel + 0.5) / 0.5), 2.0);
            paintCol = mix(paintCol, vec3(c > 0.5 ? 0.82 : 0.015), chk);
            paint = max(paint, chk);
        }
        if (sRel < -9.0 && sRel > -80.0) {
            float k = floor((-sRel - 9.8) / 8.0);
            float slotS = -(9.8 + k * 8.0) - 2.0;                  // front line of slot k
            float slotD = mod(k, 2.0) < 0.5 ? -1.75 : 1.75;
            float front = box(sRel, slotS, 0.06, aa.y) * box(d, slotD, 1.25, aa.x);
            float sides = box(abs(d - slotD), 1.25, 0.06, aa.x) * box(sRel, slotS - 0.9, 0.9, aa.y);
            paint = max(paint, max(front, sides));
        }
        // wear: paint flakes off, more so where the rubber is
        float wear = smoothstep(0.30, 0.75, n3 * 0.6 + grain * 0.5 + rubber * 0.35 - 0.12);
        paint *= 1.0 - 0.75 * wear;
        albedo = mix(albedo, paintCol * (0.85 + 0.3 * n2), paint);
        rough = mix(rough, 0.55, paint);
        nStrength = mix(1.0, 0.45, paint);

        // --- water: depth field in millimetres plus the micro relief of the aggregate, which decides
        // which stones still stand out of a thin film (this breaks the edge of every pool up)
        depthMm = waterDepthMm(s, d);
        float relief = (grain - 0.5) * 1.3 + (n3 - 0.5) * 0.8;
        damp = smoothstep(-4.0, -0.5, depthMm + relief * 0.7);
        film = smoothstep(-0.30, 1.2, depthMm + relief);
        pool = smoothstep(1.3, 3.4, depthMm + relief * 0.3);
        albedo *= mix(1.0, 0.54, damp);               // wet stone is darker; paint, cracks and repairs stay readable
        albedo *= mix(1.0, 0.82, pool);
        rough = mix(rough, 0.62, damp * 0.5);
        nStrength *= 1.0 - film * (0.45 + 0.55 * pool);   // the film smooths the surface as it gets deeper
        // far away the per-pixel normal noise of dry asphalt aliases into sparkle against the sun
        nStrength *= 1.0 - 0.55 * smoothstep(18.0, 70.0, dist);
    } else if (kind == 1u) {
        // --- kerb: red / white blocks, ribbed, scuffed
        vec2 uv = vec2(d, s) / 3.0;
        vec4 a = texture(uAlbedo, vec3(uv, 1.0));
        vec4 nm = texture(uNormalMap, vec3(uv, 1.0));
        float block = step(fract(s / 2.0), 0.5);
        vec3 pc = mix(vec3(0.80, 0.80, 0.78), vec3(0.62, 0.035, 0.03), block);
        float scuff = smoothstep(0.35, 0.8, n3 * 0.7 + grain * 0.45);
        albedo = mix(pc, a.rgb * 0.8, scuff * 0.55) * (0.85 + 0.3 * n2);
        albedo *= 1.0 - 0.35 * smoothstep(0.45, 0.8, n2) * (1.0 - block * 0.3);   // tyre marks
        float rib = fract(s * 2.0);
        nxy = nm.xy * 2.0 - 1.0 + vec2(0.0, (rib < 0.5 ? 0.35 : -0.35) * (1.0 - smoothstep(25.0, 70.0, dist)));
        rough = 0.6;
        ao = mix(1.0, 0.8, smoothstep(0.42, 0.5, abs(rib - 0.5)));
    } else if (kind == 2u || kind == 3u) {
        // --- gravel shoulder / grass verge
        float lay = kind == 2u ? 4.0 : 3.0;
        vec2 uv = vWorld.xz / (kind == 2u ? 2.0 : 3.0);
        vec4 a = texture(uAlbedo, vec3(uv, lay));
        vec4 nm = texture(uNormalMap, vec3(uv, lay));
        albedo = a.rgb * (0.85 + 0.3 * n1);
        if (kind == 3u) {
            vec4 dirt = texture(uAlbedo, vec3(vWorld.xz / 3.0, 5.0));
            albedo = mix(albedo * mix(vec3(0.9, 1.0, 0.8), vec3(1.2, 1.08, 0.8), n1), dirt.rgb * 0.8, smoothstep(0.5, 0.75, n2));
        }
        rough = a.a;
        nxy = nm.xy * 2.0 - 1.0;
        ao = nm.a;
    } else {
        // --- concrete walkway of the gallery
        vec2 uv = vec2(d, s) / 3.0;
        vec4 a = texture(uAlbedo, vec3(uv, 1.0));
        vec4 nm = texture(uNormalMap, vec3(uv, 1.0));
        albedo = a.rgb * (0.8 + 0.3 * n1);
        rough = a.a;
        nxy = nm.xy * 2.0 - 1.0;
        ao = nm.a;
    }

    // tangent frame of the road: lateral and longitudinal directions follow the uv derivatives
    N = perturbNormal(Ng, vWorld, kind >= 2u && kind <= 3u ? vWorld.xz : vec2(d, s), nxy, nStrength);

    float shadow = sunShadow(vWorld, Ng) * smoothstep(0.25, 0.6, vis);
    float contact = carContact(vWorld);
    vec3 sunE = F.sunColor.rgb * shadow * mix(contact, 1.0, 0.25);
    vec3 color = brdf(N, Vv, F.sunDir.xyz, albedo, max(rough, 0.5), 0.0, sunE);
    // shadowed asphalt keeps its texture: sky fill plus light bounced from the sunlit surroundings
    color += albedo * (ambientLight(N, vis) * 1.18 + F.sunColor.rgb * 0.016 * vis) * ao * contact;
    color += localLights(vWorld, N, Vv, albedo, rough, 0.0);

    // faint sheen of the dry surface
    float NoV = max(dot(N, Vv), 0.0);
    vec3 R = reflect(-Vv, N);
    color += skyRadiance(normalize(mix(R, N, rough * rough))) * vis * envBRDF(vec3(0.03), rough, NoV) * 0.25 * contact * (1.0 - film);

    if (film > 0.01) {
        // --- the water surface: geometric normal plus wind ripples that grow with the depth
        float t = F.timeInfo.x;
        vec2 rp = vec2(d, s);
        vec2 rip = (texture(uNoise, rp * 0.83 + vec2(0.031, 0.022) * t).rg - 0.5) + (texture(uNoise, rp * 2.3 - vec2(0.045, 0.036) * t).gb - 0.5) * 0.5;
        float ripK = (0.006 + 0.022 * pool) * (1.0 - 0.6 * smoothstep(25.0, 90.0, dist));
        vec3 Nw = normalize(mix(N, Ng, 0.55 + 0.45 * pool));
        {
            vec3 T = normalize(dFdx(vWorld) * dFdy(d) - dFdy(vWorld) * dFdx(d) + 1e-9);   // along s
            vec3 B = normalize(cross(Ng, T));                                               // across
            Nw = normalize(Nw + (T * rip.x + B * rip.y) * ripK * 2.0);
        }
        float NwV = max(dot(Nw, Vv), 1e-3);
        float Fw = 0.02 + 0.98 * pow(1.0 - NwV, 5.0);              // water: n = 1.33
        vec3 Rw = reflect(-Vv, Nw);
        if (dot(Rw, Ng) < 0.02) Rw = normalize(Rw + Ng * (0.02 - dot(Rw, Ng)));   // never below the road
        vec3 reflW = skyWithClouds(Rw, 0.0) * vis;                  // environment fallback (far away, steep, outside the mirror pass)
        float traced = 0.0;
#ifdef RT
        if (F.rtInfo.x > 0.5 && V.camPos.w < 0.5 && dist < F.rtInfo.z && Fw * film > 0.004) {
            float hitT;
            // A ray turns by twice the tilt of the surface and then travels a long way: the ripples that only
            // nudge the mirrored-camera image would shred a traced image. Standing water is traced with a calm
            // surface (a third of the ripple tilt), so nearby cars stay sharp in still pools.
            vec3 Nc = normalize(mix(Ng, Nw, 0.34));
            vec3 Rc = reflect(-Vv, Nc);
            if (dot(Rc, Ng) < 0.02) Rc = normalize(Rc + Ng * (0.02 - dot(Rc, Ng)));
            reflW = rtReflection(vWorld, Ng, Rc, 0.03, F.rtInfo.y, RT_MASK_ALL, hitT);
            traced = 1.0;
        }
#endif
        if (traced < 0.5 && V.camPos.w < 0.5 && F.wetCenter.w > 0.0 && F.misc.w > 0.5) {
            // raster path: the scene rendered by a camera mirrored in the plane of this group of pools
            float near = 1.0 - smoothstep(F.wetCenter.w * 0.8, F.wetCenter.w, length(vWorld - F.wetCenter.xyz));
            float onPlane = 1.0 - smoothstep(0.12, 0.40, abs(dot(vec4(vWorld, 1.0), F.wetPlane)));
            vec2 suv = gl_FragCoord.xy * F.screenInfo.zw + (Nw.xz - Ng.xz) * 0.35;
            vec3 planar = textureLod(uPlanar, suv, (1.0 - pool) * 2.0 * F.misc.y / 4.0).rgb;
            reflW = mix(reflW, planar, near * onPlane);
        }
        // sun glitter on the water, bounded so that single pixels cannot flash
        vec3 H = normalize(Vv + F.sunDir.xyz);
        float aW = mix(0.10, 0.045, pool);
        aW *= aW;
        float NoLw = saturate(dot(Nw, F.sunDir.xyz));
        float glint = min(D_GGX(saturate(dot(Nw, H)), aW) * V_SmithGGX(NwV, max(NoLw, 1e-3), aW), 90.0);
        vec3 spec = sunE * NoLw * (0.02 + 0.98 * pow(1.0 - saturate(dot(Vv, H)), 5.0)) * glint;
        // energy: what the surface reflects does not reach the road beneath
        float cover = film * mix(0.55, 1.0, pool);
        color = color * (1.0 - cover * Fw) + (reflW * Fw + spec) * cover * contact;
    }

    outColor = vec4(clamp(applyFog(color, vWorld), vec3(0.0), vec3(4000.0)), 1.0);
}
