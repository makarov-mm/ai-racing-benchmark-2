// Material of the road, kerbs and verges, and the film of standing water above it.
#ifndef GROUND_SURFACE_GLSL
#define GROUND_SURFACE_GLSL

#include "reflection.glsl"
#include "water.glsl"

struct Layer {
    vec3 albedo;
    float roughness;
    vec2 slope;   // normal slope
    float height;
    float ao;
};

// tile is the size of the texture repeat in metres.
Layer fetch(float layer, vec2 meters, float tile, float strength) {
    vec3 uv = vec3(meters / tile, layer);
    vec4 a = PICK(albedoMaps, uv, tile), n = PICK(normalMaps, uv, tile);
    return Layer(a.rgb, a.a, (n.xy * 2.0 - 1.0) * strength, n.z, n.w);
}
Layer mixLayers(Layer a, Layer b, float t) {
    return Layer(mix(a.albedo, b.albedo, t), mix(a.roughness, b.roughness, t), mix(a.slope, b.slope, t), mix(a.height, b.height, t), mix(a.ao, b.ao, t));
}
// Height-based blending: gravel shows through the grass as stones, not as a half-transparent mush.
float heightBlend(float a, float b, float t) { return smoothstep(-0.18, 0.18, (t * 2.0 - 1.0) * 1.1 + (b - a) * 0.7 * (1.0 - abs(t * 2.0 - 1.0))); }

mat2 rotation(float a) {
    float c = cos(a), s = sin(a);
    return mat2(c, s, -s, c);
}

float band(float x, float center, float halfWidth, float blur) { return 1.0 - smoothstep(halfWidth - blur, halfWidth + blur, abs(x - center)); }

// Asphalt: two scales and a rotated second sample break up the tiling. The relief also decides where a thin film of water stands.
Layer asphalt(vec2 meters, float choice) {
    Layer a = fetch(LAYER_ASPHALT, meters, 1.6, 0.62);
    Layer b = fetch(LAYER_ASPHALT, rotation(1.1) * meters + 0.37 * 1.9, 1.9, 0.62);
    return mixLayers(a, b, smoothstep(0.42, 0.58, choice));
}

struct Ground {
    Surface surface;
    Water water;
    float cover;    // share of the relief below the water
    float churned;  // tyres have just crossed the pool
    vec2 wake;      // slope of their waves
};

// meters holds the lateral offset and the distance from the start line; color holds the shading, the distant sun, the sky and the strip type.
Ground groundSurface(vec2 meters, vec3 world, vec3 geometric, vec4 color) {
    float lapLength = frame.roadInfo.x;
    float d = meters.x, s = meters.y;
    float u = s / lapLength;
    vec4 center = PICK(profileMap, vec2(u, 0.5 / 3.0), lapLength);
    vec4 edgeInfo = PICK(profileMap, vec2(u, d < 0.0 ? 1.5 / 3.0 : 2.5 / 3.0), lapLength);  // barrier, kerb, gutter, verge kind
    vec4 road = PICK(roadMap, vec2(u, d / 32.0 + 0.5), lapLength);
    float e = abs(d) - center.x;
#ifdef TRACED
    float blurD = max(rayWidth, 0.004), blurS = blurD;
#else
    float blurD = max(fwidth(d), 0.004), blurS = max(fwidth(s), 0.004);
#endif
    vec4 macro = PICK(noiseMap, meters / 41.0, 41.0), macro2 = PICK(noiseMap, rotation(0.7) * meters / 11.3, 11.3);
    bool kerb = color.a > 0.5;

    Layer layer;
    Ground g;
    g.water = Water(0.0, 0.0);
    g.cover = g.churned = 0.0;
    g.wake = vec2(0.0);
    float onRoad = 0.0;

    if (kerb) {
        // Kerb: alternating red and white; wheels have worn the paint down to concrete only in places, so the strip still frames the bend from afar.
        // The paint is matt: against the low sun it keeps its colour.
        layer = fetch(LAYER_CONCRETE, meters, 2.1, 0.8);
        float stripe = abs(fract(s / 3.0) * 2.0 - 1.0);
        float red = smoothstep(0.5 - blurS * 0.4, 0.5 + blurS * 0.4, stripe);
        vec3 paint = mix(vec3(0.78, 0.765, 0.73), vec3(0.52, 0.022, 0.016), red);
        float wear = smoothstep(0.58, 0.92, macro2.r * 0.65 + layer.height * 0.55 + 0.12 * macro.g);
        layer.albedo = mix(paint * (0.82 + 0.26 * macro.b), layer.albedo * 0.6, wear * 0.60);
        layer.albedo = mix(layer.albedo, vec3(0.035), 0.35 * smoothstep(0.35, 0.8, macro2.g) * smoothstep(0.8, 0.2, e));
        layer.roughness = mix(0.62, 0.85, wear);
    } else {
        float edgeNoise = (macro2.b - 0.5) * 0.22 + (PICK(noiseMap, meters / 1.7, 1.7).r - 0.5) * 0.10;
        float asphaltMask = 1.0 - smoothstep(-0.03 - blurD, 0.03 + blurD, e + edgeNoise * (1.0 - edgeInfo.y) - 0.02);
        Layer side;
        if (asphaltMask < 1.0) {  // the transition is wide at a distance: a distance test would leave the layer unfilled
            // Verge: gravel, drainage gutter, then grass or a gravel run-off.
            float runoff = step(6.0, edgeInfo.x);
            Layer gravel = fetch(LAYER_GRAVEL, meters, 1.3, 0.52);
            gravel.albedo *= 0.72 + 0.55 * macro.r;
            float galleryFloor = step(2.5, edgeInfo.w);
            if (galleryFloor > 0.5) {
                side = fetch(LAYER_CONCRETE, meters, 2.4, 0.9);
                side.albedo *= 0.62;
            } else {
                Layer turf = fetch(LAYER_GRASS, rotation(0.4) * meters, 1.9, 1.0);
                turf.albedo *= 0.75 + 0.6 * macro.g;
                Layer earth = fetch(LAYER_SOIL, meters, 2.3, 1.0);
                turf = mixLayers(turf, earth, smoothstep(0.50, 0.68, macro2.r));
                float toGrass = smoothstep(0.9, 2.1, e + (macro2.g - 0.5) * 1.5) * (1.0 - runoff * 0.93);
                side = mixLayers(gravel, turf, heightBlend(gravel.height, turf.height, toGrass));
                if (edgeInfo.z > 0.02) {
                    float inside = band(e, 1.9, 0.36, blurD) * smoothstep(0.02, 0.5, edgeInfo.z);
                    Layer channel = fetch(LAYER_CONCRETE, meters, 2.0, 0.9);
                    float joint = 1.0 - smoothstep(0.008, 0.02 + blurS, abs(fract(s / 2.0) - 0.5) * 2.0);
                    float dirt = band(e, 1.9, 0.16, 0.1) * smoothstep(0.35, 0.6, macro2.a);
                    channel.albedo = mix(channel.albedo * (1.0 - 0.7 * joint), fetch(LAYER_SOIL, meters, 1.4, 1.0).albedo * 0.8, dirt * 0.8);
                    side = mixLayers(side, channel, inside);
                }
            }
        }
        Layer tar;
        if (asphaltMask > 0.0) {
            tar = asphalt(meters, macro2.r);
            float age = macro.r * 0.6 + macro2.g * 0.4;
            tar.albedo *= 0.70 + 0.62 * age;
#ifndef LITE
            // Patches of fresher asphalt with a bitumen seam along the outline.
            for (int k = -1; k <= 1; ++k) {
                float cell = floor(s / 19.0) + float(k);
                vec2 r = hash22(vec2(cell, 3.7)), q = hash22(vec2(cell, 9.1));
                if (r.x > 0.42) continue;
                vec2 middle = vec2((q.x * 2.0 - 1.0) * (center.x - 1.4), (cell + 0.2 + 0.6 * q.y) * 19.0);
                vec2 halfSize = vec2(0.55 + 1.1 * r.y, 0.9 + 3.6 * fract(r.y * 7.3));
                vec2 inside = halfSize - abs(meters - middle);
                float border = min(inside.x, inside.y) + (macro2.b - 0.5) * 0.05;
                float patchMask = smoothstep(-blurD, blurD, border);
                float seam = patchMask * (1.0 - smoothstep(0.012, 0.026 + blurD, border)) * (0.026 / (0.026 + blurD * 0.6));
                tar.albedo = mix(tar.albedo, tar.albedo * vec3(0.60, 0.61, 0.64), patchMask);
                tar.albedo = mix(tar.albedo, vec3(0.018), seam);
                tar.roughness = mix(tar.roughness, 0.45, seam);
            }
            // Cracks: hairlines where the surface is old, a few larger ones are sealed with bitumen.
            // The width is given in metres: at a distance a thin line fades instead of growing thicker.
            vec4 cracks = texture(albedoMaps, vec3(meters / 7.0, LAYER_CRACKS));
            float soft = max(blurD, blurS * 0.35);
            float reach = cracks.r * (7.0 / 60.0), fine = cracks.g * (7.0 / 200.0);  // m to the nearest crack
            float zone = smoothstep(0.60, 0.76, cracks.b + (macro.b - 0.5) * 0.5 + 0.10 * smoothstep(-2.0, -0.4, e));
            float large = (1.0 - smoothstep(0.0015, 0.0055 + soft, reach)) * (0.0055 / (0.0055 + soft * 0.5)) * smoothstep(0.60, 0.74, cracks.b + (macro.g - 0.5) * 0.5);
            float net = (1.0 - smoothstep(0.0008, 0.0035 + soft, fine)) * (0.0040 / (0.0040 + soft * 0.5)) * zone;
            float sealed = (1.0 - smoothstep(0.009, 0.014 + soft, reach + (macro2.a - 0.5) * 0.008)) * (0.014 / (0.014 + soft * 0.5)) * smoothstep(0.70, 0.73, macro.a);
            tar.albedo *= 1.0 - 0.60 * max(large, net * 0.8);
            tar.ao *= 1.0 - 0.5 * max(large, net);
            tar.albedo = mix(tar.albedo, vec3(0.024), sealed * 0.75);
            tar.roughness = mix(tar.roughness, 0.80, sealed * 0.75);
#endif
            // Dust and fine gravel gather at the edge, needles under the trees.
            float dust = smoothstep(-1.15, -0.05, e + (macro2.r - 0.5) * 1.1) * 0.55 + road.b * 0.5;
            tar.albedo = mix(tar.albedo, vec3(0.215, 0.180, 0.135) * (0.6 + 0.8 * macro2.b), saturate(dust) * 0.75);

            // Markings: edge lines, dashed axis, start line, grid boxes.
            float edgeLine = band(e, -0.32, 0.10, blurD);
            float paint = edgeLine;
            float centerLine = band(d, 0.0, 0.06, blurD);
            float dash = smoothstep(0.0, blurS, 3.0 - mod(s, 9.0)) * smoothstep(0.0, blurS, mod(s, 9.0));
            float relativeS = s > lapLength * 0.5 ? s - lapLength : s;
            float startZone = step(-40.0, relativeS) * step(relativeS, 26.0);
            paint = max(paint, centerLine * dash * (1.0 - startZone));
            float dark = 0.0;
            if (startZone > 0.5) {
                if (abs(relativeS) < 1.0 && e < -0.2) {
                    vec2 square = floor(vec2(d, relativeS + 1.0) / 0.5);
                    float checker = mod(square.x + square.y, 2.0);
                    paint = max(paint, checker);
                    dark = 1.0 - checker;
                }
                // Brackets of the four grid boxes; the slots are listed in kGrid of the simulation.
                for (int i = 0; i < 4; ++i) {
                    float slotS = -4.4 - float(i) * 7.5;
                    float slotD = (i & 1) == 0 ? -2.6 : 2.6;
                    vec2 q = vec2(abs(d - slotD), relativeS - slotS);
                    float front = band(q.y, 0.0, 0.07, blurS) * step(q.x, 1.25);
                    float arms = band(q.x, 1.18, 0.07, blurD) * step(-1.3, q.y) * step(q.y, 0.07);
                    paint = max(paint, max(front, arms));
                }
            }
            float wear = smoothstep(0.30, 0.74, macro2.g * 0.55 + tar.height * 0.45 + road.g * 0.35 + road.a * 0.25);
            // The edge lines are renewed every season: they draw every bend up to the horizon.
            float covered = paint * (1.0 - mix(0.70, 0.38, edgeLine) * wear);
            tar.albedo = mix(tar.albedo, vec3(0.74, 0.725, 0.68) * (0.82 + 0.26 * macro.b), covered);
            tar.albedo = mix(tar.albedo, vec3(0.022), dark * (1.0 - 0.6 * wear));
            tar.roughness = mix(tar.roughness, 0.56, covered);

            // Rubbered-in racing line.
            float rubber = road.g * (0.65 + 0.5 * macro2.a);
            tar.albedo *= 1.0 - 0.52 * rubber;
            tar.roughness = mix(tar.roughness, 0.70, rubber * 0.6);
#ifdef TRACED
            g.water = waterAt(meters, vec2(rayWidth, 0.0), vec2(0.0, rayWidth));
#else
            g.water = waterAt(meters, dFdx(meters), dFdy(meters));
#endif
            float dampness = g.water.damp;
#ifndef LITE
            // Fresh tyre marks change the material itself, so they receive its light and shadows.
            vec3 marks = textureLod(trackMap, gl_FragCoord.xy * view.viewport.zw, 0.0).rgb;
            float mark = marks.r * (0.80 + 0.35 * tar.height) * frame.effects.y;
            tar.albedo = mix(tar.albedo, vec3(0.012, 0.012, 0.013), saturate(mark));
            tar.roughness = mix(tar.roughness, 0.58, saturate(mark) * 0.8);
            tar.slope *= 1.0 - 0.5 * saturate(mark);
            // Prints of wet tyres stay dark until they dry; where tyres cross a pool the water is churned and rippled.
            dampness = max(dampness, marks.g * (0.75 + 0.35 * (1.0 - tar.height)));
            g.churned = marks.b;
            g.wake = textureLod(rippleMap, gl_FragCoord.xy * view.viewport.zw, 0.0).rg;
#endif
            // Moisture darkens the asphalt gradually; paint, cracks, repairs and marks keep their contrast below the water.
            float soaked = smoothstep(0.05, 0.95, dampness + (macro2.g - 0.5) * 0.25 * smoothstep(0.0, 0.2, dampness) + (0.5 - tar.height) * 0.35 * smoothstep(0.0, 0.3, dampness));
            tar.albedo *= mix(vec3(1.0), vec3(0.43, 0.44, 0.46), soaked);
            tar.roughness = mix(tar.roughness, 0.40, soaked * 0.85);
            g.cover = waterCover(g.water, tar.height);
            tar.slope *= 1.0 - 0.45 * g.cover;
        }
        if (asphaltMask >= 1.0) layer = tar;
        else if (asphaltMask <= 0.0) layer = side;
        else layer = mixLayers(side, tar, asphaltMask);
        g.cover *= asphaltMask;
        onRoad = asphaltMask;
    }

    // Material normal: axes u and v run along the lateral and longitudinal coordinates.
#ifdef LITE
    vec3 normal = geometric;
#else
    vec3 normal = normalize(tangentFrame(geometric, world, meters) * vec3(layer.slope, sqrt(max(1.0 - dot(layer.slope, layer.slope), 0.1))));
#endif

    g.surface = makeSurface(layer.albedo, layer.roughness, normal);
    g.surface.geometricNormal = geometric;
    g.surface.ambient = layer.ao * color.r;
    g.surface.sky = color.b;
    g.surface.gloss = kerb ? 0.45 : mix(0.35, 0.85 * (1.0 - 0.7 * g.cover), onRoad);  // under water the grains hardly reflect
#ifndef LITE
    g.surface.roughness = antialiasRoughness(layer.roughness, normal);
#endif
#if !defined(LITE) || defined(TRACED)
    // Contact shadows under the cars: the floor covers the sky, the spots at the tyres are almost black.
    for (int k = 0; k < int(frame.roadInfo.z); ++k) {
        CarBlock car = frame.cars[k];
        vec3 local = (car.worldToCar * vec4(world, 1.0)).xyz;
        if (abs(local.x) > 2.7 || abs(local.z) > 4.3 || abs(local.y) > 2.0) continue;
        vec2 beyond = max(abs(local.xz - vec2(0.0, 0.5 * (car.footprint.y + car.footprint.z))) - vec2(car.footprint.x, 0.5 * (car.footprint.z - car.footprint.y)), 0.0);
        float clearance = max(car.footprint.w - local.y, 0.02);
        float covered = 1.0 - smoothstep(0.0, 0.40 + clearance * 1.7, length(beyond));
        float bodyShade = 1.0 - covered * 0.93 / (1.0 + clearance * 1.2);
        float tyreShade = 1.0;
        for (int i = 0; i < 4; ++i) {
            vec3 toWheel = (car.worldToCar * vec4(car.wheelContacts[i].xyz, 1.0)).xyz - local;
            float r = length(toWheel.xz * vec2(1.0 / 0.20, 1.0 / 0.25));
            tyreShade *= 1.0 - 0.85 * car.wheelContacts[i].w * exp(-r * r * 0.9);
        }
        g.surface.ambient *= bodyShade * tyreShade;
        g.surface.sky *= mix(1.0, bodyShade, 0.8);
    }
#endif
    return g;
}

// The film of water lies over the finished asphalt like a second coat: it takes its Fresnel share of the light and lets the rest through.
vec3 waterLayer(vec3 under, float cover, vec3 position, vec3 v, vec3 plane, vec3 n, float sky, float churned) {
    float nv = clamp(dot(n, v), 0.02, 1.0);
    float f = 0.02 + 0.98 * pow(1.0 - nv, 5.0);
    vec3 r = reflect(-v, n);
    r = normalize(r + plane * max(0.01 - dot(r, plane), 0.0));
    vec3 mirror = skySpecular(r, 0.05) * sky;  // distant and steep water shows only the sky
#ifndef LITE
    if (rayTraced()) {
        vec4 traced = tracedReflection(position, n, 1.25);
        mirror = mix(mirror, traced.rgb, traced.a);
    } else {
        float near = frame.mirrorInfo.w * smoothstep(0.12, 0.04, abs(dot(frame.mirrorPlane.xyz, position) + frame.mirrorPlane.w));
        if (near > 0.0) {
            // Mirrored camera; waves turn the ray, which shifts the picture by the matching angle.
            vec4 clip = frame.mirrorViewProj * vec4(position, 1.0);
            vec3 turn = r - reflect(-v, plane);
            vec3 up = view.cameraUp.xyz - 2.0 * dot(view.cameraUp.xyz, plane) * plane, right = view.cameraRight.xyz - 2.0 * dot(view.cameraRight.xyz, plane) * plane;
            vec2 shift = vec2(dot(turn, right) / view.cameraRight.w, -dot(turn, up)) * 0.3 / view.cameraForward.w;
            vec2 uv = clamp(clip.xy / clip.w * 0.5 + 0.5 + shift, 0.002, 0.998);
            mirror = mix(mirror, textureLod(mirrorMap, uv, churned * 3.0).rgb, near);
        }
    }
#endif
    vec3 l = frame.sunDirection.xyz, h = normalize(l + v);
    float nl = saturate(dot(n, l)), shadow = sunShadow(position, plane);
    float a = mix(0.0040, 0.05, churned);
    float glint = min(distributionGGX(saturate(dot(n, h)), a) * visibilitySmith(max(nl, 1e-3), nv, a), 350.0) * fresnelSchlick(0.02, dot(v, h)) * nl;
    vec3 coated = under * (1.0 - f) + mirror * f + frame.sunColor.rgb * shadow * glint;
    // Churned water is full of bubbles and scatters light.
    vec3 foam = 0.42 * (frame.sunColor.rgb * shadow * saturate(l.y) / PI + skyIrradiance(plane) * sky);
    return mix(under, mix(coated, foam, churned * 0.45), cover);
}

#endif
