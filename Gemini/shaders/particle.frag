#version 460
#extension GL_GOOGLE_include_directive : require
#include "common.glsl"

layout(location = 0) in vec2  vLocalUV;
layout(location = 1) in vec4  vColor;
layout(location = 2) flat in uint vKind;
layout(location = 3) in vec3  vWorldPos;

layout(location = 0) out vec4 outHdrColor;
layout(location = 1) out vec4 outReflGuide;

void main() {
    outReflGuide = vec4(0.0);
    float r2 = dot(vLocalUV, vLocalUV);
    if (r2 > 1.0) discard;

    if (vKind == 5u) {
        // WaterWakeRing: concentric expanding disturbance rings on standing-water pools
        float r = sqrt(r2);
        float ringOuter = exp(-pow((r - 0.84) / 0.10, 2.0));
        float ringInner = exp(-pow((r - 0.52) / 0.13, 2.0)) * 0.55;
        float ringMask  = (ringOuter + ringInner) * smoothstep(1.0, 0.90, r);
        float alpha     = vColor.a * ringMask;
        if (alpha < 0.004) discard;

        vec3 V = normalize(uCameraPosTime.xyz - vWorldPos);
        vec3 L = normalize(uSunDirIntensity.xyz);
        vec2 radialDir = (r > 1e-3) ? (vLocalUV / r) : vec2(1.0, 0.0);
        vec3 ripN = normalize(vec3(radialDir.x * 0.35, 1.0, radialDir.y * 0.35));
        float spec = pow(max(dot(ripN, normalize(V + L)), 0.0), 32.0) * 1.4;
        vec3 skyTint = evaluateProceduralSkyNoClouds(reflect(-V, ripN));
        vec3 col = applyAtmosphericPerspective(skyTint * 0.85 + uSunColor.rgb * spec, vWorldPos);
        outHdrColor = vec4(min(col, vec3(3.5)), clamp(alpha, 0.0, 0.65));
        return;
    }

    if (vKind == 4u) {
        float core = exp(-r2 * 5.5);
        vec3 hdrSpark = vColor.rgb * (core * 22.0);
        outHdrColor = vec4(hdrSpark, clamp(core * vColor.a, 0.0, 1.0));
        return;
    }

    if (vKind == 3u) {
        vec3 lit = vColor.rgb * (uSkyAmbient.rgb + uSunColor.rgb * uSunDirIntensity.w * 0.25);
        outHdrColor = vec4(applyAtmosphericPerspective(lit, vWorldPos), vColor.a * smoothstep(1.0, 0.55, r2));
        return;
    }

    float viewDist = length(uCameraPosTime.xyz - vWorldPos);
    vec3  V        = (uCameraPosTime.xyz - vWorldPos) / max(viewDist, 0.001);
    vec3  sunDir   = normalize(uSunDirIntensity.xyz);
    float shadow   = sampleCascadedShadow(vWorldPos, vec3(0.0, 1.0, 0.0), viewDist);

    if (vKind == 2u) {
        // WaterSpray: fine droplet breakup + soft close-camera fade + backlit golden sparkle (never flashing white blobs!)
        float radial   = pow(1.0 - r2, 1.45);
        float dropTex1 = texture(uTexArray[1], vLocalUV * 0.85 + vWorldPos.xz * 0.42).a;
        float dropTex2 = texture(uTexArray[0], vLocalUV * 1.65 - vWorldPos.xz * 0.31).r;
        float droplets = smoothstep(0.26, 0.82, dropTex1 * 0.62 + dropTex2 * 0.52);

        // Attenuate opacity gently when camera is right inside its own spray wake so road stays crisp
        float nearFade = smoothstep(1.2, 4.2, viewDist);
        float farFade  = 1.0 - smoothstep(95.0, 185.0, viewDist);
        float alpha    = vColor.a * radial * (0.38 + 0.68 * droplets) * nearFade * farFade;
        if (alpha < 0.003) discard;

        // Forward Mie backlit sparkle when looking toward the low coastal sun
        float backLit  = pow(clamp(dot(-V, sunDir), 0.0, 1.0), 4.5);
        float glint    = smoothstep(0.62, 0.95, dropTex2) * backLit * shadow;

        vec3 ambient   = uSkyAmbient.rgb * 1.05 + uGroundAmbient.rgb * 0.35;
        vec3 sunDirect = uSunColor.rgb * (uSunDirIntensity.w * (0.20 + 0.36 * backLit + 0.45 * glint) * shadow);
        vec3 headL     = evaluateHeadlights(vWorldPos, vec3(0.0, 1.0, 0.0), V, vec3(1.0), 0.0, 0.6) * 0.45;

        // Strictly clamp HDR spray luminance so bloom never turns droplets into bright white blobs!
        vec3 sprayHdr  = min(vColor.rgb * (ambient + sunDirect + headL), vec3(2.35));
        vec3 col       = applyAtmosphericPerspective(sprayHdr, vWorldPos);
        outHdrColor    = vec4(col, clamp(alpha, 0.0, 0.62));
        return;
    }

    // Soft translucent TireSmoke & DirtDust
    float radial    = pow(1.0 - r2, 1.85);
    float puffNoise = texture(uTexArray[1], vLocalUV * 0.40 + vWorldPos.xz * 0.22).a;
    float nearFade  = smoothstep(1.4, 4.6, viewDist);
    float alpha     = vColor.a * radial * (0.62 + 0.48 * puffNoise) * nearFade;
    if (alpha < 0.003) discard;

    vec3 fakeN    = normalize(vec3(vLocalUV.x * 0.4, 0.85, vLocalUV.y * 0.4));
    float sunWrap = clamp(dot(fakeN, sunDir) * 0.5 + 0.5, 0.0, 1.0);
    vec3 lighting = uSkyAmbient.rgb * 0.90 + uSunColor.rgb * (uSunDirIntensity.w * 0.20 * sunWrap * shadow);
    lighting     += evaluateHeadlights(vWorldPos, vec3(0.0, 1.0, 0.0), V, vec3(1.0), 0.0, 0.9) * 0.32;

    vec3 smokeHdr = min(vColor.rgb * lighting, vec3(1.95));
    vec3 col      = applyAtmosphericPerspective(smokeHdr, vWorldPos);
    outHdrColor   = vec4(col, clamp(alpha, 0.0, 0.55));
}
