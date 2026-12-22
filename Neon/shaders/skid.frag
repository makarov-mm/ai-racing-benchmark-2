#version 450

layout(location = 0) in vec3 inWorldPos;
layout(location = 1) in vec3 inNormal;
layout(location = 2) in vec2 inUV;
layout(location = 3) in float inIntensity;
layout(location = 4) in float inSurfaceKind;
layout(location = 5) in float inViewDepth;

layout(location = 0) out vec4 outColor;

layout(set = 0, binding = 0) uniform SceneUBO {
    mat4 viewProj;
    mat4 invViewProj;
    mat4 view;
    mat4 lightSpace[3];
    mat4 planarViewProj;
    vec4 cascadeSplits;
    vec4 cameraPosTime;
    vec4 sunDirIntensity;
    vec4 sunColorFogDist;
    vec4 skyZenithColor;
    vec4 skyHorizonColor;
    vec4 headlightPos[2];
    vec4 headlightDir[2];
    vec4 carLightFlags;
    vec4 galleryLightsPos[16];
    vec4 galleryLightsCol[16];
    vec4 clipPlane;
    vec4 sunScreenUv;
} ubo;

layout(set = 0, binding = 1) uniform sampler2DArray shadowMap;

float hash21(vec2 p) {
    p = fract(p * vec2(127.1, 311.7));
    p += dot(p, p + 34.5);
    return fract(p.x * p.y);
}

float vnoise(vec2 p) {
    vec2 i = floor(p);
    vec2 f = fract(p);
    vec2 u = f * f * (3.0 - 2.0 * f);
    return mix(mix(hash21(i), hash21(i + vec2(1.0, 0.0)), u.x),
               mix(hash21(i + vec2(0.0, 1.0)), hash21(i + vec2(1.0, 1.0)), u.x), u.y);
}

void main() {
    if (inIntensity < 0.01) discard;

    float u = inUV.x;
    float edgeFade = smoothstep(0.0, 0.14, u) * smoothstep(1.0, 0.86, u);
    float groove = 1.0;
    const float gPos[4] = float[](0.22, 0.41, 0.59, 0.78);
    for (int i = 0; i < 4; ++i) {
        groove *= mix(0.28, 1.0, smoothstep(0.018, 0.048, abs(u - gPos[i])));
    }

    bool isWetTrack = (inSurfaceKind > 0.5 && inSurfaceKind < 1.5);
    float grit = isWetTrack
        ? (0.86 + 0.20 * vnoise(vec2(u * 10.0, inUV.y * 4.5)))
        : (0.72 + 0.40 * vnoise(vec2(u * 14.0, inUV.y * 6.5)));
    float alpha = clamp(inIntensity * edgeFade * mix(groove, 0.85 + 0.15 * groove, isWetTrack ? 0.5 : 0.0) * grit, 0.0, 0.84);
    if (alpha < 0.012) discard;

    vec3 baseCol = (inSurfaceKind > 1.5)
        ? vec3(0.09, 0.07, 0.05)
        : (isWetTrack ? vec3(0.025, 0.028, 0.032) : vec3(0.018, 0.018, 0.020));

    vec3 N = normalize(inNormal);
    vec3 sunDir = normalize(ubo.sunDirIntensity.xyz);
    float NdotL = max(dot(N, sunDir), 0.0);

    float shadow = 1.0;
    int cIdx = (inViewDepth < ubo.cascadeSplits.x) ? 0 : ((inViewDepth < ubo.cascadeSplits.y) ? 1 : 2);
    if (inViewDepth < ubo.cascadeSplits.z) {
        vec4 ls = ubo.lightSpace[cIdx] * vec4(inWorldPos + N * 0.05, 1.0);
        vec3 proj = ls.xyz / ls.w;
        vec2 suv = proj.xy * 0.5 + 0.5;
        if (suv.x > 0.0 && suv.x < 1.0 && suv.y > 0.0 && suv.y < 1.0) {
            float d = texture(shadowMap, vec3(suv, float(cIdx))).r;
            shadow = (proj.z - 0.0008 <= d) ? 1.0 : 0.0;
        }
    }

    vec3 lit = baseCol * (ubo.sunColorFogDist.rgb * ubo.sunDirIntensity.w * NdotL * shadow + ubo.skyHorizonColor.rgb * 0.45);
    if (isWetTrack) {
        // Subtle grazing damp sheen on wet tire tracks exiting puddles
        vec3 V = normalize(ubo.cameraPosTime.xyz - inWorldPos);
        float fres = pow(1.0 - max(dot(N, V), 0.0), 4.0);
        lit += ubo.skyHorizonColor.rgb * fres * 0.14;
    }

    float fogAmount = clamp(1.0 - exp(-inViewDepth * ubo.sunColorFogDist.w), 0.0, 0.85);
    lit = mix(lit, ubo.skyHorizonColor.rgb * 0.88, fogAmount);

    outColor = vec4(lit, alpha);
}
