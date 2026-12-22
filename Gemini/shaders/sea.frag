#version 460
#extension GL_GOOGLE_include_directive : require
#include "common.glsl"

layout(location = 0) in vec3  vWorldPos;
layout(location = 1) in float vWaterDepth;

layout(location = 0) out vec4 outHdrColor;
layout(location = 1) out vec4 outReflGuide;

vec3 evaluateSeaNormal(vec2 xz, float t) {
    vec2 g = vec2(0.0);
    const vec2 dirs[5] = vec2[](
        vec2( 0.86,  0.51),
        vec2( 0.42, -0.91),
        vec2(-0.71,  0.70),
        vec2( 0.95, -0.31),
        vec2(-0.26, -0.96)
    );
    const float freqs[5]  = float[](0.18, 0.37, 0.79, 1.65, 3.40);
    const float speeds[5] = float[](1.45, 2.05, 2.80, 3.60, 4.50);
    const float amps[5]   = float[](0.11, 0.075, 0.048, 0.028, 0.015);

    for (int i = 0; i < 5; ++i) {
        float phase = dot(xz, dirs[i]) * freqs[i] + t * speeds[i];
        g += dirs[i] * (cos(phase) * amps[i] * freqs[i]);
    }
    return normalize(vec3(-g.x, 1.0, -g.y));
}

void main() {
    float t = uCameraPosTime.w;
    vec3 V = normalize(uCameraPosTime.xyz - vWorldPos);
    vec3 L = normalize(uSunDirIntensity.xyz);
    vec3 N = evaluateSeaNormal(vWorldPos.xz, t);

    float dist = length(uCameraPosTime.xyz - vWorldPos);
    N = normalize(mix(N, vec3(0.0, 1.0, 0.0), smoothstep(180.0, 2200.0, dist) * 0.78));

    float NdotV = max(dot(N, V), 0.001);
    float fresnel = 0.02 + 0.98 * pow(1.0 - NdotV, 5.0);

    vec3 shallowCol = vec3(0.04, 0.30, 0.34);
    vec3 deepCol    = vec3(0.012, 0.055, 0.14);
    vec3 waterBody  = mix(shallowCol, deepCol, smoothstep(0.05, 0.65, vWaterDepth));

    vec3 R = reflect(-V, N);
    R.y = abs(R.y) + 0.015;
    vec3 skyRefl = evaluateProceduralSkyNoClouds(normalize(R));

    vec3 H = normalize(V + L);
    float NdotH = max(dot(N, H), 0.0);
    float glintTight = pow(NdotH, 380.0) * 18.0;
    float glintBroad = pow(NdotH, 36.0) * 0.85;
    vec3 sunGlitter  = uSunColor.rgb * uSunDirIntensity.w * (glintTight + glintBroad) * max(dot(N, L), 0.0);

    float foamWave = sin(vWorldPos.x * 0.16 + vWorldPos.z * 0.14 + t * 2.4) * 0.5 + 0.5;
    float shoreFoam = (1.0 - smoothstep(0.01, 0.14, vWaterDepth)) * smoothstep(0.35, 0.85, foamWave);

    vec3 color = mix(waterBody * (uSkyAmbient.rgb + uSunColor.rgb * 0.35), skyRefl, fresnel) + sunGlitter;
    color = mix(color, vec3(0.85, 0.88, 0.90) * (uSkyAmbient.rgb + uSunColor.rgb * 0.55), shoreFoam * 0.70);
    color = applyAtmosphericPerspective(color, vWorldPos);

    outHdrColor  = vec4(color, 1.0);
    outReflGuide = vec4(0.0);
}
