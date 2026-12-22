#version 460
#extension GL_GOOGLE_include_directive : require
#include "common.glsl"

layout(location = 0) in vec3  vWorldPos;
layout(location = 1) in vec3  vNormal;
layout(location = 2) in vec2  vUV;
layout(location = 3) in float vAlpha;
layout(location = 4) in float vShade;
layout(location = 5) in float vViewDepth;

layout(location = 0) out vec4 outHdrColor;
layout(location = 1) out vec4 outReflGuide;

void main() {
    if (vAlpha <= 0.004) discard;

    float mask = texture(uTexArray[7], vUV).r;
    float finalAlpha = clamp(vAlpha * mask, 0.0, 0.90);
    if (finalAlpha <= 0.004) discard;

    vec3 N = normalize(vNormal);
    vec3 V = normalize(uCameraPosTime.xyz - vWorldPos);
    vec3 L = normalize(uSunDirIntensity.xyz);
    float NdotL = max(dot(N, L), 0.0);

    float shadow    = (NdotL > 0.001) ? sampleCascadedShadow(vWorldPos, N, vViewDepth) : 0.0;
    float contactAO = evaluateUnderCarContactShadow(vWorldPos);

    vec3 rubberAlbedo = vec3(vShade * 0.42);
    vec3 direct = (rubberAlbedo / PI) * uSunColor.rgb * uSunDirIntensity.w * NdotL * shadow;
    vec3 H = normalize(V + L);
    float spec = D_GGX(max(dot(N, H), 0.0), 0.42) * 0.03 * NdotL * shadow;
    direct += uSunColor.rgb * uSunDirIntensity.w * spec;

    vec3 ambient = mix(uGroundAmbient.rgb, uSkyAmbient.rgb, N.y * 0.5 + 0.5) * rubberAlbedo * contactAO;
    vec3 localL  = evaluateHeadlights(vWorldPos, N, V, rubberAlbedo, 0.0, 0.48);

    int numPl = min(uLightCounts.x, 16);
    for (int i = 0; i < numPl; ++i) {
        vec3 toL = uPointLightPosRad[i].xyz - vWorldPos;
        float dist = length(toL);
        float rad  = uPointLightPosRad[i].w;
        if (dist < rad && dist > 0.05) {
            float att = pow(1.0 - dist / rad, 2.0) / (1.0 + 0.12 * dist * dist);
            localL += (rubberAlbedo / PI) * uPointLightColInt[i].rgb * (uPointLightColInt[i].w * 14.0 * att * max(dot(N, toL / dist), 0.0));
        }
    }

    vec3 litRubber = applyAtmosphericPerspective(direct + ambient + localL, vWorldPos);
    outHdrColor  = vec4(litRubber, finalAlpha);
    outReflGuide = vec4(0.0);
}
