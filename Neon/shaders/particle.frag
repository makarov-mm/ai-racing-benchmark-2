#version 450

layout(location = 0) in vec2 inUV;
layout(location = 1) in vec4 inColor;
layout(location = 2) in float inEmissive;
layout(location = 3) in float inViewDepth;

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

layout(set = 1, binding = 0) uniform sampler2D texParticle;

void main() {
    vec4 tex = texture(texParticle, inUV);
    float alpha = tex.a * inColor.a;
    if (alpha < 0.008) discard;

    vec3 col;
    float fogSkip = 0.0;
    if (inEmissive > 1.0) {
        // HDR metal collision sparks
        col = inColor.rgb * inEmissive;
        fogSkip = 1.0;
    } else if (inEmissive > 0.02) {
        // Backlit translucent water spray fan, breaking sheet, wake mist, and water ripples
        vec3 sunLit = ubo.sunColorFogDist.rgb * (ubo.sunDirIntensity.w * 0.36) + ubo.skyHorizonColor.rgb * 0.56;
        vec3 glint  = ubo.sunColorFogDist.rgb * (inEmissive * 1.15);
        col = inColor.rgb * tex.rgb * sunLit + glint * tex.a;
    } else {
        // Wispy low-opacity tire smoke and gravel dust
        vec3 sunLit = ubo.sunColorFogDist.rgb * (ubo.sunDirIntensity.w * 0.34) + ubo.skyHorizonColor.rgb * 0.44;
        col = inColor.rgb * tex.rgb * sunLit;
    }

    float fogAmount = clamp(1.0 - exp(-inViewDepth * ubo.sunColorFogDist.w), 0.0, 0.80);
    col = mix(col, ubo.skyHorizonColor.rgb * 0.88, fogAmount * (1.0 - fogSkip));

    outColor = vec4(col, alpha);
}
