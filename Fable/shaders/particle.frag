#version 450
#extension GL_GOOGLE_include_directive : require
#define HR_FRAGMENT
#include "common.glsl"
layout(location = 0) in vec2 vUV;
layout(location = 1) in vec4 vColor;
layout(location = 2) flat in vec4 vParams;
layout(location = 3) in vec3 vWorld;
layout(location = 0) out vec4 outColor;

void main() {
    float kind = vParams.x;
    float r2 = dot(vUV, vUV);
    // soft intersection with the scene (reversed depth: linear distance = near / depth)
    float sceneZ = texelFetch(uSceneDepth, ivec2(gl_FragCoord.xy), 0).r;
    float sceneDist = V.viewInfo.x / max(sceneZ, 1e-7);
    float fragDist = V.viewInfo.x / gl_FragCoord.z;
    float soft = saturate((sceneDist - fragDist) / max(vParams.y, 0.02));
    vec3 col = vColor.rgb * vParams.z;
    float a;
    if (kind < 0.5) {            // smoke / dust / spray puff
        if (r2 > 1.0) discard;
        float n = texture(uNoise, vUV * 0.23 + vWorld.xz * 0.05).r;
        a = vColor.a * sqr(1.0 - r2) * (0.55 + 0.9 * n) * soft;
        outColor = vec4(applyFog(col, vWorld) * a, a);
    } else if (kind < 1.5) {     // additive glow
        float g = (exp(-r2 * 6.0) + 0.28 * exp(-r2 * 2.0)) * sqr(saturate(1.0 - r2));   // exactly zero at the quad edge
        outColor = vec4(col * g * vColor.a * soft, 0.0);
    } else if (kind < 2.5) {     // opaque chip (pebble, grass clod)
        if (r2 > 0.8) discard;
        outColor = vec4(applyFog(col, vWorld), 1.0) * vColor.a;
    } else if (kind < 3.5) {     // spark streak
        float g = (1.0 - abs(vUV.y)) * smoothstep(-1.0, -0.2, vUV.x) * (0.4 + 0.6 * (vUV.x * 0.5 + 0.5));
        outColor = vec4(col * g * vColor.a, 0.0);
    } else if (kind < 4.5) {     // water droplet: a short translucent streak lit by the sky, sparkling against the sun
        float shape = (1.0 - sqr(vUV.y)) * smoothstep(-1.0, -0.5, vUV.x) * smoothstep(1.0, 0.3, vUV.x);
        vec3 toP = normalize(vWorld - V.camPos.xyz);
        float back = pow(saturate(dot(toP, F.sunDir.xyz)), 10.0);
        vec3 lit = col + F.sunColor.rgb * (0.05 + 0.55 * back);
        a = vColor.a * shape * soft;
        outColor = vec4(applyFog(lit, vWorld) * a, a * 0.6);          // mostly adds light, hides little
    } else if (kind < 5.5) {     // ring spreading on the water: a bright crest with a darker trough inside
        float r = sqrt(r2);
        float crest = smoothstep(0.62, 0.80, r) * (1.0 - smoothstep(0.84, 1.0, r));
        float trough = smoothstep(0.35, 0.55, r) * (1.0 - smoothstep(0.58, 0.72, r));
        a = vColor.a * crest * 0.75;
        vec3 sky = skyRadiance(vec3(0.0, 1.0, 0.0));
        sky = mix(vec3(dot(sky, vec3(0.30, 0.59, 0.11))), sky, 0.35) * 0.8;      // a pale glint of sky on the crest, not a blue line
        outColor = vec4(applyFog(sky, vWorld) * a, a * 0.5 + vColor.a * trough * 0.22);
    } else {                     // mist: fine droplets hanging in the air, glowing softly when lit from behind
        if (r2 > 1.0) discard;
        float n = texture(uNoise, vUV * 0.21 + vWorld.xz * 0.07).g;
        vec3 toP = normalize(vWorld - V.camPos.xyz);
        float back = pow(saturate(dot(toP, F.sunDir.xyz)), 5.0);
        vec3 lit = col * (1.0 + 1.6 * back);
        a = vColor.a * sqr(1.0 - r2) * (0.5 + 0.9 * n) * soft;
        outColor = vec4(applyFog(lit, vWorld) * a, a);
    }
}
