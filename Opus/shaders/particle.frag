#version 460
#extension GL_GOOGLE_include_directive : require
#define LITE
#include "lighting.glsl"

layout(location = 0) in vec3 inWorld;
layout(location = 1) in vec2 inUv;
layout(location = 2) in vec4 inColor;
layout(location = 3) flat in vec4 inShape;
layout(location = 4) flat in vec4 inLight;
layout(location = 5) flat in float inSize;
layout(location = 0) out vec4 outColor;  // premultiplied alpha

const int SMOKE = 0, DUST = 1, MIST = 2, SHEET = 3, DROPLET = 4, STONE = 5, SPARK = 6;

void main() {
    int kind = int(inLight.w + 0.5);
    float r = length(inUv);
    vec3 v = normalize(view.cameraPosition.xyz - inWorld);
    float towardsSun = saturate(dot(-v, frame.sunDirection.xyz));

    if (kind == SPARK) {  // cooling metal
        float core = exp(-r * r * 3.5) * smoothstep(1.0, 0.7, r);
        outColor = vec4(inColor.rgb * core * inColor.a, 0.0);
        return;
    }
    float sceneZ = view.cameraPosition.w / max(texelFetch(depthMap, ivec2(gl_FragCoord.xy), 0).r, 1e-6);
    float ownZ = view.cameraPosition.w / max(gl_FragCoord.z, 1e-6);

    if (kind == DROPLET) {  // refracts the sky and glitters against the sun
        float forward = pow(towardsSun, 10.0);
        // One drop in several catches the sun; the brightness is bounded, so no white blobs flash up.
        float glitter = forward * smoothstep(0.55, 0.95, fract(inShape.y * 17.0 + inShape.w * 2.0)) * 1.6;
        vec3 light = skyIrradiance(vec3(0.0, 1.0, 0.0)) * 0.42 * inShape.z + inLight.rgb * (0.09 + 0.30 * forward + glitter) / PI;
        float a = inColor.a * exp(-r * r * 1.8) * smoothstep(1.0, 0.65, r) * saturate((sceneZ - ownZ) / 0.03);
        outColor = vec4(applyFog(inColor.rgb * light, inWorld) * a, a * 0.8);
        return;
    }
    if (kind == STONE) {
        if (r > 1.0) discard;
        vec3 n = normalize(view.cameraRight.xyz * inUv.x + view.cameraUp.xyz * inUv.y + v * sqrt(max(1.0 - r * r, 0.0)));
        vec3 light = inLight.rgb * saturate(dot(n, frame.sunDirection.xyz)) / PI + skyIrradiance(n) * inShape.z;
        float a = inColor.a * smoothstep(1.0, 0.75, r);
        outColor = vec4(applyFog(inColor.rgb * light, inWorld) * a, a);
        return;
    }
    if (kind == SHEET) {
        // A torn sheet of water: threads along the motion that thin out and break into drops with age.
        vec2 q = vec2(inUv.x * 0.42 + inShape.y * 7.1, inUv.y * 0.10 + inShape.y * 3.3 + inShape.w * 0.05);
        float threads = texture(noiseMap, q).g * 0.6 + texture(noiseMap, q * vec2(2.7, 3.1)).r * 0.4;
        float torn = smoothstep(0.30 + 0.25 * inShape.w, 0.62 + 0.15 * inShape.w, threads);
        torn = mix(0.45, torn, smoothstep(2.0, 9.0, inSize));  // unresolved threads average out
        float a = inColor.a * torn * smoothstep(1.0, 0.25, abs(inUv.x)) * smoothstep(1.0, 0.35, abs(inUv.y)) * saturate((sceneZ - ownZ) / 0.12) * saturate((ownZ - 0.5) / 1.0);
        if (a < 0.003) discard;
        vec3 light = skyIrradiance(vec3(0.0, 1.0, 0.0)) * 0.50 * inShape.z + inLight.rgb * (0.16 + 0.95 * pow(towardsSun, 6.0)) / PI;
        outColor = vec4(applyFog(inColor.rgb * light, inWorld) * a, a);
        return;
    }

    // Puff of smoke, dust or mist: ragged edge, soft intersection with geometry, translucency against the sun.
    vec2 q = inUv * 0.23 + inShape.y * vec2(3.1, 7.7);
    vec4 a = texture(noiseMap, q), b = texture(noiseMap, q * 2.3 + 0.4 - inShape.w * 0.12);
    float density = smoothstep(1.0, 0.15, r + (a.r - 0.5) * 0.9 + (b.g - 0.5) * 0.5) * smoothstep(1.0, 0.78, r);
    float soft = saturate((sceneZ - ownZ) / 0.35) * saturate((ownZ - 0.6) / 1.5);
    float alpha = density * inColor.a * soft;
    if (alpha < 0.003) discard;
    vec3 n = normalize(view.cameraRight.xyz * (inUv.x + (a.b - 0.5)) + view.cameraUp.xyz * (inUv.y + (a.a - 0.5)) + v * 0.8);
    float through = kind == MIST ? 0.42 + 1.05 * pow(towardsSun, 5.0) : 0.45 + 0.75 * pow(towardsSun, 6.0);
    vec3 light = inLight.rgb * (0.35 + 0.65 * saturate(dot(n, frame.sunDirection.xyz) * 0.5 + 0.5)) * through / PI + skyIrradiance(n) * inShape.z;
    if (kind != MIST) light += localLights(inWorld, n, v, vec3(1.0), vec3(0.0), 1.0) * 0.5;
    outColor = vec4(applyFog(inColor.rgb * light, inWorld) * alpha, alpha);
}
