#version 450

layout(location = 0) in vec2 inUV;
layout(location = 0) out vec4 outColor;

layout(set = 0, binding = 0) uniform sampler2D hdrScene;
layout(set = 0, binding = 1) uniform sampler2D bloomTex;

layout(std430, set = 0, binding = 2) readonly buffer AdaptState {
    float currentExposure;
    float sunVisibility;
    float avgLuminance;
    float pad0;
} adapt;

layout(push_constant) uniform PostPC {
    vec4 sunScreenUv; // xy = sun UV, z = aspect, w = bloomIntensity
    vec4 flags;       // x = enableBloom, y = enableFlare, z = enableFXAA, w = invWidth
    vec4 extra;       // x = invHeight, y = speedNorm
} pc;

// ACES Filmic Tonemapping (preserves bright sunlit cloud detail & dark tire blacks!)
vec3 acesFilmic(vec3 x) {
    const float a = 2.51;
    const float b = 0.03;
    const float c = 2.43;
    const float d = 0.59;
    const float e = 0.14;
    return clamp((x * (a * x + b)) / (x * (c * x + d) + e), 0.0, 1.0);
}

vec3 linearToSrgb(vec3 c) {
    vec3 lo = c * 12.92;
    vec3 hi = 1.055 * pow(max(c, vec3(0.0)), vec3(1.0 / 2.4)) - 0.055;
    return mix(lo, hi, step(vec3(0.0031308), c));
}

// Evaluate combined HDR + Bloom + Solar Lens Flare + Tonemap at any UV (used cleanly by FXAA)
vec3 evalLDR(vec2 uv) {
    vec3 hdr = texture(hdrScene, uv).rgb;
    if (pc.flags.x > 0.5) {
        hdr += texture(bloomTex, uv).rgb * pc.sunScreenUv.w;
    }

    // Subtle physically tasteful Solar Lens Flare (occluded on GPU by depth buffer!)
    float vis = adapt.sunVisibility;
    if (pc.flags.y > 0.5 && vis > 0.005) {
        vec2 sunUV = pc.sunScreenUv.xy;
        float aspect = pc.sunScreenUv.z;
        vec2 delta = (uv - sunUV) * vec2(aspect, 1.0);
        float dSun = length(delta);

        // Soft warm solar halo & subtle anamorphic horizontal streak
        vec3 flare = vec3(1.0, 0.78, 0.48) * exp(-dSun * 6.5) * 0.24;
        float streak = exp(-abs(delta.y) * 42.0) * exp(-abs(delta.x) * 3.8);
        flare += vec3(1.0, 0.84, 0.62) * streak * 0.14;

        // 4 subtle offset chromatic optical ghosts along axis from sun through screen center (0.5, 0.5)
        vec2 axis = vec2(0.5) - sunUV;
        const float ghostPos[4]   = float[](0.45, 0.92, 1.48, 2.05);
        const float ghostSize[4]  = float[](0.045, 0.095, 0.055, 0.14);
        const vec3  ghostTint[4]  = vec3[](
            vec3(1.0, 0.85, 0.55),
            vec3(0.55, 0.82, 1.0),
            vec3(1.0, 0.62, 0.45),
            vec3(0.65, 0.92, 0.85)
        );
        const float ghostAmp[4]   = float[](0.065, 0.045, 0.055, 0.032);

        for (int g = 0; g < 4; ++g) {
            vec2 gCenter = sunUV + axis * ghostPos[g];
            float gd = length((uv - gCenter) * vec2(aspect, 1.0));
            float disc = smoothstep(ghostSize[g], ghostSize[g] * 0.18, gd);
            float ring = smoothstep(ghostSize[g] * 0.55, ghostSize[g] * 0.92, gd) * disc;
            flare += ghostTint[g] * (disc * 0.45 + ring * 0.75) * ghostAmp[g];
        }

        hdr += flare * vis;
    }

    float exposure = clamp(adapt.currentExposure, 0.35, 1.55);
    vec3 mapped = acesFilmic(hdr * exposure);

    // Very gentle natural corner falloff (strictly avoiding heavy vignette!)
    vec2 vc = uv - 0.5;
    float vig = 1.0 - dot(vc, vc) * 0.18;
    mapped *= clamp(vig, 0.88, 1.0);

    return linearToSrgb(mapped);
}

float luma(vec3 c) {
    return dot(c, vec3(0.299, 0.587, 0.114));
}

void main() {
    vec3 rgbM = evalLDR(inUV);
    if (pc.flags.z < 0.5) {
        outColor = vec4(rgbM, 1.0);
        return;
    }

    // Crisp FXAA edge anti-aliasing in sRGB space
    vec2 px = vec2(pc.flags.w, pc.extra.x);
    vec3 rgbNW = evalLDR(inUV + vec2(-px.x, -px.y));
    vec3 rgbNE = evalLDR(inUV + vec2( px.x, -px.y));
    vec3 rgbSW = evalLDR(inUV + vec2(-px.x,  px.y));
    vec3 rgbSE = evalLDR(inUV + vec2( px.x,  px.y));

    float lumaNW = luma(rgbNW);
    float lumaNE = luma(rgbNE);
    float lumaSW = luma(rgbSW);
    float lumaSE = luma(rgbSE);
    float lumaM  = luma(rgbM);

    float lumaMin = min(lumaM, min(min(lumaNW, lumaNE), min(lumaSW, lumaSE)));
    float lumaMax = max(lumaM, max(max(lumaNW, lumaNE), max(lumaSW, lumaSE)));
    float lumaRange = lumaMax - lumaMin;

    if (lumaRange < max(0.0312, lumaMax * 0.125)) {
        outColor = vec4(rgbM, 1.0);
        return;
    }

    vec2 dir;
    dir.x = -((lumaNW + lumaNE) - (lumaSW + lumaSE));
    dir.y =  ((lumaNW + lumaSW) - (lumaNE + lumaSE));

    float dirReduce = max((lumaNW + lumaNE + lumaSW + lumaSE) * (0.25 * 0.125), 1.0 / 128.0);
    float rcpDirMin = 1.0 / (min(abs(dir.x), abs(dir.y)) + dirReduce);
    dir = clamp(dir * rcpDirMin, vec2(-8.0), vec2(8.0)) * px;

    vec3 rgbA = 0.5 * (
        evalLDR(inUV + dir * (1.0 / 3.0 - 0.5)) +
        evalLDR(inUV + dir * (2.0 / 3.0 - 0.5))
    );
    vec3 rgbB = rgbA * 0.5 + 0.25 * (
        evalLDR(inUV + dir * -0.5) +
        evalLDR(inUV + dir *  0.5)
    );
    float lumaB = luma(rgbB);
    vec3 finalCol = (lumaB < lumaMin || lumaB > lumaMax) ? rgbA : rgbB;

    outColor = vec4(finalCol, 1.0);
}
