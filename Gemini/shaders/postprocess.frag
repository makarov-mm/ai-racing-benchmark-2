#version 460
// ============================================================================
// Final HDR Composite, Lens Flare Ghosts, Neutral Filmic Tonemap & Edge AA
// - Reads GPU auto-exposure & depth-tested temporally smoothed sun visibility
// - Preserves bright cloud gradients AND dark tire sidewall/tread detail
// - Outputs linear or sRGB depending on swapchain format flag (no double gamma!)
// ============================================================================

layout(location = 0) in vec2 vUV;
layout(location = 0) out vec4 outSwapchainColor;

layout(set = 0, binding = 0) uniform sampler2D uHdrScene;
layout(set = 0, binding = 1) uniform sampler2D uBloomMid;
layout(set = 0, binding = 2) uniform sampler2D uBloomWide;

layout(set = 0, binding = 3, std430) readonly buffer ExposureFlareState {
    float adaptedExposure;
    float smoothedSunVis;
    float lastAvgLum;
    float initializedFlag;
} stateBuf;

layout(push_constant) uniform PostPush {
    vec4 sunScreenAndAspect; // xy = sunUV, z = aspect, w = swapchainIsSrgb (1 if hardware sRGB, 0 if UNORM)
    vec4 postParams;         // xy = 1/resolution, z = bloomIntensity, w = flareIntensity
} pc;

// Balanced Filmic Tonemapper: gentle toe preserves dark tire tread detail,
// extended soft shoulder preserves sunlit white clouds without harsh clipping!
vec3 neutralFilmicTonemap(vec3 x) {
    const float A = 0.22; // Shoulder strength
    const float B = 0.32; // Linear strength
    const float C = 0.12; // Linear angle
    const float D = 0.24; // Toe strength (keeps dark tires detailed, not crushed!)
    const float E = 0.016;
    const float F = 0.30;
    const float W = 11.2;
    vec3 curr = ((x * (A * x + C * B) + D * E) / (x * (A * x + B) + D * F)) - E / F;
    float whiteScale = 1.0 / (((W * (A * W + C * B) + D * E) / (W * (A * W + B) + D * F)) - E / F);
    return clamp(curr * whiteScale, vec3(0.0), vec3(1.0));
}

float hdrLuma(vec3 c) {
    return dot(c, vec3(0.2126, 0.7152, 0.0722));
}

// Luma-guided subpixel edge anti-aliasing in linear space (complements hardware 4x MSAA)
vec3 sampleSceneEdgeAA(vec2 uv, vec2 texel) {
    vec3 cM  = texture(uHdrScene, uv).rgb;
    vec3 cNW = texture(uHdrScene, uv + vec2(-0.5, -0.5) * texel).rgb;
    vec3 cNE = texture(uHdrScene, uv + vec2( 0.5, -0.5) * texel).rgb;
    vec3 cSW = texture(uHdrScene, uv + vec2(-0.5,  0.5) * texel).rgb;
    vec3 cSE = texture(uHdrScene, uv + vec2( 0.5,  0.5) * texel).rgb;

    // Compress luma for perceptual edge contrast detection
    float lM  = hdrLuma(cM)  / (1.0 + hdrLuma(cM));
    float lNW = hdrLuma(cNW) / (1.0 + hdrLuma(cNW));
    float lNE = hdrLuma(cNE) / (1.0 + hdrLuma(cNE));
    float lSW = hdrLuma(cSW) / (1.0 + hdrLuma(cSW));
    float lSE = hdrLuma(cSE) / (1.0 + hdrLuma(cSE));

    float lMin = min(lM, min(min(lNW, lNE), min(lSW, lSE)));
    float lMax = max(lM, max(max(lNW, lNE), max(lSW, lSE)));
    if ((lMax - lMin) < max(0.035, lMax * 0.10)) {
        return cM;
    }

    vec2 dir;
    dir.x = -((lNW + lNE) - (lSW + lSE));
    dir.y =  ((lNW + lSW) - (lNE + lSE));
    float dirReduce = max((lNW + lNE + lSW + lSE) * 0.03125, 1.0 / 128.0);
    float rcpDirMin = 1.0 / (min(abs(dir.x), abs(dir.y)) + dirReduce);
    dir = clamp(dir * rcpDirMin, vec2(-4.0), vec2(4.0)) * texel;

    vec3 rgbA = 0.5 * (texture(uHdrScene, uv + dir * (1.0 / 3.0 - 0.5)).rgb +
                       texture(uHdrScene, uv + dir * (2.0 / 3.0 - 0.5)).rgb);
    vec3 rgbB = rgbA * 0.5 + 0.25 * (texture(uHdrScene, uv + dir * -0.5).rgb +
                                     texture(uHdrScene, uv + dir *  0.5).rgb);
    float lB = hdrLuma(rgbB) / (1.0 + hdrLuma(rgbB));
    return (lB < lMin || lB > lMax) ? rgbA : rgbB;
}

// Soft Solar Aureole + 6 Optical Ghost Elements along Sun -> Screen-Center Axis
vec3 evaluateOpticalLensFlare(vec2 uv, vec2 sunUv, float aspect, float sunVis) {
    if (sunVis <= 0.002) return vec3(0.0);

    vec2 center = vec2(0.5, 0.5);
    vec2 sunToCenter = center - sunUv;

    // Aspect-corrected vector from sun to current pixel
    vec2 dSun = uv - sunUv;
    dSun.x *= aspect;
    float distSun = length(dSun);

    // 1. Soft warm solar halo / aureole + subtle aperture starburst
    float halo = exp(-distSun * 4.8) * 0.42 + exp(-distSun * 16.0) * 0.65;
    float angle = atan(dSun.y, dSun.x);
    float rays  = pow(abs(cos(angle * 3.0)), 18.0) * exp(-distSun * 8.5) * 0.22;
    vec3 flare  = vec3(1.0, 0.74, 0.40) * (halo + rays);

    // 2. 6 subtle chromatic ghost discs/rings shifted along axis from sun through center
    const float ghostScales[6] = float[]( 0.48,  0.85,  1.28,  1.65,  2.10, -0.32 );
    const float ghostRadii[6]  = float[]( 0.042, 0.075, 0.032, 0.095, 0.058, 0.064 );
    const vec3  ghostColors[6] = vec3[](
        vec3(1.00, 0.62, 0.28),
        vec3(0.38, 0.78, 1.00),
        vec3(0.95, 0.85, 0.45),
        vec3(0.45, 0.92, 0.68),
        vec3(0.92, 0.46, 0.65),
        vec3(1.00, 0.78, 0.50)
    );

    for (int i = 0; i < 6; ++i) {
        vec2 ghostPos = sunUv + sunToCenter * ghostScales[i];
        vec2 dg = uv - ghostPos;
        dg.x *= aspect;
        float r = length(dg) / ghostRadii[i];
        if (r < 1.0) {
            // Soft optical aperture disc with slight outer rim boost
            float disc = smoothstep(1.0, 0.68, r) * (0.55 + 0.45 * smoothstep(0.35, 0.88, r));
            flare += ghostColors[i] * (disc * 0.065);
        }
    }

    return flare * sunVis;
}

vec3 linearToSrgb(vec3 l) {
    vec3 lo = l * 12.92;
    vec3 hi = 1.055 * pow(max(l, vec3(0.0)), vec3(1.0 / 2.4)) - 0.055;
    return mix(lo, hi, greaterThan(l, vec3(0.0031308)));
}

void main() {
    vec3 hdrColor = sampleSceneEdgeAA(vUV, pc.postParams.xy);

    // Add moderate multi-scale HDR bloom
    vec3 bloom = texture(uBloomMid,  vUV).rgb * 0.65
               + texture(uBloomWide, vUV).rgb * 0.45;
    hdrColor += bloom * pc.postParams.z;

    // Add depth-occluded temporally smoothed solar lens flare
    hdrColor += evaluateOpticalLensFlare(
        vUV,
        pc.sunScreenAndAspect.xy,
        pc.sunScreenAndAspect.z,
        stateBuf.smoothedSunVis * pc.postParams.w
    );

    // Apply GPU-adapted auto-exposure & neutral filmic tone compression
    float exposure = clamp(stateBuf.adaptedExposure, 0.55, 1.95);
    vec3 mapped = neutralFilmicTonemap(hdrColor * exposure);

    // Very subtle 4% corner framing (avoiding excessive vignette per specification!)
    vec2 centered = vUV - vec2(0.5);
    mapped *= (1.0 - 0.08 * dot(centered, centered));

    // If swapchain format is _SRGB, hardware converts linear->sRGB automatically; otherwise convert explicitly
    if (pc.sunScreenAndAspect.w < 0.5) {
        mapped = linearToSrgb(mapped);
    }

    outSwapchainColor = vec4(mapped, 1.0);
}
