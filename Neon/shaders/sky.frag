#version 450

layout(location = 0) in vec2 inUV;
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

float hash21(vec2 p) {
    p = fract(p * vec2(123.34, 456.21));
    p += dot(p, p + 45.32);
    return fract(p.x * p.y);
}

float vnoise(vec2 p) {
    vec2 i = floor(p);
    vec2 f = fract(p);
    vec2 u = f * f * (3.0 - 2.0 * f);
    return mix(mix(hash21(i), hash21(i + vec2(1.0, 0.0)), u.x),
               mix(hash21(i + vec2(0.0, 1.0)), hash21(i + vec2(1.0, 1.0)), u.x), u.y);
}

float fbm(vec2 p) {
    float v = 0.0;
    float a = 0.5;
    mat2 rot = mat2(0.80, -0.60, 0.60, 0.80);
    for (int i = 0; i < 5; ++i) {
        v += a * vnoise(p);
        p = rot * p * 2.04 + vec2(13.7, -9.2);
        a *= 0.5;
    }
    return v;
}

void main() {
    vec2 ndc = inUV * 2.0 - 1.0;
    vec4 pNear = ubo.invViewProj * vec4(ndc, 1.0, 1.0);
    vec4 pFar  = ubo.invViewProj * vec4(ndc, 0.0001, 1.0);
    vec3 dir = normalize(pFar.xyz / pFar.w - pNear.xyz / pNear.w);

    vec3 sunDir = normalize(ubo.sunDirIntensity.xyz);
    float up = max(dir.y, 0.0);
    float sunCos = dot(dir, sunDir);

    // Rich Mediterranean cobalt sky gradient (controlled horizon brightness to avoid whiteout)
    vec3 zenith  = ubo.skyZenithColor.rgb;
    vec3 horizon = ubo.skyHorizonColor.rgb;
    vec3 sky = mix(horizon, zenith, pow(up, 0.46));

    // Tasteful warm golden late-afternoon glow near solar azimuth
    float sunAzGlow = pow(max(sunCos, 0.0), 4.5) * (1.0 - up * 0.78);
    sky += vec3(1.08, 0.60, 0.26) * sunAzGlow * 0.38;

    // Mie forward scattering aureole around the solar disk
    float mie = pow(max(sunCos, 0.0), 38.0) * 0.62 + pow(max(sunCos, 0.0), 260.0) * 2.0;
    sky += ubo.sunColorFogDist.rgb * mie;

    // Crisp HDR solar disk
    float sunDisk = smoothstep(0.99945, 0.99985, sunCos);
    sky += ubo.sunColorFogDist.rgb * sunDisk * 12.0;

    // Procedural sunlit Mediterranean clouds with golden edge & cool slate shadow underside
    if (dir.y > 0.015) {
        float tCloud = ubo.cameraPosTime.w * 0.008;
        vec2 planeUV = dir.xz / (dir.y + 0.14);
        float c1 = fbm(planeUV * 0.85 + vec2(tCloud, tCloud * 0.4));
        float c2 = fbm(planeUV * 2.10 - vec2(tCloud * 1.4, -tCloud * 0.5));
        float density = smoothstep(0.47, 0.80, c1 * 0.72 + c2 * 0.28);
        float horizonFade = smoothstep(0.015, 0.20, dir.y);
        density *= horizonFade * 0.76;

        vec2 sunStep = sunDir.xz * 0.14;
        float cSun = fbm((planeUV + sunStep) * 0.85 + vec2(tCloud, tCloud * 0.4));
        float lit = clamp((c1 - cSun) * 2.6 + 0.55, 0.0, 1.0);

        vec3 cloudDark  = mix(vec3(0.28, 0.36, 0.50), vec3(0.50, 0.46, 0.49), max(sunCos, 0.0) * 0.45);
        vec3 cloudLit   = vec3(1.32, 1.18, 0.98);
        vec3 silverLine = ubo.sunColorFogDist.rgb * pow(max(sunCos, 0.0), 10.0) * 1.15;
        vec3 cloudCol = mix(cloudDark, cloudLit, lit) + silverLine * (1.0 - density * 0.5);

        sky = mix(sky, cloudCol, density);
    }

    if (dir.y < 0.0) {
        sky = mix(horizon * 0.82, vec3(0.05, 0.16, 0.32), clamp(-dir.y * 3.5, 0.0, 1.0));
    }

    outColor = vec4(sky, 1.0);
}
