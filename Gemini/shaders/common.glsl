// ============================================================================
// Costa Veloce — Shared PBR, CSM Shadow, Multi-Car Lighting & Atmosphere GLSL
// All lighting computed in linear HDR space.
// ============================================================================

const float PI = 3.14159265359;

layout(set = 0, binding = 0, std140) uniform GlobalFrameUBO {
    mat4  uView;
    mat4  uProj;
    mat4  uViewProj;
    mat4  uInvViewProj;
    mat4  uShadowViewProj[3];
    vec4  uShadowSplits;          // xyz = cascade max view depths, w = 1.0 / shadowMapSize
    mat4  uPlanarReflViewProj;
    vec4  uClipPlane;             // xyz = normal, w = d (all 0 when disabled)

    vec4  uCameraPosTime;         // xyz = camera pos, w = timeSeconds
    vec4  uSunDirIntensity;       // xyz = dir TO sun, w = sun intensity
    vec4  uSunColor;              // rgb = linear sun color, a = planarReflEnabled
    vec4  uSkyAmbient;            // rgb = linear sky ambient, a = envMipCount
    vec4  uGroundAmbient;         // rgb = linear ground bounce, a = isReflectionPass (1 inside cubemap/planar)
    vec4  uFogColorParams;        // rgb = horizon haze color, a = fogDensity

    ivec4 uActiveCarInfo;         // x = carCount (1..4), y = rtReflectionsActive (0/1), z = probeOwnerIdx, w = reserved
    vec4  uCarPosBrake[4];        // xyz = car[i] CoM world pos, w = car[i] brakeLightAmount [0..1]
    vec4  uCarRightRev[4];        // xyz = car[i] right axis,    w = car[i] reverseLightAmount [0..1]
    vec4  uCarFwdHeadlight[4];    // xyz = car[i] forward axis,  w = car[i] headlightIntensity

    vec4  uHeadlightPosL;         // xyz = focus car left headlamp world pos,  w = range
    vec4  uHeadlightPosR;         // xyz = focus car right headlamp world pos, w = cosOuterCone
    vec4  uHeadlightDir;          // xyz = focus car headlamp aim dir,         w = cosInnerCone
    vec4  uProbeOriginRadius;     // xyz = dynamic cubemap probe world origin, w = parallax corridor radius

    ivec4 uLightCounts;           // x = active point light count (<= 16)
    vec4  uPointLightPosRad[16];
    vec4  uPointLightColInt[16];
};

layout(set = 0, binding = 1) uniform sampler2DArray uShadowCascades;
layout(set = 0, binding = 2) uniform samplerCube    uCarEnvCube;
layout(set = 0, binding = 3) uniform sampler2D      uPlanarReflTex;
layout(set = 0, binding = 4) uniform sampler2D      uTexArray[8];

float D_GGX(float NdotH, float roughness) {
    float a  = roughness * roughness;
    float a2 = max(a * a, 0.0001);
    float d  = (NdotH * NdotH) * (a2 - 1.0) + 1.0;
    return a2 / (PI * d * d);
}

float G_SchlickGGX(float NdotV, float roughness) {
    float r = roughness + 1.0;
    float k = (r * r) / 8.0;
    return NdotV / max(NdotV * (1.0 - k) + k, 0.0001);
}

float G_Smith(float NdotV, float NdotL, float roughness) {
    return G_SchlickGGX(NdotV, roughness) * G_SchlickGGX(NdotL, roughness);
}

vec3 F_Schlick(float cosTheta, vec3 F0) {
    return F0 + (1.0 - F0) * pow(clamp(1.0 - cosTheta, 0.0, 1.0), 5.0);
}

vec3 F_SchlickRoughness(float cosTheta, vec3 F0, float roughness) {
    return F0 + (max(vec3(1.0 - roughness), F0) - F0) * pow(clamp(1.0 - cosTheta, 0.0, 1.0), 5.0);
}

// 3-Cascade PCF Shadow Evaluation with normal-offset bias & 9-tap Poisson disk
float sampleCascadedShadow(vec3 worldPos, vec3 N, float viewDepth) {
    int cascade = 2;
    if (viewDepth < uShadowSplits.x)      cascade = 0;
    else if (viewDepth < uShadowSplits.y) cascade = 1;

    float normalBiasScale = (cascade == 0) ? 0.025 : ((cascade == 1) ? 0.075 : 0.18);
    float NdotL = max(dot(N, uSunDirIntensity.xyz), 0.0);
    vec3 biasedPos = worldPos + N * (normalBiasScale * (1.3 - 0.7 * NdotL));

    vec4 sc = uShadowViewProj[cascade] * vec4(biasedPos, 1.0);
    vec3 proj = sc.xyz / max(sc.w, 0.0001);
    vec2 uv = proj.xy * 0.5 + 0.5;

    if (uv.x < 0.002 || uv.x > 0.998 || uv.y < 0.002 || uv.y > 0.998 || proj.z < 0.0 || proj.z > 1.0) {
        return 1.0;
    }

    float depthBias = (cascade == 0) ? 0.00055 : ((cascade == 1) ? 0.0011 : 0.0018);
    depthBias += (1.0 - NdotL) * 0.0009;
    float receiverZ = proj.z - depthBias;

    const vec2 poisson[9] = vec2[](
        vec2( 0.00,  0.00),
        vec2(-0.84, -0.32),
        vec2( 0.76, -0.45),
        vec2(-0.35,  0.88),
        vec2( 0.62,  0.71),
        vec2(-0.92,  0.25),
        vec2( 0.24, -0.94),
        vec2(-0.18, -0.48),
        vec2( 0.42,  0.18)
    );
    float texel = uShadowSplits.w * ((cascade == 0) ? 1.35 : ((cascade == 1) ? 1.2 : 1.0));
    float vis = 0.0;
    for (int i = 0; i < 9; ++i) {
        float mapZ = texture(uShadowCascades, vec3(uv + poisson[i] * texel, float(cascade))).r;
        vis += (receiverZ <= mapZ) ? 1.0 : 0.0;
    }
    return vis * (1.0 / 9.0);
}

// Analytic Under-Car Contact Shadow across ALL active cars (grounds all 4 vehicles!)
float evaluateUnderCarContactShadow(vec3 worldPos) {
    int count = clamp(uActiveCarInfo.x, 1, 4);
    float minShadow = 1.0;
    for (int c = 0; c < count; ++c) {
        vec3 rel = worldPos - uCarPosBrake[c].xyz;
        if (dot(rel, rel) > 12.0) continue;
        vec3 cRight = uCarRightRev[c].xyz;
        vec3 cFwd   = uCarFwdHeadlight[c].xyz;
        vec3 cUp    = normalize(cross(cRight, cFwd));
        float lx = dot(rel, cRight);
        float ly = dot(rel, cUp);
        float lz = dot(rel, -cFwd);

        if (ly < -0.78 || ly > -0.05) continue;
        float hFade = 1.0 - smoothstep(-0.56, -0.12, abs(ly + 0.48));
        vec2 boxNorm = abs(vec2(lx / 0.90, lz / 2.20));
        float dBox = length(max(boxNorm - vec2(0.75, 0.80), vec2(0.0)));
        float occ = (1.0 - smoothstep(0.0, 0.36, dBox)) * hFade * 0.82;
        minShadow = min(minShadow, 1.0 - clamp(occ, 0.0, 0.82));
    }
    return minShadow;
}

// Dual Projected Car Headlights (illuminates dark gallery road, walls, and signs!)
vec3 evaluateHeadlights(vec3 worldPos, vec3 N, vec3 V, vec3 albedo, float metallic, float roughness) {
    int ownerIdx = clamp(uActiveCarInfo.z, 0, 3);
    float intensity = uCarFwdHeadlight[ownerIdx].w;
    if (intensity <= 0.01) return vec3(0.0);

    vec3 aimDir   = normalize(uHeadlightDir.xyz);
    float range   = uHeadlightPosL.w;
    float cosOut  = uHeadlightPosR.w;
    float cosIn   = uHeadlightDir.w;
    vec3 lampCols = vec3(1.0, 0.95, 0.86) * intensity;

    vec3 positions[2] = vec3[](uHeadlightPosL.xyz, uHeadlightPosR.xyz);
    vec3 total = vec3(0.0);
    for (int i = 0; i < 2; ++i) {
        vec3 toSurf = worldPos - positions[i];
        float dist  = length(toSurf);
        if (dist < 0.3 || dist > range) continue;
        vec3 L = -toSurf / dist;
        float spotCos = dot(-L, aimDir);
        if (spotCos <= cosOut) continue;

        float spotAtten = smoothstep(cosOut, cosIn, spotCos);
        float distAtten = pow(clamp(1.0 - dist / range, 0.0, 1.0), 1.6) / (1.0 + 0.045 * dist * dist);
        float NdotL = max(dot(N, L), 0.0);
        if (NdotL <= 0.0) continue;

        vec3 H = normalize(V + L);
        float NdotV = max(dot(N, V), 0.001);
        float NdotH = max(dot(N, H), 0.0);
        float HdotV = max(dot(H, V), 0.0);

        vec3 F0 = mix(vec3(0.04), albedo, metallic);
        vec3 F  = F_Schlick(HdotV, F0);
        float D = D_GGX(NdotH, max(roughness, 0.06));
        float G = G_Smith(NdotV, NdotL, max(roughness, 0.06));
        vec3 spec = (D * G * F) / max(4.0 * NdotV * NdotL, 0.001);
        vec3 kD = (vec3(1.0) - F) * (1.0 - metallic);

        total += (kD * albedo / PI + spec) * lampCols * (NdotL * spotAtten * distAtten * 24.0);
    }
    return total;
}

// Quintic C2-continuous procedural clouds (eliminates zenith cubic grid banding!)
float skyHash21(vec2 p) {
    p = fract(p * vec2(123.34, 456.21));
    p += dot(p, p + 45.32);
    return fract(p.x * p.y);
}

float skyCloudNoise(vec2 p) {
    vec2 i = floor(p);
    vec2 f = fract(p);
    vec2 u = f * f * f * (f * (f * 6.0 - 15.0) + 10.0);
    return mix(mix(skyHash21(i), skyHash21(i + vec2(1.0, 0.0)), u.x),
               mix(skyHash21(i + vec2(0.0, 1.0)), skyHash21(i + vec2(1.0, 1.0)), u.x), u.y);
}

float skyCloudFbm(vec2 p) {
    float s = 0.0, a = 0.5;
    const mat2 rot = mat2(0.80, -0.60, 0.60, 0.80);
    for (int i = 0; i < 5; ++i) {
        s += a * skyCloudNoise(p);
        p = rot * p * 2.07 + vec2(1.31, 0.73);
        a *= 0.5;
    }
    return s;
}

vec3 evaluateProceduralSkyNoClouds(vec3 dir) {
    vec3 sunDir = normalize(uSunDirIntensity.xyz);
    float up = clamp(dir.y, -0.2, 1.0);
    float sunCos = clamp(dot(dir, sunDir), -1.0, 1.0);

    vec3 zenithCol  = vec3(0.085, 0.23, 0.56);
    vec3 horizonCol = vec3(0.62,  0.73, 0.88);
    vec3 warmGlow   = vec3(1.05,  0.54, 0.20);

    float hFactor = pow(1.0 - clamp(up, 0.0, 1.0), 3.2);
    vec3 sky = mix(zenithCol, horizonCol, hFactor);

    float mieWide  = pow(max(sunCos, 0.0), 5.0) * (0.45 + 0.55 * hFactor);
    float mieTight = pow(max(sunCos, 0.0), 42.0);
    sky += warmGlow * (mieWide * 0.65 + mieTight * 1.15);

    if (dir.y < 0.0) {
        vec3 seaHoriz = vec3(0.14, 0.26, 0.38);
        sky = mix(sky, seaHoriz, clamp(-dir.y * 5.0, 0.0, 1.0));
    }
    return sky;
}

vec3 evaluateFullProceduralSky(vec3 dir) {
    vec3 sunDir = normalize(uSunDirIntensity.xyz);
    vec3 sky = evaluateProceduralSkyNoClouds(dir);
    float sunCos = dot(dir, sunDir);

    if (dir.y > -0.05) {
        float sunDisc = smoothstep(0.99945, 0.99975, sunCos);
        float corona  = pow(max(sunCos, 0.0), 220.0) * 1.8;
        sky += uSunColor.rgb * (sunDisc * 36.0 + corona);
    }

    if (dir.y > 0.015) {
        float t = uCameraPosTime.w * 0.006;
        vec2 skyUv = (dir.xz / (dir.y + 0.16)) * 0.72 + vec2(t, -t * 0.6);
        float nBase = skyCloudFbm(skyUv);
        float nDet  = skyCloudFbm(skyUv * 2.6 + vec2(3.1, 1.7));
        float density = smoothstep(0.47, 0.82, nBase * 0.75 + nDet * 0.28);
        float horizonFade = smoothstep(0.015, 0.18, dir.y);
        density *= horizonFade * 0.82;

        if (density > 0.002) {
            vec2 sunStep = normalize(sunDir.xz + vec2(0.001)) * 0.08;
            float nSun = skyCloudFbm(skyUv + sunStep);
            float lit = clamp(0.55 + (nSun - nBase) * 2.8, 0.18, 1.0);
            float silverLining = pow(max(sunCos, 0.0), 12.0) * (1.0 - density * 0.6);

            vec3 cloudDark  = vec3(0.32, 0.38, 0.52);
            vec3 cloudLit   = uSunColor.rgb * 1.45 + vec3(0.25, 0.26, 0.30);
            vec3 cloudColor = mix(cloudDark, cloudLit, lit) + uSunColor.rgb * silverLining * 0.9;
            sky = mix(sky, cloudColor, density);
        }
    }
    return sky;
}

float computeAtmosphericFogFactor(vec3 worldPos) {
    vec3 toFrag = worldPos - uCameraPosTime.xyz;
    float dist = length(toFrag);
    float density = uFogColorParams.a;
    float heightAtten = exp(-max(worldPos.y, 0.0) * 0.0065);
    return clamp(1.0 - exp(-dist * density * (0.55 + 0.45 * heightAtten)), 0.0, 0.92);
}

vec3 applyAtmosphericPerspective(vec3 linearColor, vec3 worldPos) {
    vec3 toFrag = worldPos - uCameraPosTime.xyz;
    float dist = length(toFrag);
    vec3 viewDir = toFrag / max(dist, 0.001);
    float fogAmount = computeAtmosphericFogFactor(worldPos);
    vec3 aerialCol = mix(uFogColorParams.rgb, evaluateProceduralSkyNoClouds(normalize(vec3(viewDir.x, max(viewDir.y, 0.02), viewDir.z))), 0.55);
    return mix(linearColor, aerialCol, fogAmount);
}

// Local road-corridor parallax correction for raster dynamic cubemap probe
vec3 parallaxCorrectProbeDir(vec3 R, vec3 worldPos) {
    float rad = uProbeOriginRadius.w;
    if (rad <= 0.5) return R;
    vec3 probePos = uProbeOriginRadius.xyz;
    vec3 rel = worldPos - probePos;
    if (dot(rel, rel) > rad * rad * 0.85) return R;
    // Intersect ray (worldPos, R) with sphere of radius `rad` around probePos (ground plane clamped at probePos.y - 0.88)
    float b = dot(rel, R);
    float c = dot(rel, rel) - rad * rad;
    float disc = b * b - c;
    float tHit = (disc > 0.0) ? (-b + sqrt(disc)) : rad;
    float groundY = probePos.y - 0.88;
    if (R.y < -0.02 && worldPos.y > groundY) {
        float tGround = (groundY - worldPos.y) / R.y;
        if (tGround > 0.05) tHit = min(tHit, tGround);
    }
    vec3 hitWorld = worldPos + R * max(tHit, 0.25);
    return normalize(hitWorld - probePos);
}
