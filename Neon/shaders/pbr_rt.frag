#version 450

// Hardware Ray-Traced Reflections G-Buffer + Base Shading Shader
// Emits base HDR shading (omitting raster specular IBL on RT surfaces to prevent double-counting)
// plus world-space normal/roughness and energy-conserving Fresnel reflection weights for rt_reflect.comp!

layout(location = 0) in vec3 inWorldPos;
layout(location = 1) in vec3 inNormal;
layout(location = 2) in vec4 inTangent;
layout(location = 3) in vec2 inUV;
layout(location = 4) in vec4 inColor;
layout(location = 5) in float inViewDepth;

layout(location = 0) out vec4 outColor;
layout(location = 1) out vec4 outNormalRough; // xyz = world normal, w = effective roughness (-1 if non-RT)
layout(location = 2) out vec4 outReflParams;  // rgb = Fresnel reflection weight (fog-attenuated), a = category (0=none, 1=car/metal, 2=wet road)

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
    vec4 skyZenithColor;  // rgb = zenith, w = totalTrackLength (m)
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
layout(set = 0, binding = 2) uniform samplerCube envCube;
layout(set = 0, binding = 3) uniform sampler2D planarRefl;
layout(set = 0, binding = 4) uniform sampler2D rockAlbedo;
layout(set = 0, binding = 5) uniform sampler2D rockNormal;
layout(set = 0, binding = 6) uniform sampler2D waterDepthTex;

layout(set = 1, binding = 0) uniform sampler2D texAlbedo;
layout(set = 1, binding = 1) uniform sampler2D texNormal;
layout(set = 1, binding = 2) uniform sampler2D texORM;

layout(push_constant) uniform ObjectPC {
    mat4 model;
    vec4 baseColor;
    vec4 matParams;
    vec4 emissive;
} pc;

const float PI = 3.14159265359;

float hash21(vec2 p) {
    p = fract(p * vec2(234.34, 435.345));
    p += dot(p, p + 34.23);
    return fract(p.x * p.y);
}

float vnoise(vec2 p) {
    vec2 i = floor(p);
    vec2 f = fract(p);
    vec2 u = f * f * (3.0 - 2.0 * f);
    return mix(mix(hash21(i), hash21(i + vec2(1.0, 0.0)), u.x),
               mix(hash21(i + vec2(0.0, 1.0)), hash21(i + vec2(1.0, 1.0)), u.x), u.y);
}

float D_GGX(float NdotH, float roughness) {
    float a = roughness * roughness;
    float a2 = a * a;
    float d = NdotH * NdotH * (a2 - 1.0) + 1.0;
    return a2 / max(PI * d * d, 1e-6);
}

float G_SchlickGGX(float NdotV, float k) {
    return NdotV / max(NdotV * (1.0 - k) + k, 1e-6);
}

float G_Smith(float NdotV, float NdotL, float roughness) {
    float r = roughness + 1.0;
    float k = (r * r) / 8.0;
    return G_SchlickGGX(NdotV, k) * G_SchlickGGX(NdotL, k);
}

vec3 F_Schlick(float cosTheta, vec3 F0) {
    return F0 + (1.0 - F0) * pow(clamp(1.0 - cosTheta, 0.0, 1.0), 5.0);
}

vec3 F_SchlickRoughness(float cosTheta, vec3 F0, float roughness) {
    return F0 + (max(vec3(1.0 - roughness), F0) - F0) * pow(clamp(1.0 - cosTheta, 0.0, 1.0), 5.0);
}

float sampleShadowCascade(int cascadeIdx, vec3 worldPos, vec3 N) {
    float normalBias = (cascadeIdx == 0) ? 0.035 : ((cascadeIdx == 1) ? 0.11 : 0.30);
    vec4 lsPos = ubo.lightSpace[cascadeIdx] * vec4(worldPos + N * normalBias, 1.0);
    vec3 proj = lsPos.xyz / lsPos.w;
    vec2 uv = proj.xy * 0.5 + 0.5;
    if (uv.x < 0.002 || uv.x > 0.998 || uv.y < 0.002 || uv.y > 0.998 || proj.z <= 0.0 || proj.z >= 1.0) {
        return 1.0;
    }

    float bias = (cascadeIdx == 0) ? 0.00045 : ((cascadeIdx == 1) ? 0.00085 : 0.0014);
    float texel = 1.0 / max(ubo.cascadeSplits.w, 512.0);
    float radius = (cascadeIdx == 0) ? 1.55 : ((cascadeIdx == 1) ? 1.35 : 1.15);

    const vec2 offsets[9] = vec2[](
        vec2( 0.00,  0.00),
        vec2( 0.54,  0.12), vec2(-0.48,  0.24),
        vec2( 0.14, -0.58), vec2(-0.22, -0.52),
        vec2( 0.82, -0.45), vec2(-0.84, -0.35),
        vec2( 0.42,  0.84), vec2(-0.56,  0.76)
    );

    float ang = hash21(floor(worldPos.xz * 8.0)) * 6.28318;
    float ca = cos(ang), sa = sin(ang);
    mat2 rot = mat2(ca, -sa, sa, ca);

    float lit = 0.0;
    for (int i = 0; i < 9; ++i) {
        vec2 off = (rot * offsets[i]) * texel * radius;
        float depth = texture(shadowMap, vec3(uv + off, float(cascadeIdx))).r;
        lit += (proj.z - bias <= depth) ? 1.0 : 0.0;
    }
    return lit / 9.0;
}

float computeShadow(vec3 worldPos, vec3 N) {
    float d = inViewDepth;
    int cIdx = 2;
    if (d < ubo.cascadeSplits.x) cIdx = 0;
    else if (d < ubo.cascadeSplits.y) cIdx = 1;
    else if (d > ubo.cascadeSplits.z) return 1.0;

    float s = sampleShadowCascade(cIdx, worldPos, N);
    if (cIdx == 0 && d > ubo.cascadeSplits.x * 0.85) {
        float t = clamp((d - ubo.cascadeSplits.x * 0.85) / (ubo.cascadeSplits.x * 0.15), 0.0, 1.0);
        s = mix(s, sampleShadowCascade(1, worldPos, N), t);
    } else if (cIdx == 1 && d > ubo.cascadeSplits.y * 0.85) {
        float t = clamp((d - ubo.cascadeSplits.y * 0.85) / (ubo.cascadeSplits.y * 0.15), 0.0, 1.0);
        s = mix(s, sampleShadowCascade(2, worldPos, N), t);
    }
    return s;
}

vec3 evalPBRLight(vec3 N, vec3 V, vec3 L, vec3 radiance, vec3 albedo, float roughness, float metallic, float clearcoat) {
    float NdotL = max(dot(N, L), 0.0);
    if (NdotL <= 0.0) return vec3(0.0);
    float NdotV = max(dot(N, V), 0.001);
    vec3 H = normalize(V + L);
    float NdotH = max(dot(N, H), 0.0);
    float HdotV = max(dot(H, V), 0.0);

    vec3 F0 = mix(vec3(0.04), albedo, metallic);
    float D = D_GGX(NdotH, roughness);
    float G = G_Smith(NdotV, NdotL, roughness);
    vec3 F = F_Schlick(HdotV, F0);

    vec3 spec = (D * G * F) / max(4.0 * NdotV * NdotL, 1e-5);
    vec3 kD = (vec3(1.0) - F) * (1.0 - metallic);
    vec3 baseBRDF = (kD * albedo / PI + spec) * radiance * NdotL;

    if (clearcoat > 0.01) {
        float ccRough = 0.042;
        float Dcc = D_GGX(NdotH, ccRough);
        float Gcc = G_Smith(NdotV, NdotL, ccRough);
        float Fcc = 0.04 + 0.96 * pow(1.0 - HdotV, 5.0);
        vec3 ccSpec = vec3(Dcc * Gcc * Fcc / max(4.0 * NdotV * NdotL, 1e-5)) * radiance * NdotL * clearcoat;
        baseBRDF = baseBRDF * (1.0 - clearcoat * Fcc) + ccSpec;
    }
    return baseBRDF;
}

float evalGridBoxPaint(float sFromFinish, float latN) {
    if (sFromFinish < 4.5 || sFromFinish > 33.5) return 0.0;
    const float slotS[4]   = float[](9.0, 16.0, 23.0, 30.0);
    const float slotLat[4] = float[](-0.392, 0.392, -0.392, 0.392);
    float m = 0.0;
    for (int i = 0; i < 4; ++i) {
        float ds = sFromFinish - slotS[i];
        float dl = abs(latN - slotLat[i]);
        float frontBar = smoothstep(0.18, 0.06, abs(ds + 2.45)) * smoothstep(0.21, 0.17, dl);
        float sideLegs = smoothstep(0.036, 0.014, abs(dl - 0.195)) *
                         smoothstep(-2.60, -2.42, ds) * smoothstep(-0.75, -0.95, ds);
        m = max(m, max(frontBar, sideLegs));
    }
    return m;
}

void main() {
    int matId = int(pc.matParams.x + 0.5);

    if (pc.emissive.w > 1.5) {
        vec4 cs = texture(texAlbedo, inUV);
        outColor = vec4(0.01, 0.012, 0.016, cs.a * pc.baseColor.a);
        outNormalRough = vec4(0.0, 0.0, 0.0, -1.0);
        outReflParams  = vec4(0.0);
        return;
    }

    vec3 V = normalize(ubo.cameraPosTime.xyz - inWorldPos);
    vec3 geomN = normalize(inNormal);
    if (!gl_FrontFacing) geomN = -geomN;
    vec3 T = normalize(inTangent.xyz - geomN * dot(geomN, inTangent.xyz));
    vec3 B = cross(geomN, T) * inTangent.w;
    mat3 TBN = mat3(T, B, geomN);

    vec4 texCol = texture(texAlbedo, inUV);
    if (pc.emissive.w > 0.5 && pc.emissive.w < 1.5) {
        if (texCol.a < 0.36) discard;
    }

    vec3 orm = texture(texORM, inUV).rgb;
    vec3 mapN = texture(texNormal, inUV).xyz * 2.0 - 1.0;

    vec3 albedo = texCol.rgb * pc.baseColor.rgb;
    float ao = orm.r;
    float roughness = clamp(orm.g * pc.matParams.y, 0.035, 0.98);
    float metallic  = clamp(orm.b * pc.matParams.z, 0.0, 1.0);
    float clearcoat = pc.matParams.w;
    float alphaOut  = pc.baseColor.a;
    vec3 N = normalize(TBN * mapN);
    float dampMask = 0.0;
    float poolMask = 0.0;

    if (matId == 0) {
        vec2 uv2 = mat2(0.866, -0.5, 0.5, 0.866) * (inUV * 0.47) + vec2(3.7, 1.9);
        vec3 altCol = texture(texAlbedo, uv2).rgb;
        vec3 altN   = texture(texNormal, uv2).xyz * 2.0 - 1.0;
        float macroBreak = vnoise(inWorldPos.xz * 0.038);
        albedo = mix(texCol.rgb, altCol, 0.38) * mix(0.87, 1.11, macroBreak);
        N = normalize(TBN * normalize(mix(mapN, altN, 0.36)));

        float rubber = inColor.r;
        float latN   = inColor.g;
        ao *= inColor.b;

        albedo *= (1.0 - rubber * 0.28);
        roughness = mix(roughness, 0.64, rubber * 0.35);

        float trackLen = max(ubo.skyZenithColor.w, 100.0);
        float sWorld = inUV.y / 0.14;
        float sMod = mod(sWorld, trackLen);
        float sFromFinish = trackLen - sMod;
        float paintWear = smoothstep(0.28, 0.78, vnoise(inWorldPos.xz * 1.45) * 0.65 + vnoise(inWorldPos.xz * 0.25) * 0.35);
        float edgeLine = smoothstep(0.030, 0.009, abs(abs(latN) - 0.915));
        float dashPhase = fract(inUV.y * 0.72);
        float centerDash = smoothstep(0.022, 0.008, abs(latN)) * step(0.45, dashPhase);
        float gridBox = evalGridBoxPaint(sFromFinish, latN);
        float paintMask = clamp(max(max(edgeLine, centerDash * 0.88), gridBox * 0.92) * (0.68 + 0.32 * paintWear), 0.0, 1.0);
        albedo = mix(albedo, vec3(0.82, 0.80, 0.76), paintMask * 0.86);
        roughness = mix(roughness, 0.68, paintMask * 0.5);

        vec2 wUV = vec2(fract(sMod / trackLen), clamp(latN * 0.5 + 0.5, 0.0, 1.0));
        vec4 wTex = texture(waterDepthTex, wUV);
        float waterDepthMm = wTex.r * 12.0;
        dampMask = clamp(wTex.g, 0.0, 1.0);
        poolMask = smoothstep(0.45, 3.8, waterDepthMm);

        if (dampMask > 0.015 || poolMask > 0.015) {
            albedo *= mix(1.0, 0.52, dampMask);
            albedo *= mix(1.0, 0.72, poolMask);
            roughness = mix(roughness, 0.34, dampMask * 0.88);
            roughness = mix(roughness, 0.035, poolMask);

            float t = ubo.cameraPosTime.w;
            float r1 = vnoise(inWorldPos.xz * 2.8 + vec2(t * 0.65, -t * 0.42));
            float r2 = vnoise(inWorldPos.xz * 6.2 - vec2(t * 0.95, t * 0.55));
            vec3 rippleN = normalize(geomN + vec3((r1 - 0.5) * 0.018 + (r2 - 0.5) * 0.011, 0.0, (r2 - 0.5) * 0.018));
            N = normalize(mix(N, rippleN, clamp(dampMask * 0.35 + poolMask * 0.92, 0.0, 0.97)));
        }
    } else if (matId == 2) {
        float rockW  = inColor.r;
        float shoreW = inColor.g;
        float grassV = inColor.b;

        vec2 uvGrass2 = mat2(0.8, 0.6, -0.6, 0.8) * (inUV * 0.37);
        vec3 grassCol = mix(texCol.rgb, texture(texAlbedo, uvGrass2).rgb, 0.42);
        grassCol *= mix(vec3(0.85, 0.92, 0.78), vec3(1.16, 1.04, 0.84), grassV);

        vec3 blendW = pow(abs(geomN), vec3(4.0));
        blendW /= max(blendW.x + blendW.y + blendW.z, 1e-4);
        vec3 rX = texture(rockAlbedo, inWorldPos.zy * 0.085).rgb;
        vec3 rY = texture(rockAlbedo, inWorldPos.xz * 0.085).rgb;
        vec3 rZ = texture(rockAlbedo, inWorldPos.xy * 0.085).rgb;
        vec3 rockCol = rX * blendW.x + rY * blendW.y + rZ * blendW.z;

        vec3 shoreCol = vec3(0.76, 0.68, 0.54) * (0.85 + 0.3 * vnoise(inWorldPos.xz * 0.25));
        albedo = mix(grassCol, rockCol, rockW);
        albedo = mix(albedo, shoreCol, shoreW * 0.72);
        roughness = mix(0.88, 0.84, rockW);
        metallic = 0.0;
        N = normalize(mix(geomN, N, 0.55));
    } else if (matId == 22) {
        float t = ubo.cameraPosTime.w;
        vec2 p = inWorldPos.xz;
        float w1 = vnoise(p * 0.14 + vec2(t * 0.55, t * 0.32));
        float w2 = vnoise(p * 0.34 - vec2(t * 0.82, -t * 0.48));
        float w3 = vnoise(p * 0.95 + vec2(-t * 1.15, t * 0.90));
        float eps = 0.35;
        float hC = w1 * 0.50 + w2 * 0.32 + w3 * 0.18;
        float hX = vnoise((p + vec2(eps, 0.0)) * 0.14 + vec2(t * 0.55, t * 0.32)) * 0.50
                 + vnoise((p + vec2(eps, 0.0)) * 0.34 - vec2(t * 0.82, -t * 0.48)) * 0.32
                 + vnoise((p + vec2(eps, 0.0)) * 0.95 + vec2(-t * 1.15, t * 0.90)) * 0.18;
        float hZ = vnoise((p + vec2(0.0, eps)) * 0.14 + vec2(t * 0.55, t * 0.32)) * 0.50
                 + vnoise((p + vec2(0.0, eps)) * 0.34 - vec2(t * 0.82, -t * 0.48)) * 0.32
                 + vnoise((p + vec2(0.0, eps)) * 0.95 + vec2(-t * 1.15, t * 0.90)) * 0.18;
        N = normalize(vec3((hC - hX) * 0.72, 1.0, (hC - hZ) * 0.72));

        float shallow = inColor.r;
        vec3 deepCobalt = vec3(0.012, 0.075, 0.21);
        vec3 turquoise  = vec3(0.045, 0.27, 0.35);
        albedo = mix(deepCobalt, turquoise, shallow * 0.85);
        float foam = smoothstep(0.84, 0.98, shallow) * smoothstep(0.45, 0.78, w2 + sin(t * 2.0 + p.x * 0.2) * 0.15);
        albedo = mix(albedo, vec3(0.82, 0.88, 0.90), foam * 0.65);
        roughness = mix(0.070, 0.21, clamp(inViewDepth / 1800.0, 0.0, 1.0));
        metallic = 0.02;
        clearcoat = 0.35;
    } else if (matId == 9) {
        N = geomN;
        float flake1 = hash21(floor(inWorldPos.xz * 280.0 + inWorldPos.yy * 280.0));
        float flakeSparkle = smoothstep(0.86, 0.99, flake1) * 0.10;
        float NdotV = max(dot(N, V), 0.0);
        vec3 deepTone   = pc.baseColor.rgb * 0.36;
        vec3 brightTone = pc.baseColor.rgb * 1.05;
        albedo = mix(deepTone, brightTone, pow(NdotV, 0.72)) + pc.baseColor.rgb * flakeSparkle * 0.35;
        metallic = clamp(pc.matParams.z, 0.0, 0.95);
        roughness = clamp(pc.matParams.y, 0.08, 0.45);
        clearcoat = pc.matParams.w;
    } else if (matId == 10) {
        N = geomN;
        float NdotV = max(dot(N, V), 0.0);
        float fresnel = 0.06 + 0.94 * pow(1.0 - NdotV, 4.5);
        albedo = vec3(0.02, 0.03, 0.045);
        roughness = 0.035;
        metallic = 0.0;
        clearcoat = 1.0;
        alphaOut = clamp(mix(0.32, 0.86, fresnel), 0.30, 0.88);
    } else if (matId >= 11 && matId <= 20) {
        albedo = texCol.rgb * pc.baseColor.rgb * inColor.rgb;
        if (matId == 14 || matId == 15) {
            N = normalize(TBN * mapN);
        } else {
            N = geomN;
        }
    } else {
        albedo = texCol.rgb * pc.baseColor.rgb * inColor.rgb;
        if (matId == 7) {
            N = normalize(mix(geomN, vec3(0.0, 1.0, 0.0), 0.36));
        }
    }

    // Direct Sun + 3-Cascade Shadows
    vec3 sunDir = normalize(ubo.sunDirIntensity.xyz);
    vec3 sunRad = ubo.sunColorFogDist.rgb * ubo.sunDirIntensity.w;
    float shadow = (matId == 22) ? 1.0 : computeShadow(inWorldPos, geomN);

    vec3 Lo = evalPBRLight(N, V, sunDir, sunRad * shadow, albedo, roughness, metallic, clearcoat);

    if (matId == 7) {
        float backLight = pow(clamp(dot(V, -sunDir), 0.0, 1.0), 3.0);
        Lo += albedo * sunRad * backLight * 0.25 * shadow;
    }

    // Car Headlight Spotlights
    if (matId != 9 && matId != 10 && matId != 17 && matId != 18) {
        for (int h = 0; h < 2; ++h) {
            float hlInt = ubo.headlightPos[h].w;
            if (hlInt <= 0.01) continue;
            vec3 toLight = ubo.headlightPos[h].xyz - inWorldPos;
            float dist = length(toLight);
            if (dist < 68.0 && dist > 0.25) {
                vec3 L = toLight / dist;
                float spotCos = dot(-L, normalize(ubo.headlightDir[h].xyz));
                float cone = smoothstep(ubo.headlightDir[h].w, ubo.headlightDir[h].w + 0.14, spotCos);
                float atten = cone / (1.0 + 0.045 * dist + 0.0085 * dist * dist);
                vec3 hlRad = vec3(1.0, 0.95, 0.86) * hlInt * atten;
                Lo += evalPBRLight(N, V, L, hlRad, albedo, max(roughness, 0.45), metallic * 0.35, 0.0);
            }
        }
    }

    // Covered Cliffside Gallery Overhead Warm Sodium Lamps
    float nearGalleryShade = 0.0;
    for (int g = 0; g < 16; ++g) {
        float rad = ubo.galleryLightsPos[g].w;
        if (rad <= 0.1) break;
        vec3 toG = ubo.galleryLightsPos[g].xyz - inWorldPos;
        float dist = length(toG);
        if (dist < rad) {
            nearGalleryShade = max(nearGalleryShade, smoothstep(rad, rad * 0.45, dist));
            vec3 L = toG / max(dist, 0.05);
            float fall = clamp(1.0 - dist / rad, 0.0, 1.0);
            float atten = (fall * fall) / (1.0 + 0.095 * dist * dist);
            vec3 gRad = ubo.galleryLightsCol[g].rgb * ubo.galleryLightsCol[g].w * atten;
            Lo += evalPBRLight(N, V, L, gRad, albedo, roughness, metallic, clearcoat);
        }
    }

    // Indirect Diffuse + Energy-Conserving RT Reflection Classification (ZERO double-counting!)
    float NdotV = max(dot(N, V), 0.001);
    vec3 R = reflect(-V, N);

    vec3 rawSkyAmb = mix(ubo.skyHorizonColor.rgb * 0.68, ubo.skyZenithColor.rgb * 0.85, N.y * 0.5 + 0.5);
    float skyLuma  = dot(rawSkyAmb, vec3(0.299, 0.587, 0.114));
    vec3 skyAmb    = mix(rawSkyAmb, vec3(skyLuma) * vec3(0.95, 0.98, 1.04), 0.42);
    vec3 groundAmb = vec3(0.28, 0.25, 0.21);
    vec3 hemiAmb   = mix(groundAmb, skyAmb, N.y * 0.5 + 0.5) * 0.52;
    hemiAmb = mix(hemiAmb * vec3(0.95, 0.97, 1.01), hemiAmb, shadow);
    float roofOccl = nearGalleryShade * (1.0 - shadow);
    hemiAmb *= mix(1.0, 0.26, roofOccl);

    vec3 F0 = mix(vec3(0.04), albedo, metallic);
    vec3 F_env = F_SchlickRoughness(NdotV, F0, roughness);
    vec3 kD_env = (vec3(1.0) - F_env) * (1.0 - metallic);
    vec3 diffuseIBL = kD_env * albedo * hemiAmb * ao;

    // Atmospheric Aerial Perspective factor (computed early so RT reflection weight matches fog attenuation)
    float fogDensity = ubo.sunColorFogDist.w;
    float distFog = 1.0 - exp(-inViewDepth * fogDensity);
    float heightFactor = exp(-max(inWorldPos.y - 10.0, 0.0) * 0.0035);
    float fogAmount = clamp(distFog * mix(0.45, 1.0, heightFactor), 0.0, 0.85);
    float sunAlign = pow(max(dot(-V, sunDir), 0.0), 6.0);
    vec3 fogColor = mix(ubo.skyHorizonColor.rgb * vec3(0.84, 0.92, 1.08),
                        ubo.sunColorFogDist.rgb * 0.92, sunAlign * 0.45);

    bool isRtCarMetal = (matId == 9 || matId == 10 || matId == 13 || matId == 16 || matId == 4);
    float wetBlend = (matId == 0) ? clamp(poolMask * 1.0 + dampMask * 0.42, 0.0, 1.0) : 0.0;
    bool isRtWetRoad = (matId == 0 && (poolMask > 0.03 || dampMask > 0.12) && inViewDepth < 260.0);

    vec3 specIBL = vec3(0.0);
    vec3 clearcoatIBL = vec3(0.0);
    float rtCategory = 0.0;
    float rtRough = -1.0;
    vec3 rtWeight = vec3(0.0);

    if (isRtCarMetal) {
        // Vehicle paint, glass, alloy wheels, brake calipers & steel guardrails -> Hardware Ray-Queried Reflection!
        rtCategory = 1.0;
        float Fcc = 0.04 + 0.96 * pow(1.0 - NdotV, 5.0);
        if (matId == 10) {
            // Automotive glass: additive Fresnel reflection over blended cabin interior
            rtRough = 0.025;
            rtWeight = vec3(Fcc * 1.18) * (1.0 - fogAmount);
            diffuseIBL *= (1.0 - Fcc * 0.5);
        } else if (clearcoat > 0.01) {
            // Glossy clearcoat paint & painted calipers: combined metallic base + sharp clearcoat Fresnel
            rtRough = mix(0.028, roughness, 0.22);
            vec3 baseW = F_env * ao * (1.0 - roughness * 0.48) * (1.0 - clearcoat * Fcc);
            vec3 ccW   = vec3(Fcc * clearcoat * 1.14);
            rtWeight = (baseW + ccW) * (1.0 - fogAmount);
            diffuseIBL *= (1.0 - clearcoat * Fcc * 0.5);
        } else {
            // Brushed aluminum rims / metal guardrails
            rtRough = roughness;
            rtWeight = F_env * ao * (1.0 - roughness * 0.45) * (1.0 - fogAmount);
        }
        // ZERO raster specIBL / clearcoatIBL added to outColor!
    } else if (isRtWetRoad) {
        // Standing & damp wet asphalt -> Hardware Ray-Queried Reflection!
        rtCategory = 2.0;
        rtRough = roughness;
        float Fw = 0.055 + 0.945 * pow(1.0 - NdotV, 4.2);
        vec3 dampW = F_env * ao * (1.0 - roughness * 0.52);
        vec3 poolW = vec3(Fw * 1.12) * ao;
        rtWeight = mix(dampW, poolW, poolMask) * wetBlend * (1.0 - fogAmount);

        // Smooth transition on barely damp edges: blend only the dry residual (1 - wetBlend)
        vec3 dryEnv = mix(groundAmb, skyAmb, clamp(R.y * 0.5 + 0.5, 0.0, 1.0)) * mix(1.0, 0.28, roofOccl);
        specIBL = dryEnv * F_env * ao * (1.0 - roughness * 0.55) * (1.0 - wetBlend);
    } else if (matId == 22) {
        float rUp = max(R.y, 0.0);
        vec3 seaEnv = mix(ubo.skyHorizonColor.rgb, ubo.skyZenithColor.rgb, pow(rUp, 0.52));
        seaEnv += ubo.sunColorFogDist.rgb * pow(max(dot(R, sunDir), 0.0), 180.0) * 6.5;
        specIBL = seaEnv * F_env * ao * (1.0 - roughness * 0.55);
        float Fcc = 0.04 + 0.96 * pow(1.0 - NdotV, 5.0);
        clearcoatIBL = seaEnv * Fcc * clearcoat;
    } else {
        vec3 matteEnv = mix(groundAmb, skyAmb, clamp(R.y * 0.5 + 0.5, 0.0, 1.0)) * mix(1.0, 0.28, roofOccl);
        specIBL = matteEnv * F_env * ao * (1.0 - roughness * 0.55);
    }

    vec3 color = Lo + diffuseIBL + specIBL + clearcoatIBL + pc.emissive.rgb;
    color = mix(color, fogColor, fogAmount);

    outColor = vec4(color, alphaOut);
    outNormalRough = vec4(N, rtRough);
    outReflParams  = vec4(rtWeight, rtCategory);
}
