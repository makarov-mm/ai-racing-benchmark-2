// Shared body for scene.frag (2 outputs: HDR + ReflGuide) and scene_refl.frag (1 output: HDR)
layout(location = 0) in vec3 vWorldPos;
layout(location = 1) in vec3 vWorldNormal;
layout(location = 2) in vec4 vWorldTangent;
layout(location = 3) in vec2 vUV;
layout(location = 4) in vec4 vColor;
layout(location = 5) flat in uint vMaterialId;
layout(location = 6) in float vViewDepth;

layout(push_constant) uniform ScenePush {
    mat4 model;
    vec4 params; // x = useInstancing, y = cascadeIdx, z = carIndex (-1 for world, 0..3 for cars), w = alphaMul
} pc;

layout(location = 0) out vec4 outHdrColor;
#ifndef REFL_SINGLE_ATTACHMENT
layout(location = 1) out vec4 outReflGuide;
#endif

vec4 sampleAntiTile(int texIdx, vec2 uv, vec3 worldPos) {
    float macroJitter = sin(worldPos.x * 0.037 + worldPos.z * 0.029) * 0.5 + 0.5;
    vec4 nearS = texture(uTexArray[texIdx], uv);
    vec4 farS  = texture(uTexArray[texIdx], uv * 0.31 + vec2(0.37, 0.71));
    return mix(nearS, farS, 0.22 + 0.18 * macroJitter);
}

void main() {
    vec3 Ngeom = normalize(vWorldNormal);
    vec3 T     = normalize(vWorldTangent.xyz - Ngeom * dot(vWorldTangent.xyz, Ngeom));
    vec3 B     = cross(Ngeom, T) * vWorldTangent.w;
    mat3 TBN   = mat3(T, B, Ngeom);

    vec3  albedo       = vColor.rgb;
    float metallic     = 0.0;
    float roughness    = 0.75;
    float ao           = 1.0;
    float clearcoat    = 0.0;
    float clearcoatRgh = 0.035;
    vec3  emissive     = vec3(0.0);
    float outAlpha     = 1.0;
    bool  useCarProbe  = false;
    float waterDepthMm = 0.0;
    float wetness      = 0.0;
    vec3  N            = Ngeom;

    const int  carIdx     = clamp(int(pc.params.z + 0.5), 0, 3);
    const bool isReflPass = (uGroundAmbient.a > 0.5);
    const bool rtEnabled  = (!isReflPass && uActiveCarInfo.y > 0);

    if (vMaterialId == 0u || vMaterialId == 1u) {
        vec2 roadUv = vUV * 6.2;
        vec4 albTex = sampleAntiTile(0, roadUv, vWorldPos);
        vec4 nrTex  = sampleAntiTile(1, roadUv, vWorldPos);

        float encodedWater = clamp(vColor.a, 0.0, 1.0);
        waterDepthMm = encodedWater * 12.0;

        if (waterDepthMm > 0.02) {
            float edgeNoise = texture(uTexArray[0], vWorldPos.xz * 0.16).r * 0.65
                            + texture(uTexArray[1], vWorldPos.xz * 0.48).a * 0.35;
            waterDepthMm = max(0.0, waterDepthMm - (1.0 - edgeNoise) * 0.55);
        }
        float dampFilm = (vMaterialId == 1u)
            ? clamp(smoothstep(0.01, 0.85, waterDepthMm) + 0.25 * smoothstep(0.0, 0.12, encodedWater), 0.0, 1.0)
            : smoothstep(0.02, 0.90, waterDepthMm);
        float poolFactor = smoothstep(0.35, 1.65, waterDepthMm);
        wetness = clamp(max(dampFilm * 0.45, poolFactor), 0.0, 1.0);

        vec3 nLocal = vec3(nrTex.xy * 2.0 - 1.0, 1.0);
        nLocal.xy *= mix(0.75, 0.003, smoothstep(0.08, 1.25, waterDepthMm));

        if (poolFactor > 0.02) {
            float t = uCameraPosTime.w;
            vec2 wp = vWorldPos.xz;
            float rip1 = sin(wp.x * 7.5 + wp.y * 5.2 + t * 2.6) * cos(wp.x * 4.8 - wp.y * 8.1 - t * 2.1);
            float rip2 = sin(wp.x * 16.0 - wp.y * 13.0 + t * 3.8);
            vec2 rippleGrad = vec2(rip1 * 0.012 + rip2 * 0.005, (rip2 - rip1) * 0.009) * poolFactor;
            nLocal.xy += rippleGrad;
        }
        N = normalize(TBN * normalize(nLocal));

        float darken = mix(1.0, 0.48, smoothstep(0.02, 1.80, waterDepthMm + dampFilm * 0.65));
        albedo    = albTex.rgb * vColor.rgb * darken;
        float dryRough = clamp(nrTex.b * 1.04, 0.74, 0.93);
        roughness = mix(mix(dryRough, 0.30, dampFilm), 0.028, poolFactor);
        ao        = nrTex.a;
    }
    else if (vMaterialId == 2u) {
        vec4 nrTex = texture(uTexArray[1], vWorldPos.xz * 1.4);
        float markWet = clamp(vColor.a, 0.0, 1.0);
        albedo    = vColor.rgb * (0.86 + 0.18 * nrTex.a) * mix(1.0, 0.72, markWet);
        roughness = mix(0.58, 0.05, markWet);
        wetness   = markWet * 0.85;
        waterDepthMm = markWet * 3.0;
        N = normalize(TBN * normalize(vec3((nrTex.xy * 2.0 - 1.0) * mix(0.28, 0.03, markWet), 1.0)));
    }
    else if (vMaterialId == 3u) {
        float rib = sin(vUV.y * 42.0);
        vec3 nRib = normalize(vec3(0.0, rib * 0.30, 1.0));
        N = normalize(TBN * nRib);
        float grime = texture(uTexArray[0], vWorldPos.xz * 0.85).r;
        albedo    = vColor.rgb * (0.80 + 0.40 * grime);
        roughness = 0.62;
    }
    else if (vMaterialId == 4u) {
        vec4 albTex = sampleAntiTile(4, vWorldPos.xz * 0.55, vWorldPos);
        vec4 nrTex  = sampleAntiTile(5, vWorldPos.xz * 0.55, vWorldPos);
        albedo    = mix(vec3(0.46, 0.42, 0.35), albTex.rgb, 0.48);
        roughness = 0.88;
        N = normalize(TBN * normalize(vec3((nrTex.xy * 2.0 - 1.0) * 0.95, 1.0)));
    }
    else if (vMaterialId == 5u) {
        vec4 albTex = sampleAntiTile(4, vWorldPos.xz * 0.22, vWorldPos);
        vec4 nrTex  = sampleAntiTile(5, vWorldPos.xz * 0.22, vWorldPos);
        albedo    = albTex.rgb * vColor.rgb * 1.10;
        roughness = 0.86;
        ao        = nrTex.a;
        N = normalize(TBN * normalize(vec3((nrTex.xy * 2.0 - 1.0) * 0.70, 1.0)));
    }
    else if (vMaterialId == 6u || vMaterialId == 7u) {
        float uvScale = (vMaterialId == 6u) ? 0.11 : 0.28;
        vec2 stUv = vec2(vWorldPos.x + vWorldPos.z, vWorldPos.y) * uvScale;
        vec4 albTex = sampleAntiTile(2, stUv, vWorldPos);
        vec4 nrTex  = sampleAntiTile(3, stUv, vWorldPos);
        albedo    = albTex.rgb * vColor.rgb;
        roughness = (vMaterialId == 6u) ? nrTex.b : clamp(nrTex.b * 0.92, 0.52, 0.85);
        ao        = nrTex.a;
        N = normalize(TBN * normalize(vec3((nrTex.xy * 2.0 - 1.0) * ((vMaterialId == 6u) ? 0.90 : 0.42), 1.0)));
    }
    else if (vMaterialId == 8u) {
        albedo    = vColor.rgb;
        metallic  = 0.82;
        roughness = 0.34;
    }
    else if (vMaterialId == 9u) {
        albedo    = vColor.rgb;
        metallic  = 0.10;
        roughness = 0.24;
        emissive  = vColor.rgb * 0.10;
    }
    else if (vMaterialId == 10u) {
        vec4 tex = texture(uTexArray[2], vUV * 2.0);
        albedo    = vColor.rgb * (0.75 + 0.45 * tex.rgb);
        roughness = 0.88;
    }
    else if (vMaterialId == 11u) {
        vec4 tex = texture(uTexArray[4], vUV * 3.0 + vWorldPos.xz * 0.12);
        albedo    = vColor.rgb * (0.76 + 0.52 * tex.rgb);
        roughness = 0.75;
    }
    else if (vMaterialId == 12u) {
        vec4 tex = texture(uTexArray[2], vWorldPos.xz * 0.18 + vec2(0.0, vWorldPos.y * 0.18));
        albedo    = vColor.rgb * (0.85 + 0.25 * tex.rgb);
        roughness = 0.74;
    }
    else if (vMaterialId == 13u) {
        albedo    = vColor.rgb;
        roughness = 0.20;
        emissive  = vColor.rgb * 7.5;
    }
    else if (vMaterialId == 14u) {
        vec4 flake = texture(uTexArray[1], vUV * 28.0);
        float sparkle = 0.91 + 0.20 * flake.a;
        albedo       = vColor.rgb * sparkle;
        metallic     = 0.48;
        roughness    = 0.26;
        clearcoat    = 1.00;
        clearcoatRgh = 0.030;
        useCarProbe  = true;
    }
    else if (vMaterialId == 15u) {
        albedo      = vColor.rgb;
        metallic    = 0.08;
        roughness   = 0.54;
        useCarProbe = true;
    }
    else if (vMaterialId == 16u) {
        albedo      = vColor.rgb;
        metallic    = 0.94;
        roughness   = 0.18;
        useCarProbe = true;
    }
    else if (vMaterialId == 17u) {
        vec4 rub = texture(uTexArray[1], vUV * 8.0);
        albedo      = vColor.rgb * (0.88 + 0.24 * rub.a);
        metallic    = 0.0;
        roughness   = 0.79;
        useCarProbe = true;
    }
    else if (vMaterialId == 18u) {
        float grooves = 0.86 + 0.14 * sin(vUV.x * 48.0);
        albedo      = vColor.rgb * grooves;
        metallic    = 0.90;
        roughness   = 0.28;
        useCarProbe = true;
    }
    else if (vMaterialId == 19u) {
        albedo       = vColor.rgb;
        metallic     = 0.65;
        roughness    = 0.26;
        clearcoat    = 0.55;
        clearcoatRgh = 0.06;
        useCarProbe  = true;
    }
    else if (vMaterialId == 20u) {
        albedo    = vColor.rgb;
        metallic  = 0.04;
        roughness = 0.68;
    }
    else if (vMaterialId == 21u) {
        albedo      = texture(uTexArray[6], vUV).rgb;
        roughness   = 0.32;
        useCarProbe = true;
    }
    else if (vMaterialId == 22u) {
        albedo   = vec3(0.95, 0.96, 1.0);
        emissive = vec3(1.0, 0.96, 0.88) * (4.5 + 3.5 * uCarFwdHeadlight[carIdx].w);
    }
    else if (vMaterialId == 23u) {
        albedo   = vec3(0.55, 0.02, 0.02);
        emissive = vec3(1.0, 0.05, 0.025) * 3.8;
    }
    else if (vMaterialId == 24u) {
        float brk = clamp(uCarPosBrake[carIdx].w, 0.0, 1.0);
        albedo    = vec3(0.42, 0.02, 0.02);
        roughness = 0.15;
        emissive  = vec3(1.0, 0.055, 0.02) * mix(0.45, 13.5, brk);
        useCarProbe = true;
    }
    else if (vMaterialId == 25u) {
        float rev = clamp(uCarRightRev[carIdx].w, 0.0, 1.0);
        albedo    = vec3(0.78, 0.80, 0.84);
        roughness = 0.15;
        emissive  = vec3(0.96, 0.98, 1.0) * (rev * 10.5);
        useCarProbe = true;
    }
    else if (vMaterialId == 26u) {
        albedo       = vec3(0.03, 0.04, 0.05);
        metallic     = 0.0;
        roughness    = 0.032;
        clearcoat    = 1.0;
        clearcoatRgh = 0.024;
        useCarProbe  = true;
    }

    vec3 V = normalize(uCameraPosTime.xyz - vWorldPos);
    vec3 L = normalize(uSunDirIntensity.xyz);
    vec3 H = normalize(V + L);

    float NdotV = max(dot(N, V), 0.001);
    float NdotL = max(dot(N, L), 0.0);
    float NdotH = max(dot(N, H), 0.0);
    float HdotV = max(dot(H, V), 0.0);

    vec3 F0 = mix(vec3(0.04), albedo, metallic);
    vec3 F  = F_Schlick(HdotV, F0);
    float D = D_GGX(NdotH, roughness);
    float G = G_Smith(NdotV, NdotL, roughness);

    vec3 specular = (D * G * F) / max(4.0 * NdotV * NdotL, 0.001);
    vec3 kD       = (vec3(1.0) - F) * (1.0 - metallic);

    float Fc = 0.0;
    vec3 clearcoatDirect = vec3(0.0);
    if (clearcoat > 0.01) {
        float NcDotV = max(dot(Ngeom, V), 0.001);
        float NcDotL = max(dot(Ngeom, L), 0.0);
        float NcDotH = max(dot(Ngeom, H), 0.0);
        Fc = (0.04 + 0.96 * pow(1.0 - HdotV, 5.0)) * clearcoat;
        float Dc = D_GGX(NcDotH, clearcoatRgh);
        float Gc = G_Smith(NcDotV, NcDotL, clearcoatRgh);
        clearcoatDirect = vec3((Dc * Gc * Fc) / max(4.0 * NcDotV * NcDotL, 0.001)) * NcDotL;
    }

    float sunShadow = (NdotL > 0.001) ? sampleCascadedShadow(vWorldPos, Ngeom, vViewDepth) : 0.0;
    float contactAO = (!useCarProbe) ? evaluateUnderCarContactShadow(vWorldPos) : 1.0;
    if (useCarProbe) {
        vec3 relCar = vWorldPos - uCarPosBrake[carIdx].xyz;
        float hCar = dot(relCar, normalize(cross(uCarRightRev[carIdx].xyz, uCarFwdHeadlight[carIdx].xyz)));
        if (vMaterialId == 15u || vMaterialId == 17u) {
            ao *= mix(0.45, 1.0, smoothstep(-0.38, 0.05, hCar));
        }
    }

    vec3 sunRadiance = uSunColor.rgb * uSunDirIntensity.w;
    vec3 directLight = (((kD * albedo / PI + specular) * (1.0 - Fc) * NdotL) + clearcoatDirect) * sunRadiance * sunShadow;

    float hemi = N.y * 0.5 + 0.5;
    vec3 envDiffuse = mix(uGroundAmbient.rgb, uSkyAmbient.rgb, hemi) * albedo * (1.0 - metallic) * (1.0 - Fc);

    vec3 R = reflect(-V, N);
    vec3 F_ibl = F_SchlickRoughness(NdotV, F0, roughness);
    vec3 envSpecular = vec3(0.0);
    vec4 guideOut    = vec4(0.0);
    float fogFactor  = computeAtmosphericFogFactor(vWorldPos);
    float rtRangeFade= 1.0 - smoothstep(135.0, 220.0, vViewDepth);

    if (useCarProbe && !isReflPass) {
        float maxMip = max(uSkyAmbient.a - 1.0, 1.0);
        vec3 Rcorr   = parallaxCorrectProbeDir(R, vWorldPos);
        float Fc_ibl = (clearcoat > 0.01)
            ? ((0.04 + 0.96 * pow(1.0 - max(dot(Ngeom, V), 0.0), 5.0)) * clearcoat)
            : 0.0;

        bool carRtEligible = rtEnabled && rtRangeFade > 0.01 &&
                             (vMaterialId == 14u || vMaterialId == 16u || vMaterialId == 18u ||
                              vMaterialId == 19u || vMaterialId == 24u || vMaterialId == 26u);

        if (carRtEligible) {
            vec3 baseLumaWeight = F_ibl * (1.0 - Fc_ibl);
            float rtSpecScalar  = clamp(Fc_ibl + dot(baseLumaWeight, vec3(0.3333)) * 0.85, 0.04, 0.96) * rtRangeFade;
            float rtRough       = (clearcoat > 0.5) ? clearcoatRgh : roughness;
            vec3  rtNormal      = (clearcoat > 0.5) ? Ngeom : N;

            vec3 residualTint = max(vec3(0.0), baseLumaWeight * (1.0 - 0.85 * rtRangeFade));
            if (dot(residualTint, residualTint) > 1e-5) {
                vec3 baseEnv = textureLod(uCarEnvCube, Rcorr, max(roughness, 0.25) * maxMip).rgb;
                envSpecular += baseEnv * residualTint;
            }
            if (rtRangeFade < 0.999 && clearcoat > 0.01) {
                vec3 Rc = parallaxCorrectProbeDir(reflect(-V, Ngeom), vWorldPos);
                envSpecular += textureLod(uCarEnvCube, Rc, clearcoatRgh * maxMip).rgb * (Fc_ibl * (1.0 - rtRangeFade));
            }

            float finalRtWeight = clamp(rtSpecScalar * ao * contactAO * (1.0 - fogFactor), 0.005, 0.98);
            guideOut = vec4(rtNormal * finalRtWeight, clamp(rtRough, 0.02, 0.55));
        } else {
            vec3 baseEnv = textureLod(uCarEnvCube, Rcorr, roughness * maxMip).rgb;
            envSpecular = baseEnv * F_ibl * (1.0 - Fc_ibl);

            if (clearcoat > 0.01) {
                vec3 Rc = parallaxCorrectProbeDir(reflect(-V, Ngeom), vWorldPos);
                vec3 coatEnv = textureLod(uCarEnvCube, Rc, clearcoatRgh * maxMip).rgb;
                envSpecular += coatEnv * Fc_ibl;
            }
        }
    } else {
        vec3 skyRefl = mix(uGroundAmbient.rgb * 0.7,
                           evaluateProceduralSkyNoClouds(normalize(vec3(R.x, abs(R.y) + 0.03, R.z))),
                           smoothstep(-0.15, 0.25, R.y));
        vec3 baseMatteSpec = skyRefl * F_ibl * (1.0 - roughness * 0.78);

        if (wetness > 0.025 && !isReflPass && Ngeom.y > 0.92) {
            float waterFresnel = 0.025 + 0.975 * pow(1.0 - NdotV, 5.0);
            float poolStrength = clamp(wetness * clamp(waterFresnel * 1.55, 0.035, 0.95) * (1.0 - roughness * 0.92), 0.0, 0.95);

            if (rtEnabled && rtRangeFade > 0.01 && poolStrength > 0.012) {
                float rtWaterShare = poolStrength * rtRangeFade;
                envSpecular = baseMatteSpec * (1.0 - rtWaterShare);

                float finalRtWeight = clamp(rtWaterShare * ao * contactAO * (1.0 - fogFactor), 0.005, 0.96);
                guideOut = vec4(N * finalRtWeight, clamp(roughness, 0.02, 0.45));
            } else if (uSunColor.a > 0.5) {
                envSpecular = baseMatteSpec;
                vec4 reflClip = uPlanarReflViewProj * vec4(vWorldPos, 1.0);
                if (reflClip.w > 0.01) {
                    vec2 reflUv = (reflClip.xy / reflClip.w) * 0.5 + 0.5;
                    reflUv += (N.xz - Ngeom.xz) * 0.25 + N.xz * 0.012 * (1.0 - roughness);
                    float edgeMask = smoothstep(0.0, 0.06, reflUv.x) * (1.0 - smoothstep(0.94, 1.0, reflUv.x))
                                   * smoothstep(0.0, 0.06, reflUv.y) * (1.0 - smoothstep(0.94, 1.0, reflUv.y));
                    if (edgeMask > 0.001) {
                        vec3 planarCol = texture(uPlanarReflTex, clamp(reflUv, vec2(0.002), vec2(0.998))).rgb;
                        envSpecular = mix(baseMatteSpec, planarCol, poolStrength * edgeMask);
                    }
                }
            } else {
                envSpecular = baseMatteSpec;
            }
        } else {
            envSpecular = baseMatteSpec;
        }
    }

    vec3 localLights = evaluateHeadlights(vWorldPos, N, V, albedo, metallic, roughness);
    int numPl = min(uLightCounts.x, 16);
    for (int i = 0; i < numPl; ++i) {
        vec3 toL = uPointLightPosRad[i].xyz - vWorldPos;
        float dist = length(toL);
        float rad  = uPointLightPosRad[i].w;
        if (dist >= rad || dist < 0.05) continue;
        vec3 Lp = toL / dist;
        float att = pow(1.0 - dist / rad, 2.0) / (1.0 + 0.12 * dist * dist);
        float nl = max(dot(N, Lp), 0.0);
        if (nl <= 0.0) continue;
        vec3 lCol = uPointLightColInt[i].rgb * (uPointLightColInt[i].w * 14.0 * att);
        vec3 Hp = normalize(V + Lp);
        float specP = D_GGX(max(dot(N, Hp), 0.0), max(roughness, 0.08)) * 0.25;
        localLights += (albedo * (1.0 - metallic) / PI + F0 * specP) * lCol * nl;
    }

    vec3 color = directLight + (envDiffuse + envSpecular) * (ao * contactAO) + localLights + emissive;
    color = applyAtmosphericPerspective(color, vWorldPos);

    if (vMaterialId == 26u) {
        float glassFresnel = 0.06 + 0.94 * pow(1.0 - max(dot(Ngeom, V), 0.0), 5.0);
        outAlpha = clamp(0.54 + glassFresnel * 0.44, 0.54, 0.98);
        if (guideOut.w > 0.0) {
            float gw = length(guideOut.xyz);
            if (gw > 1e-4) {
                guideOut.xyz = (guideOut.xyz / gw) * clamp(gw * outAlpha, 0.005, 0.96);
            }
        }
    }

    outHdrColor = vec4(max(color, vec3(0.0)), outAlpha);
#ifndef REFL_SINGLE_ATTACHMENT
    outReflGuide = guideOut;
#endif
}
