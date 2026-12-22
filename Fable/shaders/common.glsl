// Shared declarations for all scene shaders (included with GL_GOOGLE_include_directive).
// Lighting is computed in linear light; colours stored in vertices/textures as sRGB are
// converted on read. World space: +Y up, metres.

struct Light {
    vec4 posRadius;   // xyz position, w = range
    vec4 color;       // rgb radiant intensity
    vec4 dirCone;     // xyz spot direction, w = cos(outer angle); w <= -1.5 -> point light
};

layout(set = 0, binding = 0, std140) uniform FrameUBO {
    mat4 shadowVP[4];
    vec4 cascadeFar;
    vec4 cascadeTexel;  // world size of one shadow texel per cascade
    vec4 shadowInfo;    // x = 1/resolution, y = cascade count, z = shadow distance, w = enabled
    vec4 sunDir;        // xyz = direction towards the sun
    vec4 sunColor;      // rgb = irradiance on a surface facing the sun
    vec4 ambSky;        // rgb, w = sky radiance scale
    vec4 ambGround;
    vec4 fogColor;      // rgb, w = density
    vec4 fogParams;     // x = height falloff, y = base height, z = sun in-scatter, w = max opacity
    vec4 timeInfo;      // x = time, y = dt, z = frame index, w = track length
    vec4 carPos[4];     // per car: point on the ground under the car centre, w = speed
    vec4 carFwd[4];     // w = half length
    vec4 carUp[4];      // w = body floor height
    vec4 carRight[4];   // w = half width
    vec4 carLights[4];  // head, brake, reverse, tail
    vec4 carPaint[4];   // linear rgb, w = flake amount
    vec4 wetPlane;      // plane of the planar reflection
    vec4 wetCenter;     // xyz, w = radius (0 = no planar reflection this frame)
    vec4 screenInfo;    // main target: w, h, 1/w, 1/h
    vec4 lightCount;
    Light lights[8];
    vec4 misc;          // x = reflection cube max mip, y = planar reflection max mip, z = number of start lights that are lit, w = planar puddle reflection on
    vec4 terrainInfo;   // height map: x0, z0, 1/sizeX, 1/sizeZ
    vec4 sunScreen;     // xy = sun position in main-view uv, z = in front of the camera, w = aspect
    vec4 waterInfo;     // x = 1 / track length, y = lateral offset of the water texture, z = 1 / its lateral extent, w = number of cars
    vec4 rtInfo;        // x = 1 when ray-traced reflections are active, y = longest reflection ray (m), z = camera distance up to which rays are traced
    mat4 mainViewProj;
} F;

layout(set = 0, binding = 1, std140) uniform ViewUBO {
    mat4 viewProj;
    vec4 camPos;        // xyz, w = pass (0 main, 1 reflection cube, 2 planar reflection, 3 shadow)
    vec4 clipPlane;
    vec4 rayX;          // view ray = rayZ + ndc.x * rayX + ndc.y * rayY
    vec4 rayY;
    vec4 rayZ;
    vec4 viewInfo;      // x = near plane, y = 1 for reduced-quality passes
} V;

layout(set = 0, binding = 2) uniform sampler2DArrayShadow uShadow;
layout(set = 0, binding = 3) uniform samplerCube uEnv[4];   // one reflection probe per car
layout(set = 0, binding = 4) uniform sampler2DArray uAlbedo;
layout(set = 0, binding = 5) uniform sampler2DArray uNormalMap;
layout(set = 0, binding = 6) uniform sampler2D uNoise;
layout(set = 0, binding = 7) uniform sampler2D uPlanar;
layout(set = 0, binding = 8) uniform sampler2D uSceneDepth;
layout(set = 0, binding = 9) uniform sampler2D uHeightMap;
layout(set = 0, binding = 10) uniform sampler2D uWater;     // the shared water-depth field: u = arc length / track length, v = lateral position

const float PI = 3.14159265358979;

float saturate(float v) { return clamp(v, 0.0, 1.0); }
vec3 saturate(vec3 v) { return clamp(v, 0.0, 1.0); }
float sqr(float v) { return v * v; }
vec3 toLinear(vec3 c) { return pow(c, vec3(2.2)); }
float luminance(vec3 c) { return dot(c, vec3(0.2126, 0.7152, 0.0722)); }
float hash12(vec2 p) {
    vec3 p3 = fract(vec3(p.xyx) * 0.1031);
    p3 += dot(p3, p3.yzx + 33.33);
    return fract((p3.x + p3.y) * p3.z);
}
vec3 hash33(vec3 p) {
    p = fract(p * vec3(0.1031, 0.1030, 0.0973));
    p += dot(p, p.yxz + 33.33);
    return fract((p.xxy + p.yxx) * p.zyx);
}

// ------------------------------------------------------------------ sky
// Analytic late-afternoon sky. Returns radiance without the sun disc and without clouds.
vec3 skyRadiance(vec3 d) {
    vec3 sun = F.sunDir.xyz;
    float mu = dot(d, sun);
    float h = max(d.y, 0.0);
    float horizon = pow(1.0 - h, 3.2);
    vec3 zenith = vec3(0.115, 0.27, 0.66);
    vec3 horiz = vec3(0.60, 0.74, 0.92);
    vec3 col = mix(zenith, horiz, horizon);
    // warm forward scattering around the low sun
    float g = 0.78;
    float mie = (1.0 - g * g) / pow(1.0 + g * g - 2.0 * g * mu, 1.5);
    col += vec3(1.0, 0.70, 0.42) * mie * 0.055 * (0.3 + 0.7 * horizon);
    col = mix(col, col * vec3(1.22, 0.98, 0.78), horizon * smoothstep(-0.3, 1.0, mu) * 0.7);
    // below the horizon: haze fading into a dark ground / sea tone
    vec3 low = mix(horiz * vec3(0.72, 0.80, 0.90), vec3(0.06, 0.10, 0.14), smoothstep(0.0, -0.35, d.y));
    col = mix(col, low, smoothstep(0.01, -0.03, d.y));
    return col * F.ambSky.w;
}

// Sky as the sky pass draws it: gradient, two cloud layers, sun glow; 'disc' adds the sun disc itself.
float cloudDensity(vec2 uv, float t) {
    float d = textureLod(uNoise, uv * 0.045 + vec2(t * 0.0009, t * 0.0003), 0.0).r * 0.55;
    d += textureLod(uNoise, uv * 0.14 + vec2(t * 0.0016, -t * 0.0007), 0.0).g * 0.30;
    d += textureLod(uNoise, uv * 0.47 + vec2(-t * 0.003, t * 0.002) + 0.37, 0.0).r * 0.15;
    return d;
}
vec3 skyWithClouds(vec3 d, float disc) {
    vec3 sun = F.sunDir.xyz;
    vec3 col = skyRadiance(d);
    float mu = dot(d, sun);
    float t = F.timeInfo.x;
    if (d.y > 0.0) {
        vec2 uv = d.xz / (d.y + 0.09);
        float fade = smoothstep(0.015, 0.20, d.y);
        // cumulus layer
        float dens = cloudDensity(uv, t);
        float cov = smoothstep(0.53, 0.72, dens);
        float towardSun = cloudDensity(uv + sun.xz * 0.35, t);
        float lit = saturate(0.55 + (dens - towardSun) * 3.5);
        vec3 bright = vec3(1.0, 0.93, 0.82) * 2.9 * F.ambSky.w;
        vec3 shade = vec3(0.42, 0.50, 0.66) * 1.25 * F.ambSky.w;
        vec3 cloud = mix(shade, bright, lit * (0.55 + 0.45 * smoothstep(0.5, 0.75, dens)));
        cloud += vec3(1.0, 0.75, 0.5) * 2.2 * pow(saturate(mu), 12.0) * (1.0 - cov * 0.5) * F.ambSky.w;   // silver lining
        col = mix(col, cloud, cov * fade * 0.92);
        // thin high cirrus
        float cirrus = smoothstep(0.55, 0.9, textureLod(uNoise, uv * vec2(0.012, 0.045) + vec2(t * 0.0004, 0.3), 0.0).g) * 0.35;
        col = mix(col, vec3(0.95, 0.93, 0.9) * 1.6 * F.ambSky.w, cirrus * fade * (1.0 - cov));
    }
    float ang = acos(clamp(mu, -1.0, 1.0));
    float sunDisc = 1.0 - smoothstep(0.0105, 0.0135, ang);
    float limb = 1.0 - 0.45 * smoothstep(0.0, 0.0125, ang);
    float halo = exp(-ang * 26.0) * 0.9 + exp(-ang * 6.5) * 0.12;
    vec3 sunCol = F.sunColor.rgb * vec3(1.0, 0.92, 0.80);
    col += sunCol * sunDisc * limb * 34.0 * disc;
    col += sunCol * halo * 0.20;
    return col;
}

// Reflection probe of car 'ci' (constant indices only: no dynamic sampler indexing feature needed).
vec3 envLod(int ci, vec3 dir, float lod) {
    if (ci == 1) return textureLod(uEnv[1], dir, lod).rgb;
    if (ci == 2) return textureLod(uEnv[2], dir, lod).rgb;
    if (ci == 3) return textureLod(uEnv[3], dir, lod).rgb;
    return textureLod(uEnv[0], dir, lod).rgb;
}

// ------------------------------------------------------------------ water
// Depth of the water film in millimetres at road coordinates (s along the track, d to the right).
// Negative values are dry asphalt; -4 = bone dry, -0.4 .. 0 = damp edge. Same field as the tyres use.
float waterDepthMm(float s, float d) {
    vec2 uv = vec2(s * F.waterInfo.x, (d + F.waterInfo.y) * F.waterInfo.z);
    return textureLod(uWater, uv, 0.0).r * 16.0 - 4.0;
}

// ------------------------------------------------------------------ BRDF (GGX / Smith / Schlick)
float D_GGX(float NoH, float a) {
    float a2 = a * a;
    float d = NoH * NoH * (a2 - 1.0) + 1.0;
    return a2 / (PI * d * d + 1e-7);
}
float V_SmithGGX(float NoV, float NoL, float a) {
    float a2 = a * a;
    float gv = NoL * sqrt(NoV * NoV * (1.0 - a2) + a2);
    float gl = NoV * sqrt(NoL * NoL * (1.0 - a2) + a2);
    return 0.5 / (gv + gl + 1e-5);
}
vec3 F_Schlick(vec3 f0, float VoH) {
    float f = pow(1.0 - VoH, 5.0);
    return f0 + (1.0 - f0) * f;
}
// Specular + diffuse response to one light of irradiance 'E' (already cosine weighted outside? no: raw)
vec3 brdf(vec3 N, vec3 Vv, vec3 L, vec3 albedo, float rough, float metal, vec3 radiance) {
    float NoL = saturate(dot(N, L));
    if (NoL <= 0.0) return vec3(0.0);
    vec3 H = normalize(Vv + L);
    float NoV = max(dot(N, Vv), 1e-3), NoH = saturate(dot(N, H)), VoH = saturate(dot(Vv, H));
    float a = max(rough * rough, 0.0025);
    vec3 f0 = mix(vec3(0.04), albedo, metal);
    vec3 Fr = F_Schlick(f0, VoH);
    vec3 spec = Fr * (D_GGX(NoH, a) * V_SmithGGX(NoV, NoL, a));
    vec3 diff = (1.0 - Fr) * (1.0 - metal) * albedo / PI;   // energy conserving split
    return (diff + spec) * radiance * NoL;
}
// Split-sum approximation of the environment BRDF (own polynomial fit, roughness / N.V dependent).
vec3 envBRDF(vec3 f0, float rough, float NoV) {
    vec4 r = rough * vec4(-1.0, -0.0275, -0.572, 0.022) + vec4(1.0, 0.0425, 1.04, -0.04);
    float a004 = min(r.x * r.x, exp2(-9.28 * NoV)) * r.x + r.y;
    vec2 ab = vec2(-1.04, 1.04) * a004 + r.zw;
    return f0 * ab.x + ab.y;
}

// ------------------------------------------------------------------ shadows (4 cascades, PCF)
float shadowTap(vec3 uvw, float layer) { return texture(uShadow, vec4(uvw.xy, layer, uvw.z)); }
float sunShadow(vec3 wpos, vec3 N) {
    if (F.shadowInfo.w < 0.5) return 1.0;
    int count = int(F.shadowInfo.y);
    float texel = F.shadowInfo.x;
    for (int i = 0; i < count; ++i) {
        // normal offset grows with the texel footprint of the cascade
        vec3 p = wpos + N * (F.cascadeTexel[i] * 1.8 + 0.006);
        vec4 c = F.shadowVP[i] * vec4(p, 1.0);
        vec3 uvw = vec3(c.xy * 0.5 + 0.5, c.z);
        vec2 border = abs(c.xy);
        if (max(border.x, border.y) < 0.96 && uvw.z > 0.0 && uvw.z < 1.0) {
            float s;
            if (i < 2 && V.viewInfo.y < 0.5) {   // 3x3 tent filter (each tap is a hardware 2x2 comparison)
                s = 0.0;
                for (int y = -1; y <= 1; ++y)
                    for (int x = -1; x <= 1; ++x) {
                        float w = (x == 0 ? 2.0 : 1.0) * (y == 0 ? 2.0 : 1.0);
                        s += w * shadowTap(uvw + vec3(vec2(x, y) * texel, 0.0), float(i));
                    }
                s *= 1.0 / 16.0;
            } else {
                s = 0.25 * (shadowTap(uvw + vec3(vec2(-0.5, -0.5) * texel, 0.0), float(i)) + shadowTap(uvw + vec3(vec2(0.5, -0.5) * texel, 0.0), float(i)) +
                            shadowTap(uvw + vec3(vec2(-0.5, 0.5) * texel, 0.0), float(i)) + shadowTap(uvw + vec3(vec2(0.5, 0.5) * texel, 0.0), float(i)));
            }
            if (i == count - 1) s = mix(s, 1.0, smoothstep(0.80, 0.96, max(border.x, border.y)));   // fade out at the end
            return s;
        }
    }
    return 1.0;
}

// ------------------------------------------------------------------ contact shadows under the cars
// Analytic occlusion of the ground by each car body (a soft box). Returns the visibility factor.
float carContact(vec3 wpos) {
    float vis = 1.0;
    int n = int(F.waterInfo.w);
    for (int i = 0; i < n; ++i) {
        vec3 d = wpos - F.carPos[i].xyz;
        if (dot(d, d) > 36.0) continue;
        vec3 l = vec3(dot(d, F.carFwd[i].xyz), dot(d, F.carUp[i].xyz), dot(d, F.carRight[i].xyz));
        float below = F.carUp[i].w - l.y;          // distance from the car floor down to the surface
        if (below < -0.05 || below > 1.2) continue;
        float spread = 0.10 + below * 0.9;
        float sx = 1.0 - smoothstep(F.carFwd[i].w - spread * 0.6, F.carFwd[i].w + spread, abs(l.x));
        float sz = 1.0 - smoothstep(F.carRight[i].w - spread * 0.6, F.carRight[i].w + spread, abs(l.z));
        vis *= 1.0 - 0.82 * sx * sz * exp(-below * 1.4);
    }
    return vis;
}

// ------------------------------------------------------------------ local lights (gallery lamps, headlights)
vec3 localLights(vec3 wpos, vec3 N, vec3 Vv, vec3 albedo, float rough, float metal) {
    vec3 sum = vec3(0.0);
    int n = int(F.lightCount.x);
    for (int i = 0; i < n; ++i) {
        vec3 toL = F.lights[i].posRadius.xyz - wpos;
        float d2 = dot(toL, toL);
        float r = F.lights[i].posRadius.w;
        if (d2 > r * r) continue;
        float d = sqrt(d2);
        vec3 L = toL / d;
        float att = sqr(saturate(1.0 - sqr(d2 / (r * r)))) / (d2 + 0.6);
        float cone = F.lights[i].dirCone.w;
        if (cone > -1.5) {
            float c = dot(-L, F.lights[i].dirCone.xyz);
            att *= sqr(smoothstep(cone, mix(cone, 1.0, 0.55), c));
        }
        sum += brdf(N, Vv, L, albedo, rough, metal, F.lights[i].color.rgb * att);
    }
    return sum;
}

// ------------------------------------------------------------------ atmospheric perspective
vec3 applyFog(vec3 color, vec3 wpos) {
    vec3 toP = wpos - V.camPos.xyz;
    float dist = length(toP);
    vec3 dir = toP / max(dist, 1e-3);
    float k = F.fogParams.x;
    float dy = toP.y;
    float camH = V.camPos.y - F.fogParams.y;
    // analytic integral of an exponential height fog along the ray
    float t = k * dy;
    float integral = abs(t) > 1e-3 ? (1.0 - exp(-t)) / t : 1.0;
    float tau = F.fogColor.w * dist * exp(-k * max(camH, -40.0)) * integral;
    float fogAmount = min(1.0 - exp(-tau), F.fogParams.w);
    vec3 hazeDir = normalize(vec3(dir.x, max(dir.y, 0.0) * 0.4 + 0.03, dir.z));
    vec3 fogCol = mix(F.fogColor.rgb, skyRadiance(hazeDir), 0.65);
    fogCol += vec3(1.0, 0.72, 0.45) * F.fogParams.z * pow(saturate(dot(dir, F.sunDir.xyz)), 6.0);
    return mix(color, fogCol, fogAmount);
}

// Hemisphere ambient for world geometry (sky above, bounced light from the ground below).
vec3 ambientLight(vec3 N, float skyVis) {
    float up = N.y * 0.5 + 0.5;
    vec3 sky = mix(F.ambGround.rgb, F.ambSky.rgb, up);
    // a little warm fill from the sun side so shadowed faces are not flat
    sky += F.sunColor.rgb * 0.012 * saturate(dot(N, normalize(vec3(F.sunDir.x, 0.25, F.sunDir.z))) * 0.5 + 0.5);
    // Where little of the sky is visible (under the gallery roof, below dense crowns) the light that
    // the sunlit surroundings bounce in takes over, so covered places stay readable instead of black.
    vec3 bounce = F.ambGround.rgb * (0.95 * (1.0 - skyVis));
    return sky * skyVis + bounce;
}

#ifdef HR_FRAGMENT
// Perturbed normal from a tangent-space normal using screen-space derivatives of position and uv.
vec3 perturbNormal(vec3 N, vec3 wpos, vec2 uv, vec2 nxy, float strength) {
    vec3 dp1 = dFdx(wpos), dp2 = dFdy(wpos);
    vec2 duv1 = dFdx(uv), duv2 = dFdy(uv);
    vec3 dp2perp = cross(dp2, N), dp1perp = cross(N, dp1);
    vec3 T = dp2perp * duv1.x + dp1perp * duv2.x;
    vec3 B = dp2perp * duv1.y + dp1perp * duv2.y;
    float invmax = inversesqrt(max(dot(T, T), dot(B, B)) + 1e-20);
    vec2 n = nxy * strength;
    return normalize(T * (n.x * invmax) + B * (n.y * invmax) + N * sqrt(max(1.0 - dot(n, n), 0.05)));
}
#endif
