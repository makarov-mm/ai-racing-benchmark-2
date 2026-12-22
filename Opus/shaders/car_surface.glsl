// Materials of the cars: layered lacquer, plastic, rubber, metal and lamps.
#ifndef CAR_SURFACE_GLSL
#define CAR_SURFACE_GLSL

#include "lighting.glsl"

const int PAINT = 0, GLOSS_BLACK = 1, PLASTIC = 2, RUBBER = 3, ALLOY = 4, DISC = 5, CALIPER = 6, METAL = 7, CABIN = 8, TRIM = 9, LENS = 10, TAIL = 11, REVERSE_LAMP = 12,
          RUNNING = 13, REFLECTOR = 14, PLATE = 15, CARBON = 16, SCREEN = 17, GLASS = 18, TREAD = 19;

struct Look {
    vec3 albedo;
    float roughness;
    float metallic;
    float coat;       // clearcoat strength
    float flakes;
    vec3 emissive;
};

vec3 carbonWeave(vec2 uv, out float sheen) {
    // Twill weave with a 3.5 mm yarn; averaged at a distance to avoid shimmer.
    vec2 q = uv * 285.0;
    ivec2 c = ivec2(floor(q));
    bool warp = ((c.x + c.y) & 3) < 2;
    vec2 f = fract(q) - 0.5;
    sheen = warp ? cos(f.x * PI) : 0.55 * cos(f.y * PI);
#ifndef LITE
    sheen = mix(sheen, 0.45, smoothstep(0.35, 0.9, max(length(dFdx(q)), length(dFdy(q)))));
#endif
    return vec3(0.012 + 0.020 * sheen);
}

// lamps holds the brightness of the brake, reverse and head lamps.
Look describe(int material, vec3 tint, vec3 lamps) {
    switch (material) {
        case PAINT: return Look(tint, 0.42, 0.62, 1.0, 1.0, vec3(0.0));
        case GLOSS_BLACK: return Look(vec3(0.008), 0.30, 0.0, 1.0, 0.0, vec3(0.0));
        case PLASTIC: return Look(vec3(0.022) * tint, 0.62, 0.0, 0.0, 0.0, vec3(0.0));
        case RUBBER: return Look(vec3(0.020), 0.80, 0.0, 0.0, 0.0, vec3(0.0));
        case TREAD: return Look(vec3(0.024), 0.88, 0.0, 0.0, 0.0, vec3(0.0));
        case ALLOY: return Look(vec3(0.42, 0.43, 0.45) * tint, 0.27, 1.0, 0.5, 0.0, vec3(0.0));
        case DISC: return Look(vec3(0.50, 0.49, 0.48), 0.32, 1.0, 0.0, 0.0, vec3(0.0));
        case CALIPER: return Look(tint, 0.35, 0.0, 0.7, 0.0, vec3(0.0));
        case METAL: return Look(vec3(0.72, 0.73, 0.75) * tint, 0.20, 1.0, 0.0, 0.0, vec3(0.0));
        case CABIN: return Look(vec3(0.030, 0.029, 0.031) * tint, 0.85, 0.0, 0.0, 0.0, vec3(0.0));
        case TRIM: return Look(tint, 0.70, 0.0, 0.0, 0.0, vec3(0.0));
        case LENS: return Look(vec3(0.02), 0.05, 0.0, 1.0, 0.0, vec3(0.0));
        case TAIL: return Look(vec3(0.20, 0.004, 0.006), 0.18, 0.0, 1.0, 0.0, vec3(1.0, 0.018, 0.012) * mix(0.55, 9.0, lamps.x));
        case REVERSE_LAMP: return Look(vec3(0.55), 0.15, 0.0, 1.0, 0.0, vec3(1.0, 0.96, 0.90) * 7.0 * lamps.y);
        case RUNNING: return Look(vec3(0.6), 0.2, 0.0, 1.0, 0.0, vec3(0.95, 0.98, 1.0) * 6.0);
        case REFLECTOR: return Look(vec3(0.85), 0.12, 1.0, 0.0, 0.0, vec3(1.0, 0.95, 0.86) * mix(0.6, 14.0, lamps.z));
        case SCREEN: return Look(vec3(0.01), 0.25, 0.0, 0.0, 0.0, tint * 0.9);
        default: return Look(tint, 0.5, 0.0, 0.0, 0.0, vec3(0.0));
    }
}

// Road dust gathers low on the body and behind the wheels.
float roadDust(int material, vec3 local) {
    if (material != PAINT && material != GLOSS_BLACK && material != PLASTIC) return 0.0;
    vec4 grime = PICK(noiseMap, local.zy * vec2(0.9, 1.6) + local.x, 0.6);
    return smoothstep(-0.02, -0.34, local.y + (grime.r - 0.5) * 0.25) * 0.30;
}

// uv is used by the plates and the carbon weave, atlasTile is the size of the sign atlas in metres.
Look carLook(int material, vec3 tint, vec2 uv, vec3 local, vec3 lamps, float atlasTile, out float sheen) {
    Look look = describe(material, tint, lamps);
    sheen = 0.0;
    if (material == PLATE) look = Look(PICK(signMap, uv, atlasTile).rgb, 0.45, 0.0, 0.3, 0.0, vec3(0.0));
    if (material == CARBON) look = Look(carbonWeave(uv, sheen), 0.35, 0.0, 1.0, 0.0, vec3(0.0));
    float dust = roadDust(material, local);
    look.albedo = mix(look.albedo, vec3(0.20, 0.17, 0.13), dust * 0.55);
    look.coat *= 1.0 - dust;
    look.roughness = mix(look.roughness, 0.8, dust);
    return look;
}

// Windows of a car seen in a reflection: the cabin stays dark and the pane mirrors the sky. Lamp covers are much clearer than windows and do not count.
const float WINDOW_OPACITY = 0.36;
vec3 windowRadiance(vec3 n, vec3 v, float sky) {
    float nv = clamp(dot(n, v), 0.02, 1.0), f = 0.045 + 0.955 * pow(1.0 - nv, 5.0);
    return (vec3(0.010, 0.011, 0.012) * skyIrradiance(vec3(0.0, 1.0, 0.0)) + surroundings(reflect(-v, n), 0.0) * f) * sky;
}

struct CarPoint {
    int material;
    Look look;
    float sheen;      // carbon weave
    vec3 world, normal, view;
    float occlusion;
    float sky;        // visible sky fraction at the car
    float shadow;
    float alpha;      // squared roughness of the base after antialiasing
};

// environment is the blurred reflection for the base coat, mirror the sharp one for the lacquer; open tells how much of the mirror image reaches the panel.
vec3 shadeCar(CarPoint p, vec3 environment, vec3 mirror, float open, vec3 sparkle) {
    Look look = p.look;
    vec3 l = frame.sunDirection.xyz, h = normalize(l + p.view);
    float nv = clamp(dot(p.normal, p.view), 1e-3, 1.0), nl = saturate(dot(p.normal, l)), nh = saturate(dot(p.normal, h)), vh = saturate(dot(p.view, h));
    vec3 f0 = mix(vec3(0.04), look.albedo, look.metallic);
    vec3 diffuse = look.albedo * (1.0 - look.metallic * 0.75) * (p.material == PAINT ? 0.85 : 1.0);
    if (look.metallic > 0.9) diffuse = vec3(0.0);
    vec3 f = fresnelSchlick(f0, vh);
    vec3 base = sparkle + frame.sunColor.rgb * p.shadow * nl * (diffuse / PI * (1.0 - f) + f * min(distributionGGX(nh, p.alpha) * visibilitySmith(max(nl, 1e-3), nv, p.alpha), 60.0));

    vec2 brdf = textureLod(brdfMap, vec2(nv, look.roughness), 0.0).rg;
    vec3 specularAlbedo = f0 * brdf.x + brdf.y;
    vec3 ambientLight = skyIrradiance(p.normal) * p.sky + vec3(0.075, 0.066, 0.054) * (1.0 - p.sky);
    // The lit road brightens the sills and lower faces.
    ambientLight += frame.sunColor.rgb * 0.020 * saturate(0.4 - p.normal.y) * p.sky;
    float specularOcclusion = saturate(pow(nv + p.occlusion, exp2(-16.0 * look.roughness - 1.0)) - 1.0 + p.occlusion);
    base += ambientLight * diffuse * p.occlusion * (1.0 - specularAlbedo) + environment * specularAlbedo * specularOcclusion;

    vec3 color = base;
    if (look.coat > 0.0) {
        // Clearcoat: its own narrow highlight and sharp reflection over the base, the energy of the base is reduced.
        float coatF = fresnelSchlick(0.04, nv) * look.coat;
        float coatSun = fresnelSchlick(0.04, vh) * look.coat * min(distributionGGX(nh, 0.0032) * visibilitySmith(max(nl, 1e-3), nv, 0.0032), 900.0);
        color = base * (1.0 - coatF) + mirror * coatF * open + frame.sunColor.rgb * p.shadow * nl * coatSun;
    }
    if (p.material == CARBON) color += frame.sunColor.rgb * p.shadow * p.sheen * 0.01;
    color += localLights(p.world, p.normal, p.view, diffuse, f0, look.roughness);
    return color + look.emissive * mix(0.4, 1.0, saturate(nv * 1.4));
}

#endif
