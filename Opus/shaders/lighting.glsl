// Lighting for fragment shaders: cascaded sun, sky, local lights, haze.
#ifndef LIGHTING_GLSL
#define LIGHTING_GLSL

#include "scene.glsl"

// Vertex shaders define VERTEX_STAGE: everything that needs derivatives or the pixel position is left out for them.
// In reflection passes alpha holds the distance to the capture point: it corrects the parallax of reflections on the body.
#ifdef LITE
#define FRAGMENT_ALPHA length(inWorld - view.cameraPosition.xyz)
#else
#define FRAGMENT_ALPHA 1.0
#endif

// ---------------------------------------------------------------- microfacets

float distributionGGX(float nh, float a) {
    float a2 = a * a;
    float d = nh * nh * (a2 - 1.0) + 1.0;
    return a2 / (PI * d * d);
}
// Height-correlated Smith visibility, already divided by 4*nl*nv.
float visibilitySmith(float nl, float nv, float a) {
    float a2 = a * a;
    float gv = nl * sqrt(nv * nv * (1.0 - a2) + a2);
    float gl = nv * sqrt(nl * nl * (1.0 - a2) + a2);
    return 0.5 / max(gv + gl, 1e-5);
}
vec3 fresnelSchlick(vec3 f0, float f90, float cosine) { return f0 + (f90 - f0) * pow(1.0 - saturate(cosine), 5.0); }
vec3 fresnelSchlick(vec3 f0, float cosine) { return fresnelSchlick(f0, 1.0, cosine); }
float fresnelSchlick(float f0, float cosine) { return f0 + (1.0 - f0) * pow(1.0 - saturate(cosine), 5.0); }

// ---------------------------------------------------------------- shadows

#ifdef LITE

// Reflection passes look in all directions: the first cascade that contains the point is used, whatever its distance.
float sunShadow(vec3 position, vec3 normal) {
    float slope = sqrt(1.0 - sq(saturate(dot(normal, frame.sunDirection.xyz))));
    for (int i = 0; i < CASCADES; ++i) {
        vec4 clip = frame.cascades[i] * vec4(position + normal * frame.cascadeInfo[i].z * (0.4 + slope * 1.6), 1.0);
        if (max(abs(clip.x), abs(clip.y)) < 0.98) return texture(shadowMaps, vec4(clip.xy * 0.5 + 0.5, float(i), clip.z));
    }
    return 1.0;
}

#else

float sampleCascade(int index, vec3 position, float softness) {
    vec4 clip = frame.cascades[index] * vec4(position, 1.0);
    vec2 uv = clip.xy * 0.5 + 0.5;
    if (any(lessThan(uv, vec2(0.0))) || any(greaterThan(uv, vec2(1.0)))) return 1.0;
    float texel = 1.0 / float(textureSize(shadowMaps, 0).x);
    // 5x5 tent assembled from nine hardware comparisons with bilinear filtering.
    vec2 position2 = uv / texel - 0.5;
    vec2 base = floor(position2);
    vec2 f = position2 - base;
    base = (base + 0.5) * texel;
    vec2 w0 = 4.0 - 3.0 * f, w1 = vec2(7.0), w2 = 1.0 + 3.0 * f;
    vec2 u0 = (3.0 - 2.0 * f) / w0 - 2.0, u1 = (3.0 + f) / w1, u2 = f / w2 + 2.0;
    vec2 w[3] = vec2[3](w0, w1, w2);
    vec2 u[3] = vec2[3](u0 * softness, u1 * softness, u2 * softness);
    float sum = 0.0;
    for (int y = 0; y < 3; ++y)
        for (int x = 0; x < 3; ++x) sum += w[x].x * w[y].y * texture(shadowMaps, vec4(base + vec2(u[x].x, u[y].y) * texel, float(index), clip.z));
    return sum / 144.0;
}

float sunShadow(vec3 position, vec3 normal) {
    float distanceToCamera = dot(position - view.cameraPosition.xyz, view.cameraForward.xyz);
    float slope = sqrt(1.0 - sq(saturate(dot(normal, frame.sunDirection.xyz))));
    for (int i = 0; i < CASCADES; ++i) {
        vec4 info = frame.cascadeInfo[i];
        if (distanceToCamera > info.x) continue;
        vec3 shifted = position + normal * info.z * (0.4 + slope * 1.6);
        float shadow = sampleCascade(i, shifted, 1.0);
        // Smooth transition between cascades over the last 12 % of their range.
        float blend = smoothstep(info.x * 0.88, info.x, distanceToCamera);
        if (blend > 0.0) {
            float next = 1.0;
            if (i + 1 < CASCADES) next = sampleCascade(i + 1, position + normal * frame.cascadeInfo[i + 1].z * (0.4 + slope * 1.6), 1.0);
            shadow = mix(shadow, next, blend);
        }
        return shadow;
    }
    return 1.0;
}

#endif

// ---------------------------------------------------------------- sky and surroundings

vec3 skyIrradiance(vec3 n) {
    // Second-order spherical harmonics, already convolved with the cosine.
    return max(skyHarmonics[0].rgb + skyHarmonics[1].rgb * n.y + skyHarmonics[2].rgb * n.z + skyHarmonics[3].rgb * n.x + skyHarmonics[4].rgb * (n.x * n.y) +
                   skyHarmonics[5].rgb * (n.y * n.z) + skyHarmonics[6].rgb * (3.0 * n.z * n.z - 1.0) + skyHarmonics[7].rgb * (n.x * n.z) +
                   skyHarmonics[8].rgb * (n.x * n.x - n.y * n.y),
               vec3(0.0));
}

float cubeLevel(float roughness, float levels) { return sqrt(saturate(roughness)) * (levels - 1.0); }

vec3 skySpecular(vec3 r, float roughness) {
    r.y = max(r.y, 0.0) + 0.02 * exp2(-40.0 * max(r.y, 0.0));  // below the horizon the haze is reflected, not the lower hemisphere
    return textureLod(skyMap, r, cubeLevel(roughness, float(textureQueryLevels(skyMap)))).rgb;
}

// Light that comes up from the sunlit ground.
vec3 groundRadiance() { return (frame.sunColor.rgb * saturate(frame.sunDirection.y) * 0.45 / PI + skyIrradiance(vec3(0.0, 1.0, 0.0))) * vec3(0.19, 0.165, 0.125); }

// Reflection inside a reflection: the ground below, a dark band of trees and slopes along the horizon, the sky above.
vec3 surroundings(vec3 r, float roughness) { return mix(groundRadiance(), skySpecular(r, roughness), smoothstep(-0.02, 0.32, r.y)); }

// What a mirror sees above the scene: the glow around the sun but not its disc, whose highlight every material computes itself.
vec3 skyWithoutSun(vec3 dir, float level) {
    vec3 d = vec3(dir.x, max(dir.y, 0.0005), dir.z);
    float clear = sqrt(textureLod(skyMap, d, 0.0).a);  // the square root as in sky.frag; only level zero holds the transmittance of the clouds
    return textureLod(skyMap, d, level).rgb + frame.sunColor.rgb * exp(-acos(clamp(dot(dir, frame.sunDirection.xyz), -1.0, 1.0)) * 18.0) * 0.5 * clear;
}

// ---------------------------------------------------------------- haze

vec3 hazeBetween(vec3 color, vec3 eye, vec3 position) {
    vec3 ray = position - eye;
    float distance3 = length(ray);
    vec3 dir = ray / max(distance3, 1e-3);
    // Density falls exponentially with height: thicker by the sea, clearer at the summits.
    const float falloff = 1.0 / 320.0;
    float start = exp(-max(eye.y, 0.0) * falloff);
    float k = dir.y * falloff * distance3;
    float path = distance3 * start * (abs(k) > 1e-4 ? (1.0 - exp(-k)) / k : 1.0);
    vec3 extinction = frame.fogColor.w * vec3(0.72, 1.0, 1.55);  // blue scatters more
    vec3 transmittance = exp(-extinction * path);
    vec3 horizon = normalize(vec3(dir.x, max(dir.y, 0.0) + 0.035, dir.z));
    vec3 scattered = textureLod(skyMap, horizon, 4.0).rgb * frame.fogColor.rgb;
    float glow = pow(saturate(dot(dir, frame.sunDirection.xyz)), 12.0);
    scattered += frame.sunColor.rgb * glow * 0.035;
    return color * transmittance + scattered * (1.0 - transmittance);
}
vec3 applyFog(vec3 color, vec3 position) { return hazeBetween(color, view.cameraPosition.xyz, position); }

// ---------------------------------------------------------------- local lights

vec3 localLights(vec3 position, vec3 normal, vec3 v, vec3 diffuse, vec3 f0, float roughness) {
    vec3 sum = vec3(0.0);
    int count = int(frame.roadInfo.w);
    float a = max(roughness * roughness, 0.004);
    float nv = clamp(dot(normal, v), 1e-3, 1.0);
    for (int i = 0; i < count; ++i) {
        Light light = frame.lights[i];
        vec3 toLight = light.position.xyz - position;
        float d2 = dot(toLight, toLight);
        float radius = light.position.w;
        if (d2 > radius * radius) continue;
        vec3 l = toLight * inversesqrt(d2);
        float window = sq(saturate(1.0 - sq(d2 / (radius * radius))));
        float cone = light.direction.w < -1.5 ? 1.0 : smoothstep(light.direction.w, light.color.w, dot(-l, light.direction.xyz));
        float nl = saturate(dot(normal, l));
        if (nl * cone <= 0.0) continue;
        vec3 h = normalize(l + v);
        vec3 f = fresnelSchlick(f0, dot(v, h));
        vec3 specular = f * distributionGGX(saturate(dot(normal, h)), a) * visibilitySmith(nl, nv, a);
        // The headlamp lens spreads light into the distance: the spot at the bumper is not brighter than the road five metres ahead.
        float nearField = radius > 40.0 ? 16.0 : 0.05;
        sum += light.color.rgb * (window * cone * nl / (d2 + nearField)) * (diffuse / PI * (1.0 - f) + min(specular, vec3(24.0)));
    }
    return sum;
}

// ---------------------------------------------------------------- final lighting of an opaque surface

struct Surface {
    vec3 albedo;
    float roughness;
    vec3 normal;
    float metallic;
    vec3 geometricNormal;
    float ambient;     // material and vertex occlusion
    float sky;         // visible sky fraction (almost zero in the gallery)
    vec3 emissive;
    float wrap;        // softness of the lighting for grass and needles
    vec3 transmission; // light through a thin surface
    float gloss;       // specular attenuation: foliage, soil and rock hide themselves at grazing angles
};

Surface makeSurface(vec3 albedo, float roughness, vec3 normal) {
    return Surface(albedo, roughness, normal, 0.0, normal, 1.0, 1.0, vec3(0.0), 0.0, vec3(0.0), 1.0);
}

float screenAmbient() {
#if defined(LITE) || defined(VERTEX_STAGE)
    return 1.0;
#else
    return mix(1.0, textureLod(ambientMap, gl_FragCoord.xy * view.viewport.zw, 0.0).r, frame.effects.x);
#endif
}

vec3 shadeSurface(Surface s, vec3 position, vec3 v, float bakedSun) {
    float nv = clamp(dot(s.normal, v), 1e-3, 1.0);
    vec3 f0 = mix(vec3(0.04), s.albedo, s.metallic) * s.gloss;
    vec3 diffuse = s.albedo * (1.0 - s.metallic);
    float a = max(s.roughness * s.roughness, 0.002);

    vec3 l = frame.sunDirection.xyz;
    float rawNl = dot(s.normal, l);
    float nl = saturate(rawNl);
    vec3 color = vec3(0.0);
    float shadow = 0.0;
    if (rawNl > -s.wrap || any(greaterThan(s.transmission, vec3(0.0)))) shadow = sunShadow(position, s.geometricNormal) * bakedSun;
    if (shadow > 0.0) {
        vec3 h = normalize(l + v);
        vec3 f = fresnelSchlick(f0, s.gloss, dot(v, h));
        float diffuseTerm = s.wrap > 0.0 ? saturate((rawNl + s.wrap) / sq(1.0 + s.wrap)) : nl;
        vec3 specular = f * distributionGGX(saturate(dot(s.normal, h)), a) * visibilitySmith(max(nl, 1e-4), nv, a) * nl;
        color += frame.sunColor.rgb * shadow * (diffuse / PI * (1.0 - f) * diffuseTerm + min(specular, vec3(40.0)));
        // Translucency of foliage against the sun.
        color += frame.sunColor.rgb * shadow * s.transmission * (0.25 + 0.75 * pow(saturate(dot(-l, v)), 4.0)) * saturate(0.35 - rawNl * 0.65) / PI;
    }

    float occlusion = s.ambient * screenAmbient();
    vec3 ambientLight = skyIrradiance(s.normal) * s.sky;
    // Light reflected from sunlit ground tints the lower faces.
    ambientLight += frame.sunColor.rgb * vec3(0.30, 0.25, 0.18) * 0.10 * saturate(0.5 - 0.5 * s.normal.y) * s.sky;
    ambientLight += vec3(0.075, 0.066, 0.054) * (1.0 - s.sky);  // multiply reflected light of enclosed places
    vec2 brdf = textureLod(brdfMap, vec2(nv, s.roughness), 0.0).rg;
    vec3 specularAlbedo = f0 * brdf.x + s.gloss * brdf.y;
    vec3 r = reflect(-v, s.normal);
    float specularOcclusion = saturate(pow(nv + occlusion, exp2(-16.0 * s.roughness - 1.0)) - 1.0 + occlusion);
    color += ambientLight * diffuse * occlusion * (1.0 - specularAlbedo);
    // Downward reflections see the lit ground, not more sky: steel in the shade is grey, not blue.
    vec3 environment = mix(groundRadiance(), skySpecular(r, s.roughness), smoothstep(-0.25, 0.12, r.y)) * s.sky * saturate(1.0 + dot(r, s.geometricNormal));
    color += environment * specularAlbedo * specularOcclusion;
    color += localLights(position, s.normal, v, diffuse, f0, s.roughness) * mix(1.0, occlusion, 0.5);
    return color + s.emissive;
}

#ifndef VERTEX_STAGE

// Tangent frame from derivatives: meshes need no stored tangents.
mat3 tangentFrame(vec3 n, vec3 position, vec2 uv) {
    vec3 dp1 = dFdx(position), dp2 = dFdy(position);
    vec2 duv1 = dFdx(uv), duv2 = dFdy(uv);
    vec3 dp2perp = cross(dp2, n), dp1perp = cross(n, dp1);
    vec3 t = dp2perp * duv1.x + dp1perp * duv2.x;
    vec3 b = dp2perp * duv1.y + dp1perp * duv2.y;
    float scale = inversesqrt(max(max(dot(t, t), dot(b, b)), 1e-20));
    return mat3(t * scale, b * scale, n);
}

vec3 decodeNormal(vec4 texel, float strength) {
    vec2 xy = (texel.xy * 2.0 - 1.0) * strength;
    return vec3(xy, sqrt(max(1.0 - dot(xy, xy), 0.05)));
}

// A normal averaged in mip levels is shorter than one: its spread turns into roughness and highlights do not flicker.
float antialiasRoughness(float roughness, vec3 normal) {
    vec3 dx = dFdx(normal), dy = dFdy(normal);
    float variance = min(0.5 * (dot(dx, dx) + dot(dy, dy)), 0.18);
    return saturate(sqrt(roughness * roughness + variance));
}

#endif

#endif
