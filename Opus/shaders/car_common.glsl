// Car: body, wheels and cabin.
#include "car_surface.glsl"
#include "reflection.glsl"

layout(location = 0) in vec3 inWorld;
// centroid: at MSAA edges values are taken inside the triangle, otherwise the material number and the normal leave its bounds.
layout(location = 1) centroid in vec4 inNormal;
layout(location = 2) in vec2 inUv;
layout(location = 3) centroid in vec4 inColor;  // a is a CarMaterial
layout(location = 4) in vec3 inLocal;
layout(location = 0) out vec4 outColor;

void main() {
    CarPoint p;
    p.material = int(inColor.a * 255.0 + 0.5);
    p.world = inWorld;
    p.view = normalize(view.cameraPosition.xyz - inWorld);
    p.normal = normalize(gl_FrontFacing ? inNormal.xyz : -inNormal.xyz);
    p.look = carLook(p.material, inColor.rgb * inColor.rgb, inUv, inLocal, push.params.xyz, 1.0, p.sheen);
    p.occlusion = abs(inNormal.w) * screenAmbient();
    p.sky = frame.cars[carIndex()].center.w;
    p.shadow = sunShadow(inWorld, p.normal);
    p.alpha = max(sq(antialiasRoughness(p.look.roughness, p.normal)), 0.003);

    vec3 r = reflect(-p.view, p.normal), environment, mirror, sparkle = vec3(0.0);
    float open = mix(1.0, p.occlusion, 0.65);
#ifdef LITE
    environment = surroundings(r, p.look.roughness) * p.sky;
    mirror = surroundings(r, 0.06) * p.sky;
#else
    float far = length(view.cameraPosition.xyz - inWorld);
    if (p.look.flakes > 0.0 && far < 14.0) {
        // Metallic flakes: random tilts in cells of about a millimetre, fading with distance.
        vec3 cell = floor(inLocal * 900.0);
        vec3 random = fract(sin(vec3(dot(cell, vec3(12.99, 78.23, 45.16)), dot(cell, vec3(39.35, 11.14, 83.16)), dot(cell, vec3(73.16, 52.23, 9.15)))) * 43758.5453) - 0.5;
        float amount = smoothstep(14.0, 2.0, far);
        vec3 bent = normalize(p.normal + random * 0.42 * amount), l = frame.sunDirection.xyz;
        float glitter = pow(saturate(dot(bent, normalize(l + p.view))), 380.0) * step(0.32, random.x);
        sparkle = frame.sunColor.rgb * p.shadow * saturate(dot(p.normal, l)) * glitter * p.look.albedo * 5.0 * amount;
    }
    if (rayTraced()) {
        // Sharp for the lacquer and smooth metal, blurred for the rough layer below; the sky fills in where nothing was traced.
        vec4 sharp = p.look.coat > 0.0 || p.look.roughness < 0.25 ? tracedReflection(inWorld, p.normal, 1.5) : vec4(0.0);
        vec4 broad = tracedBlur(cubeLevel(p.look.roughness, 7.0));
        mirror = mix(skySpecular(r, 0.06) * p.sky, sharp.rgb, sharp.a);
        environment = p.look.roughness < 0.25 ? mirror : mix(skySpecular(r, p.look.roughness) * p.sky, broad.rgb, broad.a);
        open = mix(open, 1.0, sharp.a);  // the rays have already met whatever covers the panel
    } else {
        environment = probeReflection(inWorld, r, p.look.roughness);
        mirror = p.look.coat > 0.0 ? probeReflection(inWorld, r, 0.045) : vec3(0.0);
    }
#endif
    outColor = vec4(applyFog(shadeCar(p, environment, mirror, open, sparkle), inWorld), FRAGMENT_ALPHA);
}
