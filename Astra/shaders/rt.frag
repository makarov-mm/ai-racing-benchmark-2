#version 460
#extension GL_EXT_ray_query : require
#define QUERY_RT
#include "common.glsl"
layout(location=0) in vec3 pos;
layout(location=1) in vec3 normal;
layout(location=2) in vec3 color;
layout(location=3) flat in uint mat;
layout(location=4) in vec2 uv;
layout(location=0) out vec4 result;
layout(location=1) out vec4 surface;
layout(binding=10) uniform accelerationStructureEXT world;
layout(binding=11,std430) readonly buffer Mesh {uint vertices[];};
layout(binding=12,std430) readonly buffer Indices {uint indices[];};
layout(early_fragment_tests) in;
vec3 triple(uint i){return uintBitsToFloat(uvec3(vertices[i],vertices[i+1],vertices[i+2]));}
vec3 bounce(vec3 o,vec3 ray,float cap){
    rayQueryEXT query;
    rayQueryInitializeEXT(query,world,gl_RayFlagsOpaqueEXT,255,o,.003,ray,cap);
    while(rayQueryProceedEXT(query)){}
    if(rayQueryGetIntersectionTypeEXT(query,true)==gl_RayQueryCommittedIntersectionNoneEXT)return skyColor(ray);
    uint k=3u*(rayQueryGetIntersectionInstanceCustomIndexEXT(query,true)+rayQueryGetIntersectionPrimitiveIndexEXT(query,true));
    vec2 bc=rayQueryGetIntersectionBarycentricsEXT(query,true);
    vec3 n=vec3(0),base=vec3(0);
    vec3 weights=vec3(1.-bc.x-bc.y,bc);
    for(int a=0;a<3;a++){
        uint i=indices[k+a]*12u;
        n+=triple(i+3)*weights[a];base+=triple(i+6)*weights[a];
    }
    uint material=vertices[indices[k]*12u+9u];
    int id=max(0,(rayQueryGetIntersectionInstanceIdEXT(query,true)-1)/9);
    n=normalize(mat3(rayQueryGetIntersectionObjectToWorldEXT(query,true))*n);
    if(dot(n,ray)>0.)n=-n;
    float t=rayQueryGetIntersectionTEXT(query,true);
    vec3 hit=o+t*ray;
    vec3 shadow=(u.vp[2]*vec4(hit+.055*n,1.)).xyz;
    float direct=1.;
    if(max(abs(shadow.x),abs(shadow.y))<1.)direct=textureGrad(shadowTex,vec4(.5*shadow.xy+.5,1,shadow.z-.00015),vec2(0),vec2(0));
    float emit=material==23?4.:material==12?2.3:material==13?.34+u.vehicle[id].x*5.:material==14?u.vehicle[id].y*5.:0.;
    vec3 lit=pow(max(base,vec3(0)),vec3(2.2))*(vec3(.29,.38,.48)*(.77+.35*n.y)+emit+
        vec3(1.7,1.42,1.14)*sat(dot(n,u.light.xyz))*direct);
    if(material==11||material==10)lit+=vec3(.09,.13,.17)*(.29+p5(1.+dot(n,ray)));
    return mix(lit,air(ray),smoothstep(.72*cap,cap,t)*.68);
}
void main(){
    result=surface=vec4(0);
    bool pool=mat==2||mat==28;
    if(!pool&&mat!=10&&mat!=11)return;
    vec3 viewDelta=u.eye[0].xyz-pos;
    float dist=length(viewDelta);
    if(dist>82.)return;
    vec3 v=viewDelta/dist,n=normalize(normal);
    if(dot(n,v)<0.)n=-n;
    float mm=pool?water(uv):0.;
    if(pool&&mm<.16)return;
    if(pool)n=surfaceNormal(pos,n,mm);
    float bias=max(.004,.00025*dist);
    vec3 direction=reflect(-v,n);
    float cap=pool?mix(32.,134.,smoothstep(.25,1.9,mm)):mat==10?102.:128.;
    result=vec4(bounce(pos+n*bias+direction*.002,direction,cap),1.);
    surface=vec4(n,gl_FragCoord.w>0.?1./gl_FragCoord.w:0.);
}
