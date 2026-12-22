layout(set=0,binding=0,std140) uniform Frame {
    mat4 vp[28],obj[37];
    vec4 eye[28],right[28],up[28],front[28];
    vec4 light,car,params,sun,screen,vehicle[4],plane,control,tread[4];
} u;
layout(push_constant) uniform Draw {int view,object;} pc;
layout(binding=1) uniform sampler2DArrayShadow shadowTex;
#ifdef FILTER_RT
layout(binding=2) uniform sampler2D reflected;
layout(binding=9) uniform sampler2D guide;
#elif !defined(QUERY_RT)
layout(binding=2) uniform samplerCube env;
layout(binding=9) uniform samplerCube blueProbe;
layout(binding=10) uniform samplerCube greenProbe;
layout(binding=11) uniform samplerCube yellowProbe;
layout(binding=12) uniform sampler2D mirror;
#endif
layout(binding=8,std430) readonly buffer Field {float depthMM[];};
float water(vec2 st){
    if(abs(st.x)>=5.3)return 0.;
    vec2 p=st*10.+vec2(54,0);
    ivec2 cell=ivec2(p);
    int i=cell.x+109*cell.y;vec2 f=fract(p);
    return mix(mix(depthMM[i],depthMM[i+1],f.x),mix(depthMM[i+109],depthMM[i+110],f.x),f.y);
}
layout(binding=3) uniform sampler2D grain;
layout(binding=4) uniform sampler2D scene;
layout(binding=5) uniform sampler2D depthTex;
layout(binding=6) uniform sampler2D glow;
#ifndef UPDATE_SUN
readonly
#endif
layout(binding=7,std430) buffer Flare {float visibility;float exposure;};
float sat(float x){return clamp(x,0.,1.);}
float sq(float x){return x*x;}
float p5(float x){return x*x*x*x*x;}
vec3 air(vec3 d){
    float facing=max(0.,dot(d,u.light.xyz));
    return mix(vec3(.62,.82,1.05),vec3(1.44,1.18,.87),pow(facing,3.));
}
float texNoise(vec2 p){return textureLod(grain,p/512.,0.).a;}
vec3 skyColor(vec3 d){
    float h=max(0.,d.y);
    vec3 sky=mix(air(d),vec3(.038,.197,.54),1.-exp(-h*6.2));
    float l=max(dot(d,u.light.xyz),0.);
    sky+=vec3(1.,.72,.38)*(.29*pow(l,6.)+1.35*pow(l,65.)+2.7*pow(l,970.));
    if(h>.007){
        vec2 p=d.xz/(h+.058)*vec2(1.45,1.9)+u.light.w*vec2(.004,.001);
        float density=.54*texNoise(p)+.28*texNoise(p*2.41)+.14*texNoise(p*6.66)+.07*texNoise(p*16.)+.035*texNoise(p*42.);
        float cloud=smoothstep(.56,.74,density)*smoothstep(.016,.14,h);
        sky=mix(sky,mix(vec3(2.2,2.,1.77),vec3(.73,.85,1.),smoothstep(.51,.91,density))+pow(l,9.)*1.6,cloud*.89);
    }
    sky+=vec3(29.,21.,13.)*smoothstep(.99992,.999966,l);
    return sky;
}
vec3 surfaceNormal(vec3 pos,vec3 n,float mm){
    float swell=texNoise(pos.xz*4.4+u.light.w*vec2(.65,-.31));
    vec2 ripples=vec2(swell-.5,texNoise(pos.zx*8.+swell+u.light.w*.31)-.5);
    float still=smoothstep(.12,2.1,mm);
    return normalize(n+vec3(ripples.x,0.,ripples.y)*mix(.103,.004,still));
}
