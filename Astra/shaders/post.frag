#version 460
#include "common.glsl"
layout(location=0) in vec2 uv;
layout(location=0) out vec4 result;
vec3 tone(vec3 x){
    x*=exposure;
    return clamp((x*(2.15*x+.069))/(x*(2.02*x+.67)+.152),0.,1.);
}
vec3 sampleAt(vec2 off){return texture(scene,uv+off*u.screen.xy).rgb;}
float lum(vec3 c){return dot(c,vec3(.299,.587,.114));}
vec3 aa(){
    vec3 c=sampleAt(vec2(0));
    float a=lum(sampleAt(vec2(-1,-1))),b=lum(sampleAt(vec2(1,-1)));
    float d=lum(sampleAt(vec2(-1,1))),e=lum(sampleAt(vec2(1,1)));
    float lo=min(lum(c),min(min(a,b),min(d,e))),hi=max(lum(c),max(max(a,b),max(d,e)));
    if(hi-lo<max(.04,hi*.16))return c;
    vec2 v=vec2(d+e-a-b,a+d-b-e);
    v=clamp(v/(min(abs(v.x),abs(v.y))+.035*(a+b+d+e)+.007),-6.,6.);
    vec3 first=(sampleAt(v/6.)+sampleAt(-v/6.))*.5;
    vec3 second=first*.5+.25*(sampleAt(v*.5)+sampleAt(-v*.5));
    return mix(c,lum(second)<lo||lum(second)>hi?first:second,.82);
}
// Opposed depth taps cancel the slope of an unoccluded plane. Reject large
// discontinuities so foreground silhouettes do not halo against the sky.
float forwardDepth(vec2 p){
    float z=textureLod(depthTex,p,0.).x;
    return .08/(1.-z*(1.-.08/4500.));
}
float ambientContact(){
    float depth=forwardDepth(uv);
    if(depth>52.)return 1.;
    float radius=clamp(.142/depth,.004,.046);
    vec2 delta=vec2(radius/u.screen.z,radius);
    float cavity=0.;
    for(int i=0;i<6;i++){
        float angle=float(i)*2.39996;
        vec2 shift=vec2(cos(angle),sin(angle))*delta*(.18+.16*i);
        float a=depth-forwardDepth(uv+shift);
        float b=depth-forwardDepth(uv-shift);
        float bound=.18+.115*i;
        float split=max(abs(a),abs(b));
        cavity+=smoothstep(.012,.29,(a+b)/bound)*(1.-smoothstep(.53,1.3,split/bound));
    }
    return 1.-.068*cavity*(1.-smoothstep(27.,52.,depth));
}
void main(){
    vec3 c=aa()*ambientContact();
    vec3 blur=vec3(0);
    for(int y=-1;y<=1;y++)for(int x=-1;x<=1;x++)
        blur+=texture(glow,uv+vec2(x,y)*u.screen.xy*5.7).rgb;
    c+=.019*blur;
    vec2 p=uv-.5;
    if(visibility>.001&&u.sun.w>0.){
        vec2 s=u.sun.xy/u.sun.w*.5;
        vec2 axis=vec2(u.screen.z,1.);
        float d=length((p-s)*axis);
        c+=vec3(1.,.67,.33)*visibility*(.16*exp(-d*3.)+.66*exp(-d*26.));
        for(int i=1;i<=5;i++){
            float r=length((p-s*(.72-float(i)*.348))*axis);
            c+=visibility*(1.-smoothstep(.01,.027+.013*i,r))*(i%2==0?vec3(.013,.039,.037):vec3(.046,.025,.013));
        }
    }
    c=tone(c*(1.-.19*dot(p,p)));
    c=mix(vec3(lum(c)),c,1.055);
    c=max(c,vec3(0));
    if(u.screen.w<.5)c=mix(12.92*c,1.055*pow(c,vec3(1./2.4))-.055,greaterThan(c,vec3(.0031308)));
    result=vec4(c,1.);
}
