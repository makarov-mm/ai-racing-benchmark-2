#version 460
#include "common.glsl"
layout(location=0) in vec3 pos;
layout(location=1) in vec3 normal;
layout(location=2) in vec3 color;
layout(location=3) flat in uint mat;
layout(location=4) in vec2 uv;
layout(location=0) out vec4 result;
const float PI=3.14159265;
float cascade(int k,vec3 n,float nl,out float edge){
    vec3 q=(u.vp[k]*vec4(pos+n*(k==1?.014:.075)*(1.-nl),1.)).xyz;
    edge=smoothstep(.83,.99,max(abs(q.x),abs(q.y)));
    if(edge>=1.||q.z<0.||q.z>1.)return 1.;
    vec2 st=q.xy*.5+.5;
    float z=q.z-(k==1?.000025:.00013);
    float s=0.;
#ifdef PROBE
    return texture(shadowTex,vec4(st,k-1,z));
#else
    for(int y=-1;y<=1;y++)for(int x=-1;x<=1;x++)
        s+=texture(shadowTex,vec4(st+vec2(x,y)/u.car.w,k-1,z));
    return s/9.;
#endif
}
float sunlight(vec3 n,float nl){
    float edge,farEdge;float a=cascade(1,n,nl,edge);
    if(edge<=0.)return a;
    float b=cascade(2,n,nl,farEdge);
    return mix(a,mix(b,1.,farEdge),edge);
}
void main(){
    float z=texelFetch(depthTex,ivec2(gl_FragCoord.xy),0).x;
    float dz=.08/(1.-z*(1.-.08/4500.))-1./gl_FragCoord.w;
    if(dz<-(mat==24||mat==27?.018:0.))discard;
    vec3 n=normalize(normal),base=pow(max(color,vec3(0)),vec3(2.2));
    if(mat==25||mat==26||mat==27){
        vec2 q=uv*2.-1.;
        float rr=dot(q,q);
        if(mat==27)result=vec4(.001,.002,.006,color.x*(1.-smoothstep(.13,1.,rr)));
        else if(mat==26){
            float core=1.-smoothstep(.01,.27,rr);
            result=vec4(base*8.+core*vec3(3.,1.4,.28),normal.x*(1.-smoothstep(0.,1.,rr)));
        }else{
            vec2 drift=vec2(normal.y+normal.z*.55,normal.y*.67-normal.z*1.1);
            float coarse=texNoise(q*1.86+drift);
            float fine=texNoise(q*4.86+drift*1.37);
            float density=.71*coarse+.29*fine;
            float wisp=1.-smoothstep(.0,.91,rr+.46*(.5-density));
            float opacity=normal.x*(.47+.86*density)*wisp*(1.-smoothstep(.77,1.,rr));
            if(normal.y<0.){
                float glint=pow(sat(dot(normalize(pos-u.eye[0].xyz),u.light.xyz)),6.);
                float direct=sunlight(vec3(0,1,0),.35);
                base*=.59+.47*direct;
                base+=vec3(.75,.61,.41)*glint*direct*smoothstep(.55,.88,fine);
                opacity*=smoothstep(0.,.071,dz);
            }else opacity*=smoothstep(0.,.17,dz);
            result=vec4(base*(.76+.30*density),opacity);
        }
        return;
    }
    if(mat==24){
        float px=fwidth(uv.x);
        float edge=min(uv.x,1.-uv.x);
        float ink=smoothstep(0.,min(.46,.081+px*.57),edge);
        float grooves=smoothstep(.058,.142,abs(fract(uv.x*4.)-.5));
        grooves=mix(grooves,.8,smoothstep(.023,.16,px));
        vec2 grit=uv*vec2(38.,16.);
        float grainMask=texture(grain,grit/512.).a;
        ink*=.57+.26*grainMask+.19*grooves;
        if(color.y>.5){
            float rim=smoothstep(.15,.43,abs(uv.x-.5));
            result=vec4(mix(vec3(.017),vec3(.39,.50,.62),rim),ink*color.x);return;
        }
        result=vec4(vec3(.008,.009,.012)*(.3+.7*sunlight(n,.4)),ink*color.x);return;
    }
}
