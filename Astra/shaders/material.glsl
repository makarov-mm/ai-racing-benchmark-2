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
vec3 ggx(vec3 base,float metal,float rough,vec3 n,vec3 l,vec3 v){
    vec3 h=normalize(l+v);
    float nh=sat(dot(n,h)),nv=max(dot(n,v),.001),nl=sat(dot(n,l)),vh=sat(dot(v,h));
    float a=sq(rough),k=sq(rough+1.)/8.;
    float D=sq(a)/(PI*sq(nh*nh*(sq(a)-1.)+1.));
    float g=.25/(mix(nv,1.,k)*mix(nl,1.,k));
    vec3 f0=mix(vec3(.04),base,metal);
    vec3 F=f0+(1.-f0)*p5(1.-vh);
    return nl*((1.-F)*(1.-metal)*base/PI+D*F*g);
}
#ifndef PROBE
vec3 reflection(int id,vec3 n,vec3 ray,float dist,float rough,bool pool){
#ifdef FILTER_RT
    // Cross-bilateral reconstruction at the primary sample. Discard other surfaces,
    // especially glass next to bodywork and silhouettes against the road.
    vec2 p=gl_FragCoord.xy*u.screen.xy*textureSize(guide,0)-.5;
    ivec2 origin=ivec2(floor(p));
    vec4 sum=vec4(0);
    float z=1./gl_FragCoord.w;
    // A broader, fixed tent on lacquer reduces narrow strip-light shimmer.
    int pad=pool?0:1;
    for(int j=-pad;j<=1+pad;j++)for(int i=-pad;i<=1+pad;i++){
        ivec2 xy=clamp(origin+ivec2(i,j),ivec2(0),textureSize(guide,0)-1);
        vec4 g=texelFetch(guide,xy,0);
        vec2 w=max(vec2(0),1.-abs(vec2(xy)-p)/(pool?1.:1.38+1.9*rough));
        float k=smoothstep(.76,.994,dot(g.xyz,n))*(1.-smoothstep(.004,.033,abs(g.w-z)/z));
        sum+=texelFetch(reflected,xy,0)*(w.x*w.y*k);
    }
    vec3 sky=pool?skyColor(ray):mix(vec3(.067,.08,.105),skyColor(ray),smoothstep(.0,.48,ray.y));
    return mix(sky,sum.rgb/max(sum.w,.00001),smoothstep(.0,.12,sum.w)*(1.-smoothstep(62.,81.,dist)));
#else
    float lod=rough*4.;
    if(pool){
        vec4 clip=u.vp[27]*vec4(pos,1.);
        vec3 horizon=skyColor(ray);
        if(u.control.y<.5||clip.w<=0.)return horizon;
        vec2 q=clip.xy/clip.w*.5+.5;
        float slope=1.-smoothstep(.0008,.005,1.-dot(n,u.plane.xyz));
        float off=abs(dot(vec4(pos,1),u.plane));
        float weight=slope*(1.-smoothstep(.065,.25,off))*(1.-smoothstep(29.,50.,dist));
        weight*=smoothstep(.0,.041,min(min(q.x,q.y),min(1.-q.x,1.-q.y)));
        return mix(horizon,textureLod(mirror,q+(n.xz-u.plane.xz)*.13,0.).rgb,weight);
    }
    if(id==1)return textureLod(blueProbe,ray,lod).rgb;
    if(id==2)return textureLod(greenProbe,ray,lod).rgb;
    if(id==3)return textureLod(yellowProbe,ray,lod).rgb;
    return textureLod(env,ray,lod).rgb;
#endif
}
#endif
void main(){
#ifdef PROBE
    if(pc.view==27 && (dot(vec4(pos,1.),u.plane)<.012||mat==2||mat==28))discard;
#endif
    int id=max(0,(pc.object-1)/9);
    vec4 state=u.vehicle[id];
    vec3 base=pow(max(color,vec3(0)),vec3(2.2));
    vec3 eye=u.eye[pc.view].xyz;
    vec3 v=normalize(eye-pos),l=u.light.xyz;
    vec3 n=normalize(normal);
    if(dot(n,v)<0.)n=-n;
    float dist=length(pos-eye),t=u.light.w;
    float rough=.78,metal=0.,coat=0.,alpha=1.,light=0.,wet=0.,ao=1.;
    bool road=mat==1||mat==2;
    vec3 local=transpose(mat3(u.obj[1+9*id]))*(pos-u.obj[1+9*id][3].xyz);
    if(road||mat==28||mat==3||mat==16){
        vec4 grit=texture(grain,pos.xz*.78);
        vec2 st=road?uv:pos.xz;
        float patchy=texNoise(st*vec2(1.,.45))*.66+.34*texNoise(st*vec2(8.,4.));
        float scatter=texture(grain,pos.zx*.145).b;
        base*=.28+.86*grit.b+.42*scatter+.29*patchy;
        if(road){
            float lanes=abs(abs(st.x)-2.57);
            float wear=1.-smoothstep(.04,.44,abs(lanes-.82));
            base*=1.-wear*(.095+.23*patchy);
            float aggregate=texNoise(st*vec2(54.,38.));
            base*=mix(.67+.66*aggregate,1.,smoothstep(5.,29.,dist));
            base*=1.-.4*smoothstep(4.5,5.55,abs(st.x));
        }
        float mm=mat==2||mat==28?water(uv):0.;
        wet=smoothstep(.055,1.08,mm);
        base*=1.-.48*smoothstep(.0,.45,mm);
        if(mat==3||mat==28)base*=mix(.48,1.,smoothstep(.17,.43,grit.a*.58+patchy*.42));
        if(mat==16)base*=.53+scatter;
        rough=mix(.81,.13,wet);
        vec3 roughN=normalize(n+vec3(grit.r-.5,0,grit.g-.5)*.34);
        n=wet>0.?normalize(mix(roughN,surfaceNormal(pos,n,mm),smoothstep(.05,.46,mm))):roughN;
    } else if(mat==4||mat==5||mat==17||mat==18||mat==19){
        vec2 st=vec2(pos.x+pos.z*.34,pos.y+pos.z*.83);
        float m=texNoise(st*.81)*.43+texNoise(st*4.2)*.34+texNoise(st*17.1)*.23;
        vec4 grit=texture(grain,st*.35);
        base*=.35+.81*m+grit.a*.42;
        if(mat==17){
            vec2 layers=vec2(pos.x*.31+pos.z*.43,pos.y*2.7+pos.z*.36-pos.x*.28);
            float band=texNoise(layers+vec2(.1,.77)*m);
            float fissure=texNoise(layers*vec2(3.2,5.1)+band);
            base*=.36+.84*smoothstep(.16,.71,band*.48+m*.4+.12*fissure);
            base*=.72+.35*smoothstep(.08,.38,fissure);
            n=normalize(n+.26*(grit.rgb-.5));
        }
    } else if(mat==6){
        vec2 st=pos.xz*vec2(4.,4.7)+pos.y*vec2(3.1,-3.3);
        float q=texNoise(st)*.55+.45*texNoise(st*3.6);
        base*=.29+1.41*q;ao=.88;
    } else if(mat==7||mat==20||mat==21){
        metal=mat==21?.94:.75;rough=mat==21?.13:mat==20?.39:.35;
    } else if(mat==8)rough=.56;
    else if(mat==9){
        float film=(pc.object>0&&(pc.object-1)%9==1)?u.tread[id][clamp(int(uv.y+.5),0,3)]:0.;
        rough=.88-.54*film;ao=.68-.16*film;
    }
    else if(mat==10){
        metal=.34;rough=.223;coat=1.;
        base*=.88+.23*texture(grain,local.xz*.93+local.y*.73).b;
    } else if(mat==11){
        rough=.085;coat=1.;alpha=.64+.33*p5(1.-sat(dot(v,n)));
    } else if(mat==12)light=3.;
    else if(mat==13)light=.24+state.x*5.7;
    else if(mat==14)light=.015+state.y*4.8;
    else if(mat==23)light=3.2;
    else if(mat==22){
        vec2 wire=abs(fract(vec2(uv.x+uv.y,uv.x-uv.y)*4.3)-.5);
        if(min(wire.x,wire.y)>.044*(1.-smoothstep(13.,31.,dist))||dist>31.)discard;
        metal=.46;
    } else if(mat==15){
        vec2 p=pos.xz*vec2(.28,1.3);
        float wave=texNoise(p+t*.41)*.56+.44*texNoise(p.yx*2.9-t*.47);
        n=normalize(vec3((wave-.5)*.51,1.,(texNoise(p*.47+t*.12)-.5)*.37));
        float glint=pow(sat(dot(reflect(-v,n),l)),380.);
        vec3 sea=mix(vec3(.003,.084,.162),vec3(.018,.19,.29),wave);
        sea+=vec3(1.,.82,.5)*glint*5.;
        sea=mix(sea,air(-v),1.-exp(-dist*.00046));
        result=vec4(sea,1);return;
    }
    float nl=sat(dot(n,l)),nv=sat(dot(n,v));
    float sh=sunlight(n,nl);
    vec3 sun=vec3(5.2,4.27,3.23)*sh;
    vec3 diffuse=mix(vec3(.20,.163,.136),vec3(.39,.55,.79),n.y*.5+.5);
    float gallery=u.params.z*(1.-smoothstep(20.,56.,length(local)));
    if(mat==11)diffuse*=1.24;
    if(mat==6)diffuse+=vec3(.16,.18,.07);
    if(pc.object!=0)ao*=.59+.41*smoothstep(0.,.8,local.y);
    vec3 lit=base*diffuse*ao*(1.-.74*metal)*(1.-.63*gallery);
    lit+=sun*(ggx(base,metal,rough,n,l,v)+.85*coat*ggx(vec3(0.),0.,.115,n,l,v));
    lit+=base*light;
    if(gallery>0. && local.z>2.&&pc.object==0){
        float cone=1.-smoothstep(.12,.34,length(vec2(abs(local.x)-.69,local.y-.21))/local.z);
        lit+=base*vec3(2.5,2.52,2.2)*cone*(1.-smoothstep(9.,31.,local.z))*gallery;
    }
    if(road&&dist<44.){
        for(int i=0;i<int(u.control.x);i++){
            int b=1+9*i;
            vec3 q=transpose(mat3(u.obj[b]))*(pos-u.obj[b][3].xyz);
            float rear=-q.z-u.vehicle[i].w;
            float hit=exp(-3.1*sq(abs(q.x)-.66)-1.5*sq(rear-.33));
            lit+=vec3(.115,.004,.002)*hit*(.045+.955*u.vehicle[i].x)*(.37+.54*wet);
        }
    }
#ifndef PROBE
    if(coat>0.||wet>0.){
        vec3 ray=reflect(-v,n);
        vec3 spec=reflection(id,n,ray,dist,rough,wet>0.);
        float fres=p5(1.-nv);
        float weight=wet>0.?wet*(.057+.82*fres):mat==11?.27+.65*fres:.068+.67*fres;
        lit=mix(lit,spec*ao,weight*(1.-.38*rough));
    }
#ifndef FILTER_RT
    else if(pc.object!=0&&metal>.5){
        vec3 spec=reflection(id,n,reflect(-v,n),dist,rough,false);
        lit=mix(lit,spec*ao,.23*metal*(1.-rough));
    }
#endif
#endif
    float ridge=smoothstep(55.,228.,pos.y)*smoothstep(400.,740.,dist);
    float haze=1.-exp(-max(0.,dist-23.)*mix(.00117,.00057,ridge));
    vec3 fog=mix(air(-v),vec3(.245,.421,.67),.63*ridge);
    result=vec4(mix(lit,fog,haze),alpha);
}
