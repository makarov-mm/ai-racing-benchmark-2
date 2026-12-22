// Three independently profiled bodies for the Costa Sol race.
// +Z is the nose. All lengths are in metres at static ride height.
#include "mesh.h"
#include "physics.h"
#include <span>

namespace astra {
void addDriverAndWheels(int,Vec3,unsigned,Mesh&,Mesh&,Mesh&);

namespace {
constexpr Vec3 X{1,0,0},Y{0,1,0},Z{0,0,1};
constexpr float tau=2*pi;
struct Trim { unsigned colour; Mat material; };
constexpr Trim rubber{0x131519,Rubber},black{0x141820,Plastic},graphite{0x343a42,Metal},
    steel{0x919ba7,Metal},chrome{0xd5d9d4,Chrome},leather{0x28272d,Plastic},
    lens{0x780818,Plastic},run{0xff0a15,Lamp},stop{0xff070e,Brake},
    reverse{0xe2edff,Reverse},beam{0xe5f2ff,LampWhite};
float sq(float t){return t*t;}
float smooth(float t){t=clamp(t,0,1);return t*t*(3-2*t);}

// A mesh of smooth rectangular patches. Different trim can follow the same
// surface using its local coordinates, e.g. a seal at the edge of glass.
template<class Point>
void patch(Mesh& dst,Trim f,int nu,int nv,Point p,bool flip=false) {
    auto base=uint32_t(dst.v.size());
    auto triangle=[&](uint32_t a,uint32_t b,uint32_t c){
        if(length2(cross(dst.v[b].p-dst.v[a].p,dst.v[c].p-dst.v[a].p))>1.e-16f) dst.tri(a,b,c);
    };
    for(int j=0;j<=nv;++j) for(int i=0;i<=nu;++i) {
        float u=float(i)/float(nu),v=float(j)/float(nv);
        constexpr float e=.001f;
        Vec3 du=p(std::min(u+e,1.f),v)-p(std::max(u-e,0.f),v);
        Vec3 dv=p(u,std::min(v+e,1.f))-p(u,std::max(v-e,0.f));
        Vec3 n=normalize(cross(du,dv)*(flip?-1.e6f:1.e6f));
        dst.add({p(u,v),n,rgb(f.colour),f.material,{u,v}});
        if(!i||!j) continue;
        auto d=base+uint32_t(j*(nu+1)+i),a=d-uint32_t(nu+2);
        triangle(a,flip?d-1:a+1,d);
        triangle(a,d,flip?a+1:d-1);
    }
}
template<class Line>
void trim(Mesh& m,Trim f,float radius,int steps,Line p) {
    Vec3 a=p(0.f);
    for(int i=1;i<=steps;++i) {
        Vec3 b=p(float(i)/float(steps));
        if(length2(b-a)>1.e-10f) m.rod(a,b,radius,rgb(f.colour),f.material,5);
        a=b;
    }
}
void box(Mesh& m,Trim f,Vec3 centre,Vec3 size,float rake=0) {
    m.box(centre,size,rgb(f.colour),f.material,X,{0,cosf(rake),-sinf(rake)},{0,sinf(rake),cosf(rake)});
}
void oval(Mesh& m,Trim f,Vec3 c,Vec3 r,float rake=0) {
    patch(m,f,12,6,[&](float u,float v) {
        float a=u*tau,b=(v-.5f)*pi*.999f;
        float y=r.y*sinf(b),z=r.z*cosf(a)*cosf(b);
        return c+Vec3{r.x*sinf(a)*cosf(b),y*cosf(rake)+z*sinf(rake),z*cosf(rake)-y*sinf(rake)};
    });
}

struct Section {float z,width,waist,deck,wing;};
struct Canopy {
    float baseRear,roofRear,roofFront,baseFront;
    float height,railWidth,rise;
    Vec3 helmet;
};
struct Design {
    Trim paint,windows;
    std::span<const Section> sections;
    Canopy cab;
    float sill,arch,shoulder,returnDepth;
};

// Sections run from the rear bumper to the nose. The waist is the inside of
// the wing, where the base of each side window meets the belt line.
constexpr Section wedge[] {
    {-2.15f,.934f,.551f,.835f,.835f},
    {-2.03f,.980f,.563f,.872f,.880f},
    {-1.72f,1.006f,.579f,.809f,.905f},
    {-1.40f,1.010f,.603f,.780f,.918f},
    {-1.11f,.995f,.640f,.789f,.887f},
    {-.76f,.943f,.704f,.797f,.820f},
    {-.23f,.932f,.765f,.766f,.779f},
    {.38f,.943f,.777f,.733f,.756f},
    {.87f,.964f,.760f,.749f,.792f},
    {1.31f,.989f,.647f,.771f,.846f},
    {1.52f,.985f,.600f,.749f,.825f},
    {1.82f,.949f,.559f,.563f,.686f},
    {2.01f,.914f,.496f,.509f,.553f},
    {2.15f,.872f,.418f,.484f,.484f}
};
constexpr Section fastback[] {
    {-2.325f,.873f,.596f,.888f,.888f},
    {-2.215f,.904f,.616f,.916f,.924f},
    {-2.010f,.933f,.657f,.889f,.918f},
    {-1.66f,.958f,.683f,.861f,.938f},
    {-1.42f,.961f,.701f,.850f,.942f},
    {-1.14f,.953f,.733f,.846f,.920f},
    {-.65f,.913f,.742f,.824f,.850f},
    {-.28f,.901f,.754f,.825f,.836f},
    {.25f,.903f,.752f,.840f,.842f},
    {.66f,.915f,.710f,.833f,.850f},
    {1.11f,.936f,.656f,.802f,.874f},
    {1.45f,.953f,.620f,.786f,.883f},
    {1.83f,.940f,.562f,.765f,.841f},
    {2.12f,.893f,.537f,.709f,.729f},
    {2.325f,.822f,.521f,.648f,.648f}
};
constexpr Section sprint[] {
    {-1.965f,.849f,.698f,.993f,.993f},
    {-1.831f,.875f,.739f,1.014f,1.013f},
    {-1.560f,.899f,.770f,.996f,1.001f},
    {-1.24f,.910f,.780f,.965f,.979f},
    {-.69f,.885f,.788f,.918f,.932f},
    {-.18f,.873f,.791f,.881f,.897f},
    {.33f,.871f,.797f,.859f,.869f},
    {.83f,.896f,.759f,.848f,.879f},
    {1.26f,.908f,.675f,.812f,.890f},
    {1.55f,.896f,.611f,.776f,.827f},
    {1.85f,.859f,.589f,.683f,.732f},
    {1.965f,.844f,.541f,.650f,.650f}
};
constexpr Design cars[] {
    {{0x1558ef,Paint},{0x14202e,Glass},wedge,{-1.40f,-.27f,.465f,1.42f,1.173f,.551f,.026f,
        {-.357f,.967f,-.033f}},.127f,.399f,.114f,.168f},
    {{0x039953,Paint},{0x1a2929,Glass},fastback,{-2.026f,-.91f,-.198f,.598f,1.336f,.536f,.046f,
        {-.358f,1.098f,-.580f}},.151f,.405f,.157f,.182f},
    {{0xffdb06,Paint},{0x181f2c,Glass},sprint,{-1.876f,-1.55f,.269f,1.108f,1.489f,.665f,.044f,
        {-.365f,1.222f,-.226f}},.153f,.406f,.097f,.120f}
};

struct Coachwork {
    int id;
    Mesh& body;
    Mesh& glass;
    const Design& d;
    const Body& dimensions;
    const Canopy& cab;
    Trim paint;
    float end;
    Coachwork(int model,Mesh& m,Mesh& g):id(model),body(m),glass(g),d(cars[id-1]),
        dimensions(bodies[id]),cab(d.cab),paint(d.paint),end(dimensions.halfLength-.04f) {}

    // Cubic interpolation with monotone slopes keeps the crest of each wing
    // above the cutout without overshoots near the extremities.
    Section at(float z) const {
        auto rows=d.sections;
        if(z<=rows.front().z) return rows.front();
        if(z>=rows.back().z) return rows.back();
        size_t i=0;
        while(z>rows[i+1].z) ++i;
        float h=rows[i+1].z-rows[i].z,t=(z-rows[i].z)/h;
        auto interp=[&](float Section::*key) {
            auto slope=[&](size_t k){return (rows[k+1].*key-rows[k].*key)/(rows[k+1].z-rows[k].z);};
            auto tangent=[&](size_t k){
                if(!k) return slope(0);
                if(k+1==rows.size()) return slope(k-1);
                float a=slope(k-1),b=slope(k);
                return a*b>0?2*a*b/(a+b):0.f;
            };
            return lerp(rows[i].*key,rows[i+1].*key,smooth(t))
                +h*t*(1-t)*((1-t)*tangent(i)-t*tangent(i+1));
        };
        return {z,interp(&Section::width),interp(&Section::waist),interp(&Section::deck),interp(&Section::wing)};
    }
    Vec3 wrap(float x,float y,float z) const {
        float t=sq(x/dimensions.halfWidth);
        float round=.076f*t+d.returnDepth*sq(sq(t));
        float low=smooth((.391f-y)/.28f);
        float high=sq(y-(z>0?.392f:.54f));
        float bumper=(id==1?.105f:.056f)*low+(id==2?.27f:.174f)*high;
        float zone=std::min(.46f,end-dimensions.halfBase-d.arch);
        float arc=smooth((fabsf(z)-end+zone)/zone);
        return {x,y,z-std::copysign((round+bumper)*arc,z)};
    }
    Vec3 face(float sign,float x,float y,float offset) const {
        return wrap(x,y,sign*end)+Z*(offset*sign);
    }
    Vec3 deck(float z,float u) const {
        auto s=at(z);
        float crown=(id==2?.053f:.029f)*smooth((end-fabsf(z))/.233f);
        float ridge=id==2?.032f*smooth((z-.63f)/.42f)*smooth((end-z)/.41f)*smooth((.68f-fabsf(u))/.32f):0;
        return wrap(u*s.waist,s.deck+crown*(1-u*u)+ridge,z);
    }
    Vec3 shoulder(float side,float z,float u) const {
        auto s=at(z);
        return wrap(side*lerp(s.waist,s.width*.92f,u),lerp(s.deck,s.wing,smooth(u)),z);
    }
    float width(Section s,float y) const {
        float roll=clamp((s.wing-y)/d.shoulder,0,1);
        float x=s.width*(.92f+.08f*sqrtf(roll*(2-roll)));
        float middle=smooth((dimensions.halfBase-fabsf(s.z))/.64f);
        float sill=smooth((.512f-y)/.39f);
        x-=(id==3?.026f:.043f)*sill;
        float line=s.wing-(id==3?.168f:.177f);
        x+=.008f*middle*expf(-sq((line-y)*28));
        if(id==1) {
            float duct=smooth((.78f-y)/.26f)*smooth((y-.18f)/.16f);
            float depression=smooth((.51f-s.z)/1.07f)*smooth((s.z+.966f)/.24f);
            x-=.119f*duct*depression;
        } else if(id==2) x-=.028f*middle*sq(sinf((y-d.sill)*4));
        else x-=.018f*middle*smooth((line-y)/.08f);
        return x;
    }
    Vec3 flank(float side,float z,float y,float offset=0) const {
        return wrap(side*(width(at(z),y)+offset),y,z);
    }

    // Follow the curved bumper for each layer, from intake to lighting.
    void band(Trim f,float sign,float offset,float x0,float x1,float y0,float y1,
              float sweep=0,float rake=0,float taper=0) {
        int n=std::max(3,int(fabsf(x1-x0)*20.f));
        patch(body,f,n,3,[&](float u,float v) {
            float x=lerp(x0,x1,u)+v*(rake+(u-.5f)*taper);
            return face(sign,x,lerp(y0,y1,v)+sweep*u,offset);
        },sign*(x1-x0)<0);
    }
    void ring(Trim f,float sign,float offset,float x,float y,float a,float b,float depth=0,int n=24) {
        patch(body,f,n,1,[&](float u,float v) {
            float r=lerp(a,b,v);
            return face(sign,x+r*cosf(u*tau),y+r*sinf(u*tau),offset+v*depth);
        },sign>0);
    }
    void pipe(float x,float y,float r,int n=20) {
        ring(rubber,-1,.020f,x,y,0,r*.88f,0,n);
        ring(graphite,-1,.020f,x,y,r*.88f,r*.88f,.032f,n);
        ring(chrome,-1,.052f,x,y,r*.88f,r,.003f,n);
        ring(steel,-1,.055f,x,y,r,r,-.062f,n);
    }
    void plate(float y) {
        Vec3 c=face(-1,0,y,.020f);
        box(body,black,c,{.264f,.076f,.016f});
        box(body,{0xf6f1dc,Plastic},c-Z*.017f,{.250f,.064f,.002f});
        box(body,{0x154099,Plastic},c-Z*.020f-X*.232f,{.018f,.063f,.002f});
        // CS 01, CS 02 and CS 03. Raised number plate strokes.
        constexpr int chars[][7]={{15,16,16,16,16,16,15},{15,16,16,14,1,1,30},
            {14,17,17,17,17,17,14},{4,12,4,4,4,4,14},{14,17,1,2,4,8,31},{30,1,1,14,1,1,30}};
        for(int i=0;i<4;i++) for(int row=0;row<7;row++) {
            int bits=chars[i==3?id+2:i][row];
            float x=-.160f+float(i)*.089f+(i>=2?.04f:0.f);
            for (int j=0;j<5;++j) if(bits&(16>>j)) {
                Vec3 p=c+Vec3{x+.013f*j,(3-row)*.013f,-.020f};
                Vec3 a=X*.0065f,b=Y*.0065f;
                body.quad(p-a-b,p-a+b,p+a+b,p+a-b,rgb(0x12141a),Plastic);
            }
        }
    }
    void fender(float side);
    void skin();
    void canopy();
    void cabin();
    void door(float side);
    void blue();
    void green();
    void yellow();
};

// Circular blue openings, rolled GT arches and slightly squared hatch flares.
// The inside of the liner tracks the maximum steering envelope, including bump.
void Coachwork::fender(float side) {
    float line=.39f,lower=d.sill;
    float axle=dimensions.halfBase,r=d.arch,inner=side*(dimensions.halfTrack-.304f);
    auto panel=[&](float a,float b,int steps,bool opening) {
        auto zAt=[&](float u){return opening?.5f*(a+b)-r*cosf(pi*u):lerp(a,b,u);};
        auto floor=[&](float u){
            float arc=sinf(pi*u);
            if(id==3) arc*=1+.31f*sq(cosf(pi*u));
            return opening?line+r*arc:d.sill;
        };
        size_t first=body.v.size();
        patch(body,paint,steps,12,[&](float u,float v) {
            float z=zAt(u);
            return flank(side,z,lerp(at(z).wing,floor(u),v*v));
        },side<0);
        // Keep the normal independent of the slope of the arch cut.
        for(int i=0;i<=steps;++i) {
            float z=zAt(float(i)/float(steps));
            auto here=at(z),before=at(z-.001f),after=at(z+.001f);
            for(int j=0;j<=12;++j) {
                auto& vertex=body.v[first+i+j*(steps+1)];
                float h=here.wing-vertex.p.y;
                auto point=[&](Section s,float drop){
                    float y=s.wing-drop;
                    return wrap(side*width(s,y),y,s.z);
                };
                Vec3 dz=point(after,h)-point(before,h);
                Vec3 down=point(here,h+.001f)-point(here,std::max(0.f,h-.001f));
                vertex.n=normalize(cross(dz,down)*(side*1.e6f));
            }
        }
        if(!opening) return;
        auto edge=[&](float u,float extra){
            return flank(side,zAt(u)-extra*cosf(u*pi),floor(u)+extra*sinf(u*pi));
        };
        float flare=id==3?.006f:id==1?.004f:.003f;
        Trim lip=id==3?graphite:paint;
        patch(body,lip,steps,4,[&](float u,float v){
            return edge(u,v*(id==3?.054f:.026f))+X*(side*(.002f+flare*(1-sq(v))));
        },side>0);
        patch(body,rubber,steps,1,[&](float u,float v){
            Vec3 p=edge(u,0);
            p.x=lerp(p.x+side*(flare+.002f),inner,v);
            return p;
        },side<0);
        patch(body,rubber,steps,1,[&](float u,float v){
            Vec3 p=edge(u,0);
            return Vec3{inner,lerp(d.sill,p.y,v),p.z};
        },side>0);
        for(float t : {0.f,1.f}) {
            float z=zAt(t);
            patch(body,rubber,1,6,[&](float u,float v){
                Vec3 p=flank(side,z,lerp(lower,line,v),flare+.002f);
                p.x=lerp(p.x,inner,u);
                return p;
            },(t>0)==(side>0));
            patch(body,lip,2,6,[&](float u,float v){
                float shift=(t>0?.04f:-.04f)*u;
                return flank(side,z+shift,lerp(lower,line,v),.002f+flare*(1-sq(u)));
            },(t>0)==(side>0));
        }
    };
    panel(-end,-axle-r,10,false);
    panel(-axle-r,-axle+r,26,true);
    panel(-axle+r,axle-r,30,false);
    panel(axle-r,axle+r,26,true);
    panel(axle+r,end,10,false);
    patch(body,paint,5,92,[&](float u,float v){return shoulder(side,end*(2*v-1),u);},side>0);
}
void Coachwork::skin() {
    for(float side : {-1.f,1.f}) {
        fender(side);
        float z=side*end;
        auto s=at(z);
        patch(body,paint,36,14,[&](float u,float v){
            float y=lerp(s.wing,d.sill,sq(1-v));
            return wrap((2*u-1)*width(s,y),y,z);
        },side<0);
        float start=side>0?cab.baseFront:cab.baseRear;
        patch(body,paint,22,23,[&](float u,float v){
            return deck(lerp(start,z,v),2*u-1);
        },side>0);
        trim(body,rubber,.0036f,19,[&](float t){
            return deck(lerp(cab.baseFront,end-.092f,t),side*lerp(.96f,.79f,t))+Y*.0018f;
        });
        float axle=dimensions.halfBase;
        float inner=dimensions.halfTrack-.304f;
        for(float bound : {-1.f,1.f}) {
            float a=bound*(axle+d.arch);
            patch(body,rubber,3,7,[&](float u,float v){
                float t=lerp(a,bound*end,v);
                return wrap(side*lerp(0.f,width(at(t),d.sill),u),d.sill,t);
            },side*bound<0);
        }
        patch(body,rubber,1,16,[&](float u,float v){
            float t=(2*v-1)*(axle-d.arch);
            return flank(side,t,d.sill)*u+Vec3{side*inner,d.sill,t}*(1-u);
        },side<0);
    }
    box(body,rubber,{0,d.sill+.023f,0},{dimensions.halfTrack-.305f,.023f,dimensions.halfBase+d.arch});
}


// The roof rail and door glass are parameterised from the belt upwards.
// The rear screen has its own rake and curvature on each car. The two
// adjoining patches use exactly the same edge for their common pillar.
void Coachwork::canopy() {
    auto pillar=[&](float side,float u,float v) {
        float z=lerp(cab.baseRear,cab.baseFront,u);
        Vec3 low=deck(z,side);
        float rail=cab.railWidth-(id==2?.057f:.032f)*sq(1-u)+.022f*sinf(pi*u);
        float top=cab.height-.027f-cab.rise*sq(2*u-1);
        Vec3 high{side*rail,top,lerp(cab.roofRear,cab.roofFront,u)};
        float bend=v*(1-v);
        return lerp(low,high,v)+Vec3{side*.079f,.091f,(2*u-1)*.142f}*bend;
    };
    auto roof=[&](float u,float v){
        Vec3 edge=pillar(1,v,1);
        edge.x*=u;
        edge.y+=.027f*(1-u*u);
        return edge;
    };
    auto screen=[&](float side,float u,float v) {
        Vec3 p=pillar(1,side<0?0.f:1.f,v);
        Vec3 low=deck(side<0?cab.baseRear:cab.baseFront,u);
        Vec3 a=deck(side<0?cab.baseRear:cab.baseFront,1);
        p.x*=u;
        p.y+=lerp(low.y-a.y,.027f*(1-u*u),v);
        p.z+=(1-v)*(low.z-a.z)+side*.110f*(1-u*u)*v*(1-v);
        return p;
    };
    patch(body,id==3?Trim{0x232627,Paint}:paint,20,16,[&](float u,float v){return roof(2*u-1,v);},true);
    for(float side : {-1.f,1.f}) {
        patch(glass,d.windows,20,14,[&](float u,float v){return screen(side,u*2-1,v);},side<0);
        for(float t : {0.f,1.f}) {
            trim(body,black,.017f,18,[&](float u){return screen(side,2*u-1,t);});
            trim(body,t==0 && id==3?black:paint,.029f,16,[&](float u){return pillar(side,t,u);});
        }
        // The large C-pillar changes width with roof taper. The hatch has
        // a second side pane behind a broad black B-pillar.
        auto rear=[&](float v){
            if(id==1) return .308f-.151f*v+.021f*v*v;
            if(id==2) return .179f-.061f*v+.087f*sq(v);
            return .124f+.036f*sq(v);
        };
        auto front=[&](float v){return .941f-.011f*v-.031f*sq(v);};
        patch(body,paint,9,12,[&](float u,float v){return pillar(side,u*rear(v),v);},side>0);
        patch(body,paint,3,12,[&](float u,float v){return pillar(side,lerp(front(v),1.f,u),v);},side>0);
        patch(glass,d.windows,25,12,[&](float u,float v){return pillar(side,lerp(rear(v),front(v),u),v);},side>0);
        Trim bright=id==2?chrome:black;
        for(float edge : {0.f,1.f}) {
            trim(body,black,.014f,23,[&](float t){return pillar(side,t,edge);});
            trim(body,edge==0?bright:paint,edge==0?.009f:.021f,23,[&](float t) {
                return pillar(side,t,edge)+X*(side*.010f);
            });
            trim(body,black,.016f,12,[&](float t){return pillar(side,edge>0?front(t):rear(t),t);});
        }
        trim(body,black,id==3?.044f:.024f,12,[&](float v) {
            float u=id==1?.36f:id==2?.34f:.489f;
            return pillar(side,u+.025f*v,v);
        });
        patch(body,black,1,16,[&](float u,float v) {
            float t=side*(.91f+.08f*u);
            return screen(-1,t,v)+Vec3{0,.001f,-.003f};
        },side>0);
    }
    for(int i=1;i<=6;++i) {
        float v=.122f*float(i);
        patch(body,graphite,12,1,[&](float u,float t){
            return screen(-1,(u*2-1)*.906f,v+.006f*t)+Vec3{0,.001f,-.002f};
        },true);
    }
    if(id==3) {
        trim(body,black,.011f,9,[&](float t){return screen(-1,-.002f-.69f*t,.085f+.058f*t)-Z*.026f;});
        trim(body,black,.007f,12,[&](float t){return screen(-1,-.192f-.714f*t,.116f+.046f*t)-Z*.032f;});
        oval(body,graphite,screen(-1,0,.085f),{.042f,.039f,.043f});
        oval(body,black,roof(0,.177f),{.037f,.041f,.110f});
    } else {
        trim(body,stop,.013f,10,[&](float t){return screen(-1,(t-.5f)*.652f,.927f)-Z*.008f;});
    }
}
void Coachwork::door(float s) {
    float a=dimensions.halfBase-d.arch-.027f;
    float rear=id==1?-.394f:id==2?-.914f:-.508f;
    float front=id==1?.882f:id==2?.485f:.819f;
    for(float z : {rear,front}) {
        trim(body,rubber,.004f,7,[&](float u){return shoulder(s,z,u)+Y*.001f;});
        trim(body,rubber,.004f,16,[&](float v){
            float t=lerp(z,z*.86f,smooth(v));
            return flank(s,t,lerp(at(t).wing,.223f,v*v),.001f);
        });
    }
    trim(body,rubber,.004f,14,[&](float u){return flank(s,.86f*lerp(rear,front,u),.223f,.001f);});
    patch(body,id==2?paint:graphite,18,3,[&](float u,float v) {
        float z=a*(2*u-1);
        return flank(s,z,d.sill-.018f+.085f*v+.025f*sq(z),.016f+.032f*(1-v));
    },s>0);
    trim(body,id==2?chrome:paint,.009f,20,[&](float u){
        float z=a*(2*u-1);
        return flank(s,z,d.sill-.017f+.025f*sq(z),.048f);
    });
    Vec3 handle=flank(s,rear+.164f,at(rear).wing-.159f,.012f);
    oval(body,black,handle,{.014f,.025f,.110f});
    oval(body,id==2?chrome:paint,handle+s*X*.012f,{.018f,.015f,.099f});
    float z=front-.013f;
    Vec3 base=shoulder(s,z,.23f);
    Vec3 mirror{(dimensions.halfWidth+.004f)*s,base.y+(id==3?.132f:.110f),z-.115f};
    body.rod(base,mirror,id==3?.030f:.019f,rgb(black.colour),Plastic,7);
    oval(body,black,mirror,{.121f,.064f,.082f});
    oval(body,id==3?graphite:paint,mirror+Vec3{0,.023f,.011f},{.129f,.053f,.079f});
    oval(body,{0x9caab5,Chrome},mirror-Z*.066f,{.103f,.043f,.022f});
}

void Coachwork::blue() {
    // Open upper grille and two canted exhausts above a full-width diffuser.
    band(black,-1,.008f,-.71f,.71f,.416f,.765f,0,0,.341f);
    band(graphite,-1,.011f,-.825f,.825f,.131f,.350f,0,0,-.489f);
    band(rubber,-1,.017f,-.768f,.768f,.149f,.319f,0,0,-.456f);
    for(float x : {-.521f,-.338f,-.122f,.122f,.338f,.521f}) {
        auto p=face(-1,x,.159f,.067f);
        auto q=face(-1,x,.322f,.042f);
        box(body,graphite,(p+q)*.5f,{.012f,.106f,.042f},-.32f);
    }
    plate(.527f);
    band(stop,-1,.021f,-.133f,.133f,.209f,.247f);
    band(rubber,1,.008f,-.493f,.493f,.161f,.372f,0,0,-.281f);
    band(graphite,1,.046f,-.811f,.811f,.118f,.163f);
    for(float s : {-1.f,1.f}) {
        for(int i=0;i<5;++i){
            float y=.435f+.043f*i;
            band(graphite,-1,.012f,s*.307f,s*(.694f+.02f*i),y,y+.009f);
        }
        pipe(.517f*s,.533f,.093f,6);
        band(lens,-1,.012f,s*.071f,s*.876f,.654f,.754f,-.023f,-s*.05f);
        band(run,-1,.017f,s*.096f,s*.830f,.717f,.741f,-.023f);
        band(stop,-1,.018f,s*.324f,s*.839f,.667f,.701f,-.023f);
        band(reverse,-1,.018f,s*.159f,s*.277f,.672f,.687f);
        band(black,1,.009f,s*.388f,s*.751f,.172f,.324f,.006f,s*.058f);
        band(black,1,.009f,s*.417f,s*.779f,.329f,.422f,.034f,-s*.037f);
        band(beam,1,.015f,s*.417f,s*.761f,.385f,.407f,.034f);
        for(int i=0;i<3;i++) {
            float x=s*(.492f+.091f*i);
            band(beam,1,.014f,x,x+s*.054f,.337f+.011f*i,.363f+.011f*i);
        }

        // Recessed side intake with a painted return around the ram-air duct.
        auto duct=[&](float u,float v) {
            float z=lerp(-.839f-.062f*v,-.148f-.337f*v,u);
            return flank(s,z,.242f+.452f*v+.128f*u*(1-v),.012f);
        };
        patch(body,black,16,10,duct,s>0);
        trim(body,paint,.017f,12,[&](float t){return duct(.004f,t);});
        for(int i=0;i<3;++i)
            trim(body,graphite,.011f,9,[&](float u){return duct(u*.84f,.175f+.21f*i)+X*(s*.008f);});

        // Flying buttresses frame the rear glass and the slatted engine cover.
        patch(body,paint,20,7,[&](float u,float v) {
            float z=lerp(-1.83f,-.323f,u);
            float peak=lerp(.862f,1.077f,smooth(u));
            float x=lerp(.692f,.531f,u);
            Vec3 edge=shoulder(s,z,.57f);
            return lerp(Vec3{s*x,peak,z},edge,v)+Y*(.031f*sinf(pi*v));
        },s<0);
        patch(body,graphite,17,1,[&](float u,float v) {
            float z=lerp(-1.83f,-.323f,u);
            return Vec3{s*lerp(.692f,.531f,u),lerp(.768f,lerp(.862f,1.077f,smooth(u)),v),z};
        },s<0);
    }
    for(int i=0;i<5;i++) {
        patch(body,black,12,2,[&](float u,float v){
            return deck(-1.948f+i*.108f+.082f*v,(u*2-1)*.924f)+Y*(.005f+.017f*(1-v));
        },true);
    }
}

void Coachwork::green() {
    plate(.505f);
    band(graphite,-1,.012f,-.764f,.764f,.155f,.319f,0,0,-.157f);
    band(chrome,-1,.017f,-.698f,.698f,.319f,.336f);
    band(chrome,1,.009f,-.393f,.393f,.197f,.539f,0,0,.125f);
    band(black,1,.015f,-.366f,.366f,.219f,.519f,0,0,.125f);
    for(int i=0;i<6;++i) {
        float y=.246f+.047f*i,x=.361f+.009f*i;
        band(steel,1,.022f,-x,x,y,y+.009f);
    }
    for(float s : {-1.f,1.f}) {
        pipe(s*.622f,.246f,.074f);
        trim(body,chrome,.010f,18,[&](float t){return face(-1,s*.823f*t,.587f+.063f*sq(t),.012f);});
        for(int i=0;i<2;++i) {
            float x=s*(.475f+.232f*i),y=.725f+.031f*i;
            ring(chrome,-1,.013f,x,y,0,.112f);
            ring(black,-1,.018f,x,y,0,.105f);
            ring(run,-1,.020f,x,y,.074f,.093f);
            ring(lens,-1,.022f,x,y,0,.064f);
            ring(stop,-1,.024f,x,y,.028f,.063f);
            if(!i) ring(reverse,-1,.027f,x,y,0,.023f);
            x=s*(.527f+.151f*i);y=.444f+.032f*i;
            ring(chrome,1,.012f,x,y,0,.075f);
            ring(black,1,.017f,x,y,0,.066f);
            ring(beam,1,.023f,x,y,.046f,.059f);
            ring(beam,1,.023f,x,y,0,.026f);
        }
        band(lens,-1,.012f,.451f*s,.735f*s,.408f,.433f,.022f);
        band(black,1,.012f,.466f*s,.723f*s,.219f,.317f,.016f);
        patch(body,black,8,2,[&](float u,float v){
            return flank(s,lerp(.599f,.927f,u),.589f+.093f*v+.018f*u,.006f);
        },s>0);
        for(int i=0;i<3;++i) trim(body,chrome,.007f,7,[&](float u) {
            return flank(s,lerp(.578f,.912f,u),.603f+.028f*i+.018f*u,.011f);
        });
        trim(body,chrome,.007f,16,[&](float u){
            return face(-1,s*.705f*u,.859f-.009f*sq(u),.012f);
        });
    }
    ring(chrome,-1,.014f,0,.719f,0,.047f);
    ring(black,-1,.019f,0,.719f,0,.033f);
    ring(chrome,1,.027f,0,.428f,0,.052f);
}

void Coachwork::yellow() {
    plate(.669f);
    // Cantilevered roof spoiler with dark end plates and an integral stop light.
    auto spoiler=[&](float u,float v,float h) {
        float x=u*2-1;
        return Vec3{x*(.756f-.087f*v),1.535f-.058f*v-.027f*x*x+h,-1.968f+.478f*v+.041f*x*x};
    };
    patch(body,paint,20,3,[&](float u,float v){return spoiler(u,v,0);},true);
    patch(body,graphite,20,3,[&](float u,float v){return spoiler(u,v,-.045f);});
    for(float edge : {0.f,1.f}) {
        patch(body,graphite,20,1,[&](float u,float v){return spoiler(u,edge,-.045f*v);},edge>0);
        patch(body,black,9,2,[&](float u,float v){return spoiler(edge,u,-v*(.063f+.048f*u));},edge<0);
    }
    patch(body,stop,10,1,[&](float u,float v){return spoiler(.296f+.408f*u,0,-.034f+.024f*v)-Z*.003f;},true);
    band(black,-1,.010f,-.756f,.756f,.156f,.367f,0,0,.103f);
    band(graphite,-1,.014f,-.445f,.445f,.162f,.379f,0,0,-.327f);
    band(black,-1,.010f,-.361f,.361f,.753f,.803f,0,0,.129f);
    ring(chrome,-1,.021f,0,.886f,0,.047f);
    ring(black,-1,.025f,0,.886f,0,.035f);
    band(black,1,.010f,-.551f,.551f,.179f,.477f,0,0,-.252f);
    band(lens,1,.017f,-.456f,.456f,.436f,.458f);
    for(int i=0;i<4;i++) {
        float y=.221f+.061f*i;
        band(graphite,1,.016f,-.442f,.442f,y,y+.013f);
    }
    for(float s : {-1.f,1.f}) {
        pipe(.098f*s,.257f,.071f);
        band(black,-1,.009f,s*.548f,s*.769f,.490f,.951f,.011f,-s*.011f);
        band(lens,-1,.013f,s*.565f,s*.744f,.513f,.940f,.011f,-s*.012f);
        band(run,-1,.017f,s*.693f,s*.725f,.531f,.927f,.004f,-s*.012f);
        for(int i=0;i<4;++i) {
            float y=.613f+.080f*i;
            band(stop,-1,.018f,s*.583f,s*.667f,y,y+.057f,.008f,-s*.008f);
        }
        band(reverse,-1,.018f,s*.581f,s*.667f,.538f,.581f);
        band(lens,-1,.016f,s*.498f,s*.717f,.274f,.306f,.015f);
        band(black,1,.012f,s*.316f,s*.761f,.480f,.578f,.019f);
        band(beam,1,.017f,s*.364f,s*.695f,.537f,.565f,.019f);
        band(beam,1,.018f,s*.694f,s*.722f,.491f,.584f);
        band(black,1,.009f,s*.593f,s*.751f,.212f,.454f,.012f,-s*.032f);
        ring(beam,1,.016f,s*.664f,.292f,0,.042f);
        trim(body,rubber,.004f,14,[&](float t){return face(-1,s*.537f*t,.456f+.026f*sq(t),.005f);});
        for(int j=0;j<2;++j) for(int i=0;i<4;++i)
            patch(body,graphite,2,2,[&](float u,float v) {
                return flank(s,-.809f+.074f*(i*2+j+u)+.037f*v,.240f+.072f*(j+v),.006f);
            },s>0);
    }
}

void Coachwork::cabin() {
    Vec3 p=cab.helmet;
    Trim seat=id==2?Trim{0x794435,Plastic}:leather;
    float sill=at(p.z).deck;
    float aft=p.z-.36f;
    float depth=(aft-cab.baseRear)*.5f;
    float dash=at(cab.baseFront).deck-.070f;
    box(body,black,{0,sill-.104f,aft-depth},{.531f,.037f,depth});
    box(body,black,{0,sill-.294f,aft},{.606f,.222f,.029f});
    box(body,black,{0,.386f,p.z},{.645f,.121f,.525f});
    for(float side : {-1.f,1.f}) {
        float x=fabsf(p.x)*side;
        oval(body,leather,{x,p.y-.316f,p.z-.189f},{.216f,.321f,.073f},.197f);
        oval(body,seat,{x,p.y-.313f,p.z-.145f},{.187f,.265f,.075f},.215f);
        oval(body,seat,{x,p.y-(side<0?.114f:.043f),p.z-.242f},{.129f,.115f,.080f},.15f);
        for(float edge : {-1.f,1.f})
            oval(body,seat,{x+edge*.167f,p.y-.337f,p.z-.139f},{.055f,.208f,.081f},.227f);
    }
    box(body,black,{0,dash,p.z+.775f},{.581f,.067f,.116f});
    box(body,graphite,{0,dash,p.z+.655f},{.512f,.009f,.011f});
    box(body,graphite,{0,dash+.01f,p.z+.625f},{.112f,.070f,.017f},.117f);
    Vec3 steering=p+Vec3{0,-.372f,.560f};
    auto rim=[&](float t){return steering+Vec3{.170f*cosf(t*tau),.151f*sinf(t*tau),.054f*sinf(t*tau)};};
    trim(body,leather,.017f,22,rim);
    for(float t : {0.f,.5f,.75f}) body.rod(steering,rim(t),.012f,rgb(steel.colour),Metal);
    oval(body,black,steering,{.074f,.068f,.048f});
    box(body,black,{0,cab.height-.144f,cab.roofFront+.074f},{.123f,.038f,.014f});
    box(body,black,{0,cab.height-.095f,cab.roofFront+.074f},{.012f,.026f,.012f});
}
} // namespace

void buildRival(int id, Mesh& body,Mesh& glass,Mesh& wheel,Mesh& caliper) {
    if(id==0) {buildCar(body,glass,wheel,caliper);return;}
    Coachwork car(id,body,glass);
    car.skin();
    car.canopy();
    car.cabin();
    for (float side : {-1.f,1.f}) car.door(side);
    if (id==1) car.blue();
    if (id==2) car.green();
    if (id==3) car.yellow();
    addDriverAndWheels(id,car.cab.helmet,car.paint.colour,body,wheel,caliper);
}
} // namespace astra

