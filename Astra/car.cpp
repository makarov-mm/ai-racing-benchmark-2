// Astra 7. Dimensions in metres, origin on the road under the centre of mass.
// The two wheel meshes share a hub origin. Their outer face is on positive X.
#include "mesh.h"
#include "physics.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <initializer_list>

namespace astra {
namespace {
struct Finish { unsigned tint; Mat kind; };
constexpr Finish lacquer{0xcb0824, Paint}, black{0x12151c, Plastic}, seal{0x101217, Rubber},
    carbon{0x282b30, Plastic}, brushed{0x727379, Metal}, alloy{0xcdced4, Chrome},
    smoked{0x142231, Glass}, basalt{0x364553, Metal}, darkRed{0x690812, Plastic},
    running{0xff1616, Lamp}, stop{0xff0610, Brake}, white{0xebf6ff, LampWhite},
    backUp{0xf6fcff, Reverse}, tread{0x252629, Rubber}, sidewall{0x1e1e21, Rubber},
    cabin{0x24252a, Plastic}, leather{0x302728, Rubber}, stitching{0xec3751, Plastic};
constexpr Vec3 X{1,0,0}, Y{0,1,0}, Z{0,0,1};
constexpr float tau=2*pi;

float sq(float a) { return a*a; }
float ease(float x) { x=clamp(x,0,1); return x*x*(3-2*x); }

// Regular patches with independent geometric and shading domains. Derivatives
// are evaluated before clipping the arches so they don't leave a lighting seam.
template<class Position, class Normal>
void surface(Mesh& dst, Finish m, int nu, int nv, Position p, Normal n, bool flip) {
    const auto base=static_cast<uint32_t>(dst.v.size());
    const Vec3 tint=rgb(m.tint);
    for (int j=0;j<=nv;++j) for (int i=0;i<=nu;++i) {
        float u=float(i)/float(nu), v=float(j)/float(nv);
        dst.add({p(u,v),n(u,v),tint,m.kind,{u,v}});
        if (i && j) {
            auto d=base+uint32_t(j*(nu+1)+i), a=d-uint32_t(nu+2);
            auto b=flip?d-1:a+1, c=flip?a+1:d-1;
            // Tapered pillars and vent tips can collapse a boundary to a point.
            if (length2(cross(dst.v[b].p-dst.v[a].p,dst.v[d].p-dst.v[a].p))>1.e-16f) dst.tri(a,b,d);
            if (length2(cross(dst.v[d].p-dst.v[a].p,dst.v[c].p-dst.v[a].p))>1.e-16f) dst.tri(a,d,c);
        }
    }
}

template<class P> void patch(Mesh& dst,Finish m,int nu,int nv,P p,bool flip=false) {
    auto normals=[&](float u,float v) {
        constexpr float e=.001f;
        Vec3 du=p(std::min(u+e,1.f),v)-p(std::max(u-e,0.f),v);
        Vec3 dv=p(u,std::min(v+e,1.f))-p(u,std::max(v-e,0.f));
        return normalize((flip?cross(dv,du):cross(du,dv))*1.e6f);
    };
    surface(dst,m,nu,nv,p,normals,flip);
}

void block(Mesh& m, Finish f, Vec3 p, Vec3 r, float tilt=0) {
    m.box(p,r,rgb(f.tint),f.kind,X,{0,cosf(tilt),-sinf(tilt)},{0,sinf(tilt),cosf(tilt)});
}
void rod(Mesh& m,Finish f,Vec3 a,Vec3 b,float r,int sides=6) {
    m.rod(a,b,r,rgb(f.tint),f.kind,sides);
}
template<class F> void cable(Mesh& m,Finish f,float r,int segments,F p,int sides=5) {
    Vec3 a=p(0.f);
    for (int i=1;i<=segments;++i) {
        Vec3 b=p(float(i)/float(segments));
        if (length2(a-b)>1e-10f) rod(m,f,a,b,r,sides);
        a=b;
    }
}
void lozenge(Mesh& m,Finish f,Vec3 p,Vec3 r,float tilt=0) {
    patch(m,f,16,8,[=](float u,float v) {
        float a=u*tau,b=(v-.5f)*pi*.999f;
        float x=r.x*cosf(a)*cosf(b), y=r.y*sinf(b), z=r.z*sinf(a)*cosf(b);
        return p+Vec3{x,y*cosf(tilt)+z*sinf(tilt),-y*sinf(tilt)+z*cosf(tilt)};
    },true);
}

// Longitudinal stations. Each half section passes through a crown, a roof
// rail, the belt edge, the peak of the wing and the rolled sill.
struct Station { float z, width, deck, wing, belt, rise, sill; };
constexpr Station stations[] {
    {-2.25f, .929f,.911f,.911f,.672f, .000f,.171f},
    {-2.11f, .948f,.928f,.932f,.682f, .000f,.162f},
    {-1.85f, .965f,.921f,.946f,.695f, .000f,.156f},
    {-1.63f, .972f,.911f,.942f,.705f, .011f,.151f},
    {-1.31f, .975f,.891f,.921f,.715f, .156f,.150f},
    {-1.01f, .952f,.867f,.899f,.728f, .324f,.142f},
    {-.68f,  .931f,.848f,.873f,.739f, .444f,.129f},
    {-.41f,  .919f,.838f,.853f,.744f, .484f,.121f},
    {-.04f,  .910f,.830f,.836f,.750f, .486f,.119f},
    { .19f,  .912f,.825f,.831f,.754f, .458f,.119f},
    { .44f,  .918f,.815f,.832f,.754f, .361f,.120f},
    { .78f,  .930f,.805f,.843f,.742f, .165f,.128f},
    {1.05f,  .949f,.804f,.863f,.720f, .018f,.137f},
    {1.22f,  .956f,.819f,.871f,.688f, .000f,.141f},
    {1.49f,  .953f,.810f,.857f,.642f, .000f,.142f},
    {1.74f,  .943f,.753f,.801f,.612f, .000f,.140f},
    {1.94f,  .934f,.674f,.741f,.597f, .000f,.143f},
    {2.13f,  .914f,.634f,.675f,.585f, .000f,.151f},
    {2.25f,  .882f,.573f,.573f,.564f, .000f,.159f}
};

// Shape-preserving Hermite interpolation keeps wheel clearances monotone.
Station station(float z) {
    constexpr int last=int(std::size(stations))-1;
    if (z<=stations[0].z) return stations[0];
    if (z>=stations[last].z) return stations[last];
    int i=0;
    while (z>stations[i+1].z) ++i;
    auto scalar=[&](float Station::*member) {
        auto secant=[&](int k) {
            return (stations[k+1].*member-stations[k].*member)/(stations[k+1].z-stations[k].z);
        };
        auto derivative=[&](int k) {
            if (!k || k==last) return secant(k?last-1:0);
            float a=secant(k-1),b=secant(k);
            return a*b>0 ? 2*a*b/(a+b) : 0.f;
        };
        float h=stations[i+1].z-stations[i].z, t=(z-stations[i].z)/h;
        return lerp(stations[i].*member,stations[i+1].*member,ease(t))+
            h*t*(1-t)*((1-t)*derivative(i)-t*derivative(i+1));
    };
    return {z,scalar(&Station::width),scalar(&Station::deck),scalar(&Station::wing),
        scalar(&Station::belt),scalar(&Station::rise),scalar(&Station::sill)};
}

// Wrapping the ends is shared by the fascia, lights, shut lines and loft.
Vec3 wrap(float x,float y,float z) {
    float u=sq(x/.96f);
    float depth=.037f*u+.152f*sq(sq(u));
    if (z<0) depth+=.071f*sq(std::max(.0f,(.46f-y)/.3f))+.023f*ease((y-.79f)/.14f);
    else depth+=.030f*sq((y-.37f)/.28f);
    float f=ease((fabsf(z)-1.77f)/.48f);
    return {x,y,z+(z<0?1:-1)*depth*f};
}

float curve(const Station& s) { return .031f*ease((2.25f-fabsf(s.z))/.38f); }
float rail(const Station& s) { return s.belt-.362f*s.rise; }
Vec3 centre(float z,float u) {
    auto s=station(z);
    float hood=ease((z-1.09f)/.18f)*ease((2.25f-z)/.20f);
    float rib=.010f*hood*expf(-sq((fabsf(u)-.83f)*10));
    return wrap(rail(s)*u,s.deck+s.rise-curve(s)*u*u+rib,z);
}
Vec3 pillar(float z,float side,float t) {
    auto s=station(z);
    float x=lerp(rail(s),s.belt,t)+.025f*s.rise*sinf(t*pi);
    return wrap(side*x,s.deck+s.rise*(1-t)-curve(s),z);
}
Vec3 shoulder(float z,float side,float t) {
    auto s=station(z);
    float a=s.deck-curve(s);
    return wrap(side*lerp(s.belt,.855f*s.width,t),lerp(a,s.wing,ease(t)),z);
}

float sideWidth(const Station& s,float y) {
    float drop=std::max(0.f,s.wing-y);
    float a=clamp(drop/.165f,0.f,1.f);
    float round=sqrtf(a*(2.f-a));
    float middle=ease((1.08f-fabsf(s.z))/.43f);
    float cut=.049f*ease((.63f-y)/.39f)+middle*.043f*ease((.64f-y)/.25f);
    float chine=.010f*expf(-sq((y-.58f+s.z*.036f)*36.f))*middle;
    return s.width*(.855f+.145f*round)-cut+chine+.012f*ease((.31f-y)/.135f);
}
Vec3 flank(float z,float side,float y) {
    return wrap(side*sideWidth(station(z),y),y,z);
}
constexpr float axle=tune::halfBase, archRadius=.397f, springLine=.389f;
Vec3 arch(float side,float z0,float t,float up) {
    float a=pi*t;
    return flank(z0-(archRadius+up)*cosf(a),side,springLine+(.397f+up)*sinf(a));
}

void wings(Mesh& m,float side) {
    // At full compression the hub is at .425. Even at full lock the tyre is
    // inside the .397 m circular cutout and outside the inner liner at .502.
    auto panel=[&](float z0,float z1,int count,bool hole) {
        auto sample=[&](float u,float v) {
            float z=hole ? (z0+z1)*.5f-archRadius*cosf(v*pi) : lerp(z0,z1,v);
            auto s=station(z);
            float bottom=hole ? springLine+archRadius*sinf(v*pi) : s.sill;
            return flank(z,side,lerp(s.wing,bottom,u*u));
        };
        auto normal=[&](float u,float v) {
            Vec3 p=sample(u,v);
            float z=hole ? (z0+z1)*.5f-archRadius*cosf(v*pi) : lerp(z0,z1,v);
            auto s=station(z);
            // Hold height below the shoulder constant between nearby sections.
            float h=s.wing-p.y;
            auto at=[&](float t,float d) { return flank(t,side,station(t).wing-d); };
            Vec3 dz=at(z+.0006f,h)-at(z-.0006f,h);
            Vec3 down=at(z,h+.0006f)-at(z,std::max(0.f,h-.0006f));
            return normalize(cross(dz,down)*(side*1.e6f));
        };
        surface(m,lacquer,21,count,sample,normal,side>0);
    };
    panel(-2.25f,-axle-archRadius,28,false);
    panel(-axle+archRadius,axle-archRadius,48,false);
    panel(axle+archRadius,2.25f,28,false);
    for (float z0 : {-axle,axle}) {
        panel(z0-archRadius,z0+archRadius,44,true);
        patch(m,lacquer,44,4,[=](float u,float v) {
            return arch(side,z0,u,v*.023f)+X*(side*(.002f+.004f*(1-v)));
        },side>0);
        patch(m,seal,44,2,[=](float u,float v) {
            Vec3 p=arch(side,z0,u,0);
            p.x=lerp(p.x+.006f*side,.502f*side,v);
            return p;
        },side<0);
        for (float sign : {-1.f,1.f}) {
            float z=z0+sign*archRadius;
            patch(m,seal,4,8,[=](float u,float v) {
                Vec3 p=flank(z,side,lerp(station(z).sill,springLine,v));
                p.x=lerp(p.x+.002f*side,.502f*side,u);
                return p;
            },side*sign>0);
        }
        // Continue the same arc down the inboard wall of the wheelhouse. Its
        // top must stay below the sloping bonnet at the leading corners.
        patch(m,seal,44,1,[=](float u,float v) {
            Vec3 p=arch(side,z0,u,0);
            return Vec3{side*.502f,lerp(.154f,p.y,v),p.z};
        },side>0);
    }
}

void glazing(Mesh& m,Mesh& glass,float side) {
    // A broad C-pillar and a swept A-pillar frame the tapering daylight opening.
    auto surround=[=](float u,float v) {
        float z=lerp(lerp(-.660f,-1.272f,v),lerp(.168f,.889f,v),u);
        return pillar(z,side,v);
    };
    // Keep mesh stations perpendicular to the centre line where the roof
    // converges with the deck. A sheared grid would fold at those pointed ends.
    patch(m,lacquer,13,10,[=](float u,float v) {
        return pillar(lerp(-1.85f,-1.272f,u),side,v);
    },side<0);
    patch(m,lacquer,14,12,[=](float u,float v) {
        return pillar(lerp(-1.272f,-.660f,u),side,v*(1-u));
    },side<0);
    patch(m,lacquer,14,12,[=](float u,float v) {
        return pillar(lerp(.168f,.889f,u),side,v*u);
    },side<0);
    patch(m,lacquer,10,10,[=](float u,float v) {
        return pillar(lerp(.889f,1.22f,u),side,v);
    },side<0);
    patch(glass,smoked,36,14,surround,side<0);
    for (float edge : {0.f,1.f}) {
        cable(m,black,.019f,20,[&](float t){return surround(t,edge);});
        cable(m,seal,.016f,12,[&](float t){return surround(edge,t);});
    }
    cable(m,brushed,.005f,24,[&](float t){return surround(t,1)+X*(.017f*side);});
    cable(m,black,.023f,10,[=](float t){return pillar(-.60f-.132f*t,side,t);});
    // Outer painted return of roof and windshield frame.
    cable(m,lacquer,.027f,24,[=](float t){return centre(lerp(-1.73f,1.08f,t),side);});
}

void skin(Mesh& m,Mesh& glass) {
    auto deck=[&](Mesh& dst,Finish mat,float a,float b,int n) {
        patch(dst,mat,28,n,[=](float u,float v){return centre(lerp(a,b,v),2*u-1);},true);
    };
    deck(m,lacquer,-2.25f,-1.636f,16);
    deck(glass,smoked,-1.636f,-.656f,24);
    deck(m,lacquer,-.656f,.212f,24);
    deck(glass,smoked,.212f,1.057f,24);
    deck(m,lacquer,1.057f,2.25f,40);
    for (float z : {-1.636f,-.656f,.212f,1.057f})
        cable(m,black,.012f,18,[=](float t){return centre(z,2*t-1);});
    // Frit around the front and back glass, thermal filaments in rear glass.
    for (float side : {-1.f,1.f}) {
        for (auto ab : {Vec2{-1.636f,-.656f},Vec2{.212f,1.057f}}) {
            patch(m,black,2,20,[=](float u,float v) {
                return centre(lerp(ab.x,ab.y,v),side*(.918f+.057f*u))+Y*.0018f;
            },side>0);
        }
        patch(m,lacquer,8,128,[=](float u,float v) {
            return shoulder(lerp(-2.25f,2.25f,v),side,u);
        },side>0);
        wings(m,side);
        glazing(m,glass,side);
    }
    for (int j=1;j<=8;++j)
        patch(m,{0x343b42,Plastic},18,1,[=](float u,float v) {
            return centre(-1.63f+float(j)*.107f+v*.002f,1.85f*(u-.5f))+Y*.001f;
        },true);
    block(m,seal,{0,.150f,0},{.838f,.029f,.912f});
    block(m,seal,{0,.161f,0},{.48f,.026f,2.18f});
    for (float d : {-1.f,1.f}) {
        auto s=station(d*2.25f);
        patch(m,lacquer,56,21,[=](float u,float v) {
            float y=lerp(s.wing,s.sill,sq(1-v));
            return wrap(sideWidth(s,y)*(2*u-1),y,s.z);
        },d<0);
    }
}
// The same wrapped face is used for openings, gaskets, reflectors and lenses.
Vec3 face(float end,float x,float y,float inset) {
    return wrap(x,y,2.25f*end)+Z*(end*inset);
}
template<class P>
void ribbon(Mesh& dst,Finish f,float end,float depth,int n,P path,bool reverse=false) {
    patch(dst,f,n,3,[&](float u,float v) {
        Vec2 p=path(u,v);
        return face(end,p.x,p.y,depth);
    },reverse);
}

void plate(Mesh& m) {
    block(m,black,{0,.532f,-2.253f},{.272f,.078f,.013f});
    block(m,brushed,{0,.532f,-2.266f},{.255f,.068f,.002f});
    block(m,{0xe3e0cf,Plastic},{0,.532f,-2.268f},{.251f,.064f,.001f});
    block(m,{0x19356e,Plastic},{-.231f,.532f,-2.270f},{.019f,.064f,.001f});
    for (float x : {-.194f,.216f}) for (float y : {-.052f,.052f})
        block(m,brushed,{x,.532f+y,-2.271f},{.005f,.005f,.002f});
    // Hand-drawn stroke lettering, in 4 by 6 units.
    auto letter=[&](float x,std::initializer_list<Vec2> pts) {
        Vec3 a{};
        bool first=true;
        for (auto v:pts) {
            Vec3 b={x+.012f*v.x,.495f+.0125f*v.y,-2.271f};
            if (!first) {
                Vec3 r=normalize(b-a),u=cross(Z,r);
                m.box((a+b)*.5f,{.5f*length(b-a)+.003f,.0062f,.002f},
                      rgb(0x12151b),Plastic,r,u,Z);
            }
            a=b;
            first=false;
        }
    };
    for (float x : {-.183f,.087f}) {
        letter(x,{{0,0},{1.6f,6},{2.4f,6},{4,0}});
        letter(x,{{1,2},{3,2}});
    }
    letter(-.114f,{{3.8f,6},{.7f,6},{0,5.2f},{0,3.8f},{.7f,3},{3,3},{3.8f,2.3f},
                   {3.8f,.8f},{3,0},{0,0}});
    letter(-.049f,{{0,6},{4,6}});
    letter(-.049f,{{2,6},{2,0}});
    letter(.018f,{{0,0},{0,6},{3,6},{3.8f,5.2f},{3.8f,3.7f},{3,3},{0,3}});
    letter(.018f,{{1.7f,3},{4,0}});
    letter(.172f,{{0,6},{3.8f,6},{1.2f,0}});
    for (float x : {-.237f,-.225f})
        block(m,{0xffc14c,Plastic},{x,.552f,-2.272f},{.003f,.015f,.001f},0);
}

void insignia(Mesh& m,Vec3 p,float k) {
    // A cut diamond with two high points.
    for (float s : {-1.f,1.f}) {
        auto a=p+Vec3{s*.052f,.020f,0}*k;
        rod(m,alloy,p-Y*(.032f*k),a,.006f*k);
        rod(m,alloy,p+Y*(.006f*k),a,.006f*k);
        rod(m,alloy,p-Y*(.010f*k),p+Vec3{s*.025f,.012f,0}*k,.004f*k);
    }
}

void tail(Mesh& m,float side) {
    // Upturned wing tips with a recessed double blade of red LEDs.
    auto zig=[](float u){return .057f*ease((u-.41f)*1.6f)-.017f*ease(u*3);};
    auto band=[&](Finish f,float depth,float left,float right,float lo,float hi,float rake) {
        ribbon(m,f,-1,depth,28,[=](float u,float v) {
            float t=lerp(left,right,u);
            return Vec2{side*(t+rake*v),lo+(hi-lo)*v+zig(t/.86f)};
        },side>0);
    };
    band(black,.007f,0,.821f,.674f,.832f,.064f);
    band({0x3c1419,Metal},.010f,.113f,.821f,.688f,.825f,.053f);
    band(darkRed,.012f,.148f,.820f,.703f,.815f,.052f);
    band(black,.014f,.186f,.794f,.716f,.795f,.038f);
    band(running,.017f,.088f,.849f,.790f,.812f,.010f);
    band(stop,.017f,.301f,.811f,.700f,.727f,.011f);
    band(running,.018f,.802f,.817f,.704f,.808f,.043f);
    band(backUp,.017f,.149f,.268f,.709f,.729f,0);
    for (int j=0;j<9;++j) {
        float x=.450f+.038f*float(j);
        band(stop,.019f,x,x+.016f,.738f,.774f,.017f);
    }
    // The corner intakes sit under the tail lamps, outside the licence recess.
    ribbon(m,black,-1,.008f,12,[=](float u,float v) {
        return Vec2{side*lerp(.699f+.069f*v,.838f+.046f*v,u),.398f+.225f*v+.036f*u};
    },side>0);
    for (int i=0;i<5;++i) {
        float h=.42f+.04f*i;
        ribbon(m,basalt,-1,.014f,5,[=](float u,float v) {
            return Vec2{side*lerp(.711f+.013f*i,.832f+.009f*i,u),h+.037f*u+.009f*v};
        },side>0);
    }
    ribbon(m,darkRed,-1,.008f,6,[=](float u,float v) {
        return Vec2{side*(.455f+.198f*u),.421f+.021f*v+.03f*u};
    },side>0);
    // Sculpted return along the lower edge of the licence recess.
    ribbon(m,lacquer,-1,.003f,15,[=](float u,float v) {
        return Vec2{side*(.259f+.497f*u),.428f+.119f*u+v*.022f};
    },side>0);
    cable(m,{0x530514,Plastic},.0028f,12,[=](float t) {
        return face(-1,side*(.259f+.497f*t),.428f+.119f*t,.005f);
    });
}

void exhaust(Mesh& m,float x) {
    // Rolled titanium edge and a blackened inner sleeve, slightly raked.
    float z=-2.304f+.095f*fabsf(x);
    auto outlet=[=](float u,float r,float d) {
        float a=u*tau;
        return Vec3{x+r*cosf(a),.291f+r*sinf(a),z+d-r*sinf(a)*.23f};
    };
    patch(m,brushed,24,1,[&](float u,float v){return outlet(u,.068f,.147f*v);});
    patch(m,alloy,24,2,[&](float u,float v){return outlet(u,.059f+.009f*v,-.002f*sinf(v*pi));});
    patch(m,black,24,1,[&](float u,float v){return outlet(u,.059f,.027f*v);},true);
    for (int i=0;i<24;++i)
        m.tri(outlet(float(i)/24,.059f,.027f),outlet(0,0,.027f),outlet(float(i+1)/24,.059f,.027f),
              rgb(0x070709),Rubber);
}

void diffuser(Mesh& m) {
    ribbon(m,carbon,-1,.011f,42,[](float u,float v) {
        float x=2*u-1;
        return Vec2{x*(.84f+.053f*v),.16f+.218f*v+.028f*sq(x)*v};
    },true);
    ribbon(m,seal,-1,.017f,42,[](float u,float v) {
        float x=2*u-1;
        return Vec2{x*(.77f+.036f*v),.176f+.176f*v+.025f*x*x*v};
    },true);
    ribbon(m,carbon,-1,.064f,30,[](float u,float v) {
        float x=2*u-1;
        return Vec2{x*.781f,.137f+.037f*v+.025f*sq(x)};
    },true);
    cable(m,brushed,.005f,24,[](float u) {
        float x=2*u-1;
        return face(-1,x*.775f,.167f+.025f*sq(x),.067f);
    });
    for (float side : {-1.f,1.f}) {
        exhaust(m,side*.585f);
        exhaust(m,side*.739f);
        for (float x : {.094f,.261f,.432f}) {
            auto a=face(-1,x*side,.152f,.095f), b=face(-1,x*side,.336f,.031f);
            a.y=.127f;
            Vec3 offset={side*.009f,0,0}, nose={0,.147f,.447f};
            m.quad(a-offset,a+offset,b+offset,b-offset,rgb(0x383c40),Plastic);
            for (float sign : {-1.f,1.f})
                m.tri(a+offset*sign,b+offset*sign,a+nose+offset*sign,rgb(0x16191c),Plastic);
        }
    }
    for (int j=0;j<3;++j) {
        for (int i=0;i<5;++i) {
            Vec3 p=face(-1,.024f*float(i-2),.251f+.022f*float(j),.024f);
            block(m,stop,p,{.010f,.008f,.003f});
        }
    }
}

void lip(Mesh& m) {
    // Short floating blade on two swept supports. The outer ends kick upwards.
    for (float side : {-1.f,1.f}) {
        Vec3 a=centre(-1.973f,.69f*side), b=a+Vec3{.036f*side,.091f,-.097f};
        rod(m,carbon,a,b,.027f);
    }
    auto blade=[](float u,float v,float h) {
        float x=u*2-1;
        return Vec3{x*(.822f-.052f*v),1.004f+.026f*sq(x)-.038f*v+h,
                    -2.189f+.184f*v+.086f*sq(x)};
    };
    patch(m,basalt,36,6,[&](float u,float v) {
        return blade(u,v,.011f*sinf(pi*v));
    },true);
    patch(m,carbon,36,4,[&](float u,float v){return blade(u,v,-.018f);});
    for (float t : {0.f,1.f}) {
        patch(m,carbon,36,1,[&](float u,float v){return blade(u,t,-.018f*v);},t>0);
        patch(m,lacquer,6,1,[&](float u,float v){return blade(t,u,lerp(.011f*sinf(pi*u),-.018f,v));},t<0);
    }
    patch(m,stop,20,1,[&](float u,float v) {
        return blade(.340f+u*.32f,0,-.015f+.011f*v)-Z*.002f;
    },true);
}

void rear(Mesh& m) {
    for (float side : {-1.f,1.f}) {
        tail(m,side);
        cable(m,seal,.003f,14,[=](float t) {
            return centre(lerp(-1.64f,-2.25f,t),side*lerp(.905f,.956f,t))+Y*.001f;
        });
    }
    insignia(m,{0,.761f,-2.266f},1.20f);
    diffuser(m);
    plate(m);
    lip(m);
}

void mirror(Mesh& m,float side) {
    Vec3 p={.988f*side,.916f,.567f};
    rod(m,black,{.767f*side,.804f,.686f},p,.023f,10);
    rod(m,carbon,{.783f*side,.814f,.610f},p,.017f,8);
    lozenge(m,black,p,{.123f,.062f,.079f});
    lozenge(m,lacquer,p+Vec3{0,.019f,.012f},{.127f,.054f,.075f});
    patch(m,{0xa2b4c3,Chrome},18,3,[&](float u,float v) {
        float a=tau*u;
        return p+Vec3{.108f*v*cosf(a),.045f*v*sinf(a),-.081f+.006f*v*v-.006f*side*v*cosf(a)};
    });
    patch(m,brushed,18,1,[&](float u,float v) {
        float a=tau*u;
        return p+Vec3{(.108f+.005f*v)*cosf(a),(.045f+.004f*v)*sinf(a),
            -.075f-.006f*side*cosf(a)+.045f*v};
    });
    cable(m,white,.003f,8,[=](float t) {
        return p+Vec3{side*.125f*cosf(.95f*t),0,.014f+.076f*sinf(.95f*t)};
    });
}

void doors(Mesh& m,float side) {
    // Panel gaps follow the actual outer skin, including the tangent roll-over.
    for (float end : {-1.f,1.f}) {
        float top=end>0?.887f:-.733f;
        float base=end>0?.760f:-.587f;
        cable(m,seal,.0031f,9,[=](float t){return shoulder(top,side,t)+Y*.0006f;});
        cable(m,seal,.0031f,22,[=](float t){
            float z=lerp(top,base,ease(t));
            return flank(z,side,lerp(station(z).wing,.229f,t*t))+.001f*side*X;
        });
    }
    cable(m,seal,.003f,16,[=](float t){
        return flank(lerp(-.587f,.76f,t),side,.229f)+side*X*.001f;
    });
    Vec3 h=flank(-.476f,side,.695f);
    lozenge(m,black,h,{.013f,.024f,.103f},.036f);
    lozenge(m,brushed,h+.009f*side*X,{.012f,.014f,.094f},.036f);
    // Rear brake cooling inlet with two vertical vanes.
    patch(m,black,16,6,[=](float u,float v) {
        float z=lerp(-.874f,-.328f-.413f*v,u);
        float y=.259f+(.323f-.074f*u)*v;
        return flank(z,side,y)+X*(side*.004f);
    },side>0);
    for (float z : {-.839f,-.793f}) {
        cable(m,carbon,.009f,10,[=](float v) {
            return flank(z,side,.269f+v*.283f)+X*(side*.013f);
        });
    }
    patch(m,carbon,18,4,[=](float u,float v) {
        float z=lerp(-.919f,.916f,u);
        float y=.112f+.080f*v+.148f*sq(std::max(0.f,1-u*5));
        return flank(z,side,y)+X*(side*(.026f+.046f*(1-v)));
    },side>0);
    cable(m,lacquer,.009f,16,[=](float u) {
        float z=lerp(-.919f,.916f,u);
        float y=.112f+.148f*sq(std::max(0.f,1-u*5));
        return flank(z,side,y)+X*(side*.072f);
    });
    mirror(m,side);
}

void lights(Mesh& m,float side) {
    auto shell=[&](Finish f,float depth,float rim){
        ribbon(m,f,1,depth,16,[=](float u,float v){
            float x=lerp(.423f+rim,.805f-rim,u)-v*.025f;
            return Vec2{side*x,.422f+.014f*u+rim+(.120f-2*rim)*v};
        },side<0);
    };
    shell(brushed,.006f,0);
    shell(black,.009f,.006f);
    for (int j=0;j<3;++j) {
        float x=side*(.501f+.093f*j);
        Vec3 p=face(1,x,.481f,.014f);
        rod(m,alloy,p-Z*.006f,p+Z*.018f,.035f,16);
        lozenge(m,brushed,p+Z*.014f,{.032f,.032f,.021f});
        lozenge(m,white,p+Z*.027f,{.025f,.025f,.017f});
    }
    ribbon(m,white,1,.028f,14,[=](float u,float v){
        return Vec2{side*(.411f+.346f*u),.517f+.011f*u+.015f*v};
    },side<0);
    ribbon(m,white,1,.028f,4,[=](float u,float v){
        return Vec2{side*(.757f-.054f*u+.012f*v),.532f-.071f*u};
    },side<0);
}

void nose(Mesh& m) {
    // Inverted trapezoid central grille with crossed fins, brake ducts and lip.
    ribbon(m,seal,1,.009f,24,[](float u,float v) {
        return Vec2{(u*2-1)*(.46f-.109f*v),.190f+.277f*v};
    });
    for (float side : {-1.f,1.f}) {
        lights(m,side);
        ribbon(m,black,1,.008f,12,[=](float u,float v) {
            return Vec2{side*lerp(.503f+.049f*v,.806f+.029f*v,u),.206f+.192f*v-.013f*u};
        },side<0);
        for (int j=0;j<3;++j) {
            ribbon(m,brushed,1,.019f,9,[=](float u,float v) {
                return Vec2{side*(.558f+.246f*u),.246f+.050f*j+.010f*v-.016f*u};
            },side<0);
        }
        cable(m,seal,.0036f,19,[=](float u) {
            return centre(lerp(1.060f,2.184f,u),side*(.963f-.152f*u))+Y*.001f;
        });
        for (int j=0;j<3;++j) {
            patch(m,black,7,3,[=](float u,float v){
                return centre(1.365f+j*.106f+.064f*v-.072f*u,side*(.393f+.317f*u))+Y*.003f;
            },side>0);
        }
        for (int i=0;i<17;++i) {
            float x=.0262f*i;
            float d=std::min(1.f,(.455f-x)/.115f);
            Vec3 a=face(1,side*x,.193f,.015f), b=face(1,side*(x-.188f*d),.193f+.269f*d,.015f);
            rod(m,carbon,a,b,.004f,4);
            rod(m,carbon,{a.x,.465f,a.z},face(1,side*(x*.72f),.193f,.016f),.004f,4);
        }
    }
    insignia(m,{0,.514f,2.256f},.88f);
    patch(m,carbon,32,1,[](float u,float v) {
        float x=u*2-1;
        return face(1,x*(.864f+.041f*v),.149f-.021f*v,.046f*v);
    });
    patch(m,carbon,32,1,[](float u,float v) {
        return face(1,(2*u-1)*.905f,.103f+.026f*v,.046f);
    });
}

void cockpit(Mesh& m) {
    // A package shelf stops the view through the back window at the seats.
    block(m,cabin,{0,.780f,-1.167f},{.651f,.026f,.468f},-.052f);
    block(m,cabin,{0,.501f,-.767f},{.691f,.273f,.044f},.091f);
    block(m,black,{0,.311f,0},{.742f,.117f,.9f});
    block(m,carbon,{0,.485f,0},{.105f,.098f,.53f});
    for (float side : {-1.f,1.f}) {
        float x=side*.382f;
        block(m,cabin,{.710f*side,.598f,.050f},{.053f,.172f,.797f});
        lozenge(m,leather,{x,.450f,-.138f},{.246f,.071f,.301f},.051f);
        lozenge(m,black,{x,.749f,-.425f},{.241f,.354f,.094f},.229f);
        lozenge(m,leather,{x,.741f,-.372f},{.201f,.312f,.075f},.229f);
        lozenge(m,leather,{x,side<0?.984f:1.05f,-.501f},{.146f,.128f,.080f},.234f);
        for (float s : {-1.f,1.f}) {
            lozenge(m,leather,{x+.189f*s,.764f,-.34f},{.059f,.237f,.108f},.241f);
            cable(m,stitching,.005f,10,[=](float t) {
                return Vec3{x+s*(.185f-.068f*ease(t)),.628f+.401f*t,
                            -.475f-.082f*t+.044f*t*t};
            });
        }
    }
    block(m,cabin,{0,.667f,.726f},{.699f,.094f,.197f},.044f);
    block(m,brushed,{0,.704f,.524f},{.641f,.010f,.012f});
    block(m,black,{.035f,.653f,.45f},{.139f,.083f,.015f},.234f);
    block(m,{0x38556d,Plastic},{.035f,.653f,.437f},{.132f,.078f,.005f},.234f);
    lozenge(m,black,{-.381f,.772f,.657f},{.224f,.094f,.160f});
    for (float x : {-.464f,-.305f}) {
        lozenge(m,carbon,{x,.754f,.512f},{.074f,.074f,.012f});
        rod(m,running,{x,.754f,.492f},{x-.031f,.788f,.492f},.003f);
    }
    Vec3 wheel={-.384f,.727f,.338f};
    rod(m,cabin,wheel,wheel+Vec3{0,-.077f,.268f},.048f);
    auto grip=[=](float t) {
        float a=t*tau;
        return wheel+Vec3{.171f*cosf(a),.155f*sinf(a),.066f*sinf(a)};
    };
    cable(m,leather,.017f,28,grip,7);
    for (float t : {0.f,.5f,.75f}) rod(m,brushed,wheel,grip(t),.014f);
    lozenge(m,black,wheel,{.078f,.064f,.036f});
    block(m,black,{0,1.128f,.346f},{.121f,.031f,.016f});
    rod(m,black,{0,1.128f,.346f},{0,1.199f,.346f},.011f);
}

// The driver's reference point is the helmet centre. Each car places its
// steering column and seat relative to this point to keep the gloves on the rim.
void driver(Mesh& m,Vec3 p,unsigned colour) {
    const Finish shell{0xf6f1e7,Paint},accent{colour,Paint},suit{0x242934,Plastic};
    lozenge(m,suit,p-Vec3{0,.328f,-.064f},{.190f,.216f,.093f},.23f);
    for (float side : {-1.f,1.f}) {
        Vec3 shoulderPt=p+Vec3{side*.162f,-.248f,.054f};
        Vec3 elbow=p+Vec3{side*.232f,-.422f,.282f};
        Vec3 glove=p+Vec3{side*.166f,-.333f,.560f};
        rod(m,suit,shoulderPt,elbow,.063f,8);
        rod(m,suit,elbow,glove,.052f,8);
        lozenge(m,suit,elbow,{.058f,.058f,.058f});
        lozenge(m,accent,glove,{.039f,.067f,.044f},-.24f);
        rod(m,accent,shoulderPt-Vec3{side*.069f,-.049f,.059f},
            p+Vec3{side*.082f,-.452f,.168f},.019f,6);
    }
    lozenge(m,black,p-Y*.128f,{.105f,.052f,.102f});
    lozenge(m,shell,p,{.133f,.143f,.156f});
    lozenge(m,shell,p+Vec3{0,-.06f,.077f},{.117f,.065f,.100f},.25f);
    // Smoked visor, coloured brow and twin bands wrapping around the nape.
    auto band=[&](Finish mat,float a,float b,float w,float e) {
        patch(m,mat,20,3,[&](float u,float v) {
            float t=(2*u-1)*pi*w,h=lerp(a,b,v),r=cosf(h);
            return p+Vec3{(.133f+e)*r*sinf(t),(.143f+e)*sinf(h),(.156f+e)*r*cosf(t)};
        });
    };
    band(accent,.256f,.543f,1,.004f);
    band(carbon,.112f,.208f,1,.004f);
    band(black,-.236f,.361f,.527f,.007f);
    band({0x385169,Chrome},-.149f,.283f,.474f,.010f);
}

Vec3 radial(float x,float r,float a) { return {x,r*cosf(a),r*sinf(a)}; }
void lathe(Mesh& dst,Finish f,std::initializer_list<Vec2> profile,int resolution=56) {
    auto a=profile.begin();
    for (auto b=a+1;b!=profile.end();a=b++) {
        patch(dst,f,resolution,1,[=](float u,float v) {
            return radial(lerp(a->x,b->x,v),lerp(a->y,b->y,v),u*tau);
        });
    }
}
void axleCap(Mesh& m,Finish f,Vec3 p,float r,int n) {
    for (int i=0;i<n;++i) {
        float a=tau*float(i)/float(n), b=tau*float(i+1)/float(n);
        m.tri(p,p+radial(0,r,a),p+radial(0,r,b),rgb(f.tint),f.kind);
    }
}

void rollingAssembly(Mesh& wheel,Mesh& caliper,int id) {
    // 255 mm asymmetric tyre with four recessed channels and shoulder cuts.
    int resolution=id?36:56;
    lathe(wheel,sidewall,{{-.107f,.242f},{-.119f,.25f},{-.127f,.278f},{-.124f,.302f},
                           {-.113f,.322f},{-.098f,.334f}},resolution);
    if (id) {
        lathe(wheel,tread,{{-.098f,.334f},{-.056f,.34f},{-.049f,.333f},{-.042f,.34f},
            {.042f,.34f},{.049f,.333f},{.056f,.34f},{.098f,.334f}},resolution);
    } else lathe(wheel,tread,{{-.098f,.334f},{-.076f,.338f},{-.066f,.339f},
        {-.064f,.332f},{-.057f,.332f},{-.056f,.339f},{-.027f,.34f},
        {-.025f,.333f},{-.018f,.333f},{-.017f,.34f},{.017f,.34f},
        {.018f,.333f},{.025f,.333f},{.027f,.34f},{.056f,.339f},
        {.057f,.332f},{.064f,.332f},{.066f,.339f},{.076f,.338f},{.098f,.334f}});
    lathe(wheel,sidewall,{{.098f,.334f},{.113f,.322f},{.124f,.302f},{.127f,.278f},
                           {.119f,.25f},{.107f,.242f}},resolution);
    if (!id) for (float r : {.258f,.289f,.295f})
        lathe(wheel,tread,{{.123f,r+.004f},{.1275f,r+.002f},{.123f,r}});
    int count=id?32:60;
    for (int i=0;i<count;++i) {
        float a=float(i)*tau/float(count);
        for (float s : {-1.f,1.f}) {
            auto b=radial(s*.065f,.3397f,a), c=radial(s*.118f,.315f,a+.065f);
            Vec3 h=radial(0,.002f,a+.5f*pi);
            wheel.quad(b-h,c-h,c+h,b+h,rgb(0x0e1012),Rubber);
            wheel.quad(b-h,radial(s*.098f,.335f,a+.04f)-h,
                       radial(s*.098f,.335f,a+.04f)+h,b+h,rgb(0x101213),Rubber);
        }
        if (i%10<7) {
            float w=i%3?.016f:.042f;
            wheel.quad(radial(.1276f,.270f,a),radial(.1276f,.285f,a+.027f),
                radial(.1276f,.285f,a+.027f+w),radial(.1276f,.27f,a+w),rgb(0x363639),Rubber);
        }
    }
    // A rotating barrel, rim and vented rotor. The caliper stays on the upright.
    lathe(wheel,basalt,{{.112f,.234f},{.105f,.222f},{-.104f,.222f},{-.109f,.241f},
        {-.108f,.25f},{.11f,.25f}},resolution);
    lathe(wheel,id==1?basalt:alloy,{{.114f,.253f},{.118f,.250f},{.116f,.241f},{.111f,.234f}},resolution);
    lathe(wheel,{0x998e86,Disc},{{.031f,.092f},{.031f,.19f},{.052f,.19f},{.052f,.094f}},resolution);
    lathe(wheel,brushed,{{.042f,.093f},{.066f,.093f},{.066f,.02f}},32);
    for (int i=0;i<24;++i) for (int j=0;j<(id?1:3);++j) {
        auto p=radial(.0525f,.129f+.023f*float(j),float(i)*tau/24+.046f*float(j));
        axleCap(wheel,seal,p,.0042f,6);
    }
    for (int i=0;i<5;++i) {
        float a=float(i)*tau/5;
        if (!id) for (float sign : {-1.f,1.f}) {
            auto spoke=[=](float r) {
                return radial(.092f+.022f*r,.042f+.189f*r,a+sign*(.09f+.142f*r));
            };
            Vec3 p=spoke(0),q=spoke(1),h=radial(0,.012f,a+pi*.5f), d=X*.021f;
            wheel.quad(p-h,q-h,q+h,p+h,rgb(0xdcd6cb),Chrome);
            for (float w : {-1.f,1.f}) {
                Vec3 t=h*w;
                wheel.quad(p+t,p+1.35f*t-d,q+1.35f*t-d,q+t,rgb(0x474648),Metal);
            }
        }
        Vec3 hub=radial(.106f,.039f,a+.44f);
        rod(wheel,alloy,hub-X*.01f,hub,.0078f,6);
        axleCap(wheel,alloy,hub,.0078f,6);
    }
    if (id) {
        // Swept graphite turbine, silver wire spokes, and six white rally blades.
        int n=id==1?7:id==2?18:6;
        Finish faceFinish=id==1?Finish{0x5c636b,Metal}:id==2?alloy:Finish{0xece9df,Paint};
        for (int i=0;i<n;++i) {
            float a=float(i)*tau/float(n);
            auto blade=[&](float t,float side,float d) {
                float sweep=id==1?.46f*t*t:id==2?.048f*t*(i%2?1.f:-1.f):.04f*t;
                float width=id==1?.010f+.024f*t:id==2?.006f+.003f*t:.019f+.013f*t;
                return radial(.092f+.022f*sinf(t*1.86f)-d,.048f+.183f*t,a+sweep)
                     + radial(0,side*width,a+sweep+.5f*pi);
            };
            patch(wheel,faceFinish,4,1,[&](float u,float v){return blade(u,2*v-1,0);});
            for(float side : {-1.f,1.f})
                patch(wheel,basalt,4,1,[&](float u,float v){return blade(u,side,.016f*v);},side>0);
            if (id==1) patch(wheel,alloy,4,1,[&](float u,float v) {
                return blade(u,.74f+.26f*v,-.001f);
            });
        }
    }
    lathe(wheel,brushed,{{.069f,.056f},{.096f,.056f},{.101f,.049f},{.101f,.026f}},32);
    axleCap(wheel,black,{.103f,0,0},.027f,24);
    axleCap(wheel,stitching,{.104f,0,0},.014f,3);
    // Non-rotating caliper. Its outermost edge clears the spokes by 6 mm.
    auto line=[](float s){return -.5f*pi+.37f*(2*s-1);};
    const Finish ceramic{id==1?0xf9ac24u:id==2?0xc41522u:0xe43614u,Paint};
    patch(caliper,ceramic,12,4,[=](float u,float v) {
        return radial(.070f+.003f*sinf(pi*v),.208f-.058f*v,line(u));
    });
    for (float r : {.150f,.208f})
        patch(caliper,ceramic,12,1,[=](float u,float v) {
            return radial(.012f+.058f*v,r,line(u));
        },r<.18f);
    block(caliper,ceramic,{.037f,0,-.17f},{.026f,.069f,.022f});
    for (int j : {-1,0,1})
        block(caliper,alloy,{.074f,.014f*j,-.179f},{.001f,.003f,.012f},-.22f);
}
} // namespace

void buildCar(Mesh& body,Mesh& glass,Mesh& wheel,Mesh& caliper) {
    skin(body,glass);
    rear(body);
    for (float side : {-1.f,1.f}) doors(body,side);
    nose(body);
    cockpit(body);
    driver(body,{-.384f,1.097f,-.222f},lacquer.tint);
    rollingAssembly(wheel,caliper,0);
}

// Shared by the separately lofted rival bodies. Their seat heights, wheel
// designs and the finish on each helmet follow the corresponding model.
void addDriverAndWheels(int id,Vec3 helmet,unsigned paint,Mesh& body,Mesh& wheel,Mesh& caliper) {
    driver(body,helmet,paint);
    rollingAssembly(wheel,caliper,id);
}
} // namespace astra
