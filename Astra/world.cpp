#include "track.h"
#include "mesh.h"
#include <algorithm>
#include <cmath>

namespace astra {
namespace {
constexpr Vec3 up{0,1,0};
constexpr Vec3 white=rgb(0xebe8dc), amber=rgb(0xff9d20), orange=rgb(0xef4825),
    ink=rgb(0x172731), teal=rgb(0x168785), steel=rgb(0xadb4b5), stone=rgb(0xb4afa0);
struct Rng {
    uint32_t seed;
    float rnd(float lo=0,float hi=1) {
        seed=1664525u*seed+1013904223u;
        return lerp(lo,hi,float(seed>>8)/16777216.f);
    }
};
Mesh& part(World& w,float farDist=10000,bool shadow=true,float nearDist=0) {
    w.emplace_back();
    auto& c=w.back();
    c.nearDist=nearDist;
    c.farDist=farDist;
    c.shadow=shadow;
    return c.mesh;
}
Vec3 offset(const Road& a,float x,float y,float z=0) {
    return a.p+a.r*x+a.u*y+a.f*z;
}
void block(Mesh& m,const Road& a,float x,float y,float z,Vec3 h,Vec3 col,Mat mat=Matte) {
    m.box(offset(a,x,y,z),h,col,mat,a.r,a.u,a.f);
}
void roadLine(Mesh& m,const Road& a,const Road& b,float x0,float x1,Vec3 col,float y=.005f,Mat mat=PaintLine) {
    if(x1<x0) std::swap(x0,x1);
    if(mat==PaintLine)mat=Stripe;
    if(mat==Asphalt||mat==Stripe) {
        auto add=[&](const Road& r,float x) {
            return m.add({Track::point(r,x)+r.u*y,r.u,col,mat,{x,r.s}});
        };
        auto k=add(a,x0); add(b,x0);add(b,x1);add(a,x1);
        m.tri(k,k+1,k+2); m.tri(k,k+2,k+3);
        return;
    }
    m.quad(Track::point(a,x0)+a.u*y,Track::point(b,x0)+b.u*y,Track::point(b,x1)+b.u*y,
        Track::point(a,x1)+a.u*y,col,mat,{a.s,x0},{b.s,x1});
}
void roadSurface(Mesh& m,const Road& a,const Road& b,int i) {
    for(int j=0;j<8;j++) {
        float l=Track::x[j],r=Track::x[j+1];
        Vec3 col=rgb(0x535455);
        Mat mat=Asphalt;
        switch(Track::surface(a,(l+r)*.5f)) {
        case Surface::Gravel: mat=Dirt; col=rgb(0xae9676);break;
        case Surface::Grass: mat=Grass; col=rgb(0x818343);break;
        case Surface::Curb: mat=PaintLine;col=i%2==0?orange:white;break;
        case Surface::Wet: mat=WetRoad;break;
        default: break;
        }
        if(mat==Asphalt && (Track::wetSection(a.s)||Track::wetSection(b.s)))mat=WetRoad;
        // UV is measured from the road axis and the timing line, in metres.
        Vec3 slope=normalize(cross(a.f,Track::point(a,r)-Track::point(a,l)));
        Vec3 slopeB=normalize(cross(b.f,Track::point(b,r)-Track::point(b,l)));
        auto add=[&](const Road& row,Vec3 normal,float x) {
            float ao=1-.31f*clamp((fabsf(x)-6)*.65f,0,1);
            Vec3 tint=col*ao;
            return m.add({Track::point(row,x),normal,tint,mat,{x,row.s}});
        };
        auto k=add(a,slope,l);
        add(b,slopeB,l);add(b,slopeB,r);add(a,slope,r);
        m.tri(k,k+1,k+2); m.tri(k,k+2,k+3);
    }
    for(float side:{1.f,-1.f}) {
        roadLine(m,a,b,side*5.03f,side*5.2f,white);
        if (i%7<=2 && a.s>4 && a.s<2650) roadLine(m,a,b,side*.02f,side*.108f,white);
        if (Track::kerb(a)>.35f) roadLine(m,a,b,side*5.34f,side*5.6f,
            (i%2==0?orange:white)*.64f,.006f);
        // Outer verge doubles as a retaining wall, with a skirt below the terrain.
        float x=side*Track::wall;
        Vec3 c=Track::point(a,x),d=Track::point(b,x);
        Vec3 e=c+a.r*(side*2)-up*.32f,f=d+b.r*(side*2)-up*.32f;
        m.quad(c,d,f,e,rgb(0x84795c),Dirt);
        m.quad(e,f,f-up*13,e-up*13,rgb(0xa79d89),Stone);
    }
}
void rails(Mesh& m,const Road& a,const Road& b,int i,float side) {
    float x=side*Track::wall;
    auto edge=[&](float dx,float lo,float dx2,float hi,Vec3 col, Mat mat) {
        auto s=[&](const Road& r,float ex,float y){return offset(r,x+side*ex,y);};
        m.quad(s(a,dx,lo),s(b,dx,lo),s(b,dx2,hi),s(a,dx2,hi),
            col,mat,{a.s,lo},{b.s,hi});
    };
    bool concrete=Track::concrete(a);
    if (concrete) {
        edge(0,-.09f,.09f,.32f,stone*.72f,Stone);
        edge(.09f,.32f,.16f,.86f,stone,Stone);
        edge(.16f,.86f,.5f,.86f,white,Stone);
        edge(.142f,.77f,.152f,.86f,i%6<3?orange:white,PaintLine);
        if(i%3==0) {
            Vec3 p=offset(a,x,-.06f),q=offset(a,x+side*.082f,.31f),r=offset(a,x+side*.15f,.86f);
            Vec3 seam=a.f*.012f;
            m.quad(p-seam,p+seam,q+seam,q-seam,stone*.48f);
            m.quad(q-seam,q+seam,r+seam,r-seam,stone*.53f);
            block(m,a,x+side*.11f,.568f,.19f,{.02f,.049f,.073f},ink,Metal);
            block(m,a,x+side*.087f,.568f,.19f,{.007f,.029f,.056f},steel,Metal);
        }
    } else {
        Vec3 c=rgb(0xa5aaa8);
        edge(.07f,.38f,0,.47f,c*.7f,Metal);
        edge(0,.47f,.076f,.55f,c*1.1f,Metal);
        edge(.076f,.55f,0,.63f,c*.8f,Metal);
        edge(0,.63f,.07f,.71f,c*1.3f,Metal);
        if(i%3==0) {
            block(m,a,x+side*.135f,.32f,0,{.068f,.42f,.085f},steel*.7f,Metal);
            for(float y:{.47f,.63f}) {
                Vec3 p=offset(a,x-side*.005f,y);
                Vec3 u=a.u*.026f,f=a.f*.026f;
                m.quad(p-u-f,p+u-f,p+u+f,p-u+f,ink,Metal);
            }
        }
    }
    if(i%8==0 && !concrete) {
        block(m,a,x+side*.15f,.79f,0,{.056f,.13f,.043f},ink,Plastic);
        block(m,a,x+side*.15f,.835f,-.044f,{.045f,.055f,.006f},side>0?orange:white,Lamp);
    }
    if (side<0 && (a.s>2700||a.s<104|| (a.s>1120 && a.s<1280))) {
        edge(.52f,.5f,.52f,3.8f,ink,Net);
        if (i%3==0) block(m,a,x+side*.52f,1.9f,0,{.047f,1.97f,.04f},steel,Metal);
    }
}
void gallery(Mesh& m,const Road& a,const Road& b,int i) {
    auto panel=[&](float x,float y,float x2,float y2,Vec3 col,Mat mat=Wall) {
        m.quad(offset(a,x,y),offset(b,x,y),offset(b,x2,y2),offset(a,x2,y2),col,mat);
    };
    panel(-8,-.25f,-8,4.4f,stone);
    panel(-8,4.4f,-7,5.25f,stone*.7f);
    panel(-7.968f,.93f,-7.968f,1.23f,amber,PaintLine);
    panel(-7,5.25f,8.5f,5.25f,stone*.6f);
    panel(8.5f,5.25f,8.5f,6,stone);
    panel(8.5f,6,-8.5f,6,stone);
    panel(-8.5f,6,-8.5f,-3,stone);
    panel(7.7f,4.65f,7.7f,5.3f,stone*.8f);
    panel(7.7f,4.65f,8.4f,4.65f,stone);
    for(float sign:{-1.f,1.f}) {
        if(i%5==0) {
            block(m,a,8.07f*sign,2.1f,0,{.34f,3.2f,.34f},stone);
            block(m,a,5*sign,5.08f,0,{.17f,.065f,1},rgb(0xffcd86),LampWhite);
            block(m,a,7.71f*sign,2.1f,0,{.12f,.29f,.07f},rgb(0x32ffa2),Lamp);
            block(m,a,0,5.12f,0,{8,.12f,.31f},steel*.63f,Metal);
        }
        panel(sign*4.8f,5.16f,sign*5.2f,5.16f,ink,Metal);
    }
    if (a.s<1592 || b.s>1710) {
        block(m,a,0,5.48f,0,{8.55f,.58f,.57f},stone);
        block(m,a,0,5.5f,-.58f,{7.55f,.25f,.01f},ink);
        for(int j=-7;j<=7;++j) block(m,a,float(j),5.5f,-.6f,{.24f,.24f,.015f},amber);
    }
}
void arch(Mesh& m,const Track& t) {
    auto a=t.at(5.5f);
    for(float s:{-1.f,1.f}) {
        block(m,a,s*8.15f,2.7f,0,{.52f,3.5f,.77f},ink,Metal);
        block(m,a,s*8.15f,2.1f,0,{.54f,1.35f,.805f},orange);
        block(m,a,s*7.61f,3.06f,0,{.025f,2.21f,.31f},rgb(0xffd998),LampWhite);
        for(int i=0;i<5;i++) {
            block(m,a,s*8.15f,4.f+i*.22f,-.79f,{.39f,.055f,.018f},white,LampWhite);
        }
    }
    block(m,a,0,5.63f,0,{8.68f,.84f,.78f},ink,Metal);
    block(m,a,0,6.47f,0,{8.68f,.046f,.8f},orange);
    block(m,a,0,4.79f,0,{7.65f,.041f,.83f},rgb(0x474e51),Metal);
    for(float s:{-.58f,.05f,.58f}) block(m,a,0,4.72f,s,{7.5f,.026f,.069f},rgb(0xfdeac3),Lamp);
    // Custom slanted single-line lettering on the timing gantry.
    auto stripe=[&](float x,float y,float u,float v,float w,Vec3 col,Mat mat) {
        Vec3 p=offset(a,x+.19f*y,5.1f+y,-.8f),q=offset(a,u+.19f*v,5.1f+v,-.8f);
        Vec3 axis=normalize(q-p),across=normalize(cross(axis,a.f));
        m.box((p+q)*.5f,{w,length(q-p)*.5f+.027f,.021f},col,mat,across,axis,a.f);
    };
    for(float s:{-1.f,1.f}) {
        for(int j=0;j<5;j++) {
            float x=s*(4.4f+.78f*j);
            stripe(x,0,x+.27f,1.03f,.25f,j==0?orange:j==1?white:teal,Matte);
        }
    }
    auto line=[&](float x,float y,float u,float v) {stripe(x,y,u,v,.097f,white,Lamp);};
    for(float x:{-3.57f,2.09f}) {
        line(x,0,x+.53f,1);line(x+.53f,1,x+1.12f,0);line(x+.29f,.33f,x+.84f,.33f);
    }
    line(-2.04f,1,-1.07f,1);line(-2.04f,1,-2.04f,.5f);line(-2.04f,.5f,-1.07f,.5f);
    line(-1.07f,.5f,-1.07f,0);line(-1.07f,0,-2.04f,0);
    line(-.72f,1,.43f,1);line(-.15f,1,-.15f,0);
    line(.76f,0,.76f,1);line(.76f,1,1.72f,1);line(1.72f,1,1.72f,.55f);
    line(.76f,.55f,1.72f,.55f);line(1.21f,.55f,1.81f,0);
    for(int j=0;j<3;j++) {
        auto p=t.at(-.63f+.42f*j), q=t.at(-.21f+.42f*j);
        for(int k=-12;k<12;k++) roadLine(m,p,q,k*.42f,(k+1)*.42f,((j+k)&1)?white:ink,.012f);
    }
    for(int i=0;i<17;i++) {
        float s=-1.87f-i*6.6f;
        float x=i==0?0:((i%2)?2.4f:-2.4f);
        roadLine(m,t.at(s-.123f),t.at(s),x-1.42f,x+1.42f,white,.014f);
        for(float side:{-1.f,1.f}) roadLine(m,t.at(s-1.45f),t.at(s),x+1.33f*side,x+1.42f*side,white,.012f);
    }
}

// Conformal road dressing uses the same banked profile as wheel contacts.
void wear(Mesh& m,const Track& t,const Road& a,int i,Rng& rng) {
    if(a.s<4 || a.s>t.length-9 || a.gallery) return;
    float dir=rng.rnd()<.5f?1.f:-1.f;
    if(i%18==0) {
        float s=a.s, x=dir*6.38f;
        roadLine(m,a,t.at(s+.92f),x-.226f,x+.226f,ink,.007f,Metal);
        for(int j=0;j<=9;j++) {
            float start=s+j*.097f;
            roadLine(m,t.at(start),t.at(start+.035f),x-.204f,x+.204f,steel*.64f,.011f,Metal);
        }
    }
    if(i%9==2) {
        float left=dir*rng.rnd(1.1f,4.6f),s=a.s;
        Vec3 prev{},edge{};
        int n=int(rng.rnd(6,16));
        float slope=rng.rnd(-.19f,.17f);
        for(int j=0;j<n;j++) {
            Road r=t.at(s);
            Vec3 p=Track::point(r,left)+r.u*.004f;
            Vec3 p2=p+r.r*rng.rnd(.011f,.039f);
            if(j) m.quad(prev,p,p2,edge,rgb(0x2d3031),Rubber);
            prev=p;
            edge=p2;
            s+=rng.rnd(.055f,.34f);
            left=clamp(left+slope+rng.rnd(-.14f,.14f),-4.9f,4.9f);
        }
    }
    if(i%21==6) {
        float x=dir*rng.rnd(1.33f,4.12f);
        float w=rng.rnd(.2f,.86f);
        float s=a.s;
        Vec3 paint=rgb(0x535455)*rng.rnd(.72f,.89f);
        int n=int(rng.rnd(3,10));
        for(int j=0;j<n;++j) {
            auto left=t.at(s),right=t.at(s+.41f);
            roadLine(m,left,right,x-w,x+w,paint,.0035f,Asphalt);
            s+=.41f;
        }
    }
    // Narrow clumps of dry grass on the verge.
    for(float side:{-1.f,1.f}) {
        if(Track::surface(a,6.8f*side)!=Surface::Grass) continue;
        float w=side*rng.rnd(6.23f,7.53f);
        Vec3 base=Track::point(a,w);
        Rng blades{uint32_t(a.s*4317)+uint32_t(side+1)};
        for(int k=0;k<23;++k) {
            Vec3 p=base+a.f*blades.rnd(-.64f,.64f)+a.r*blades.rnd(-.14f,.14f)-a.u*.018f;
            Vec3 d=(a.r+a.f*blades.rnd(-1,1))*blades.rnd(.006f,.015f);
            Vec3 q=p+up*blades.rnd(.073f,.26f)+a.r*blades.rnd(-.13f,.13f)+a.f*.09f;
            Vec3 tint=lerp(rgb(0x647338),rgb(0xd3c776),blades.rnd());
            auto idx=m.add({p-d,a.u,tint*.42f,Leaf});
            m.add({q,normalize(a.u+a.f*.49f),tint,Leaf});m.add({p+d,a.u,tint*.56f,Leaf});
            m.tri(idx,idx+1,idx+2);
        }
    }
}

void chevron(Mesh& m,Road a,float side) {
    float x=side*8.46f;
    // Face every panel slightly upstream to keep it legible in a tight bend.
    Vec3 center=offset(a,x,1.81f);
    Vec3 normal=normalize(a.f+a.r*(side*.33f));
    Vec3 right=cross(a.u,normal);
    block(m,a,x,.71f,.095f,{.055f,1.16f,.046f},steel,Metal);
    m.box(center,{.82f,.645f,.057f},white,Metal,right,a.u,normal);
    m.box(center-normal*.067f,{.79f,.615f,.018f},ink,Matte,right,a.u,normal);
    auto v=[&](float dx,float dy){return center+right*(dx*side)+a.u*dy-normal*.125f;};
    for(float p:{-.36f,.32f})for(float s:{-1.f,1.f})
        m.quad(v(p-.29f,0),v(p+.06f,.535f*s),v(p+.36f,.535f*s),v(p+.01f,0),amber);
}
void marker(Mesh& m,const Road& a,int dist) {
    float x=9.18f;
    for(float side:{-1.f,1.f}) block(m,a,x+side*.85f,.84f,0,{.059f,1.5f,.06f},steel,Metal);
    block(m,a,x,2.26f,0,{1.45f,.86f,.07f},white);
    block(m,a,x,2.26f,-.076f,{1.4f,.81f,.018f},ink);
    block(m,a,x,1.58f,-.099f,{1.39f,.128f,.01f},dist==50?orange:amber);
    auto digit=[&](float dx,int value) {
        int mask=value==0?0x3f:value==5?0x6d:0x06;
        auto bar=[&](int bit,float fx,float fy,bool horizontal) {
            if(!(mask&bit)) return;
            Vec3 h=horizontal?Vec3{.31f,.066f,.01f}:Vec3{.066f,.25f,.01f};
            block(m,a,x+dx+fx,2.38f+fy,-.139f,h,white);
        };
        bar(1,0,.49f,true);bar(2,.25f,.245f,false);bar(4,.25f,-.245f,false);
        bar(8,0,-.49f,true);bar(16,-.25f,-.245f,false);bar(32,-.25f,.245f,false);bar(64,0,0,true);
    };
    if(dist>=100) digit(-1.04f,1);
    digit(dist>=100?-.08f:-.41f,dist==100?0:5);
    digit(dist>=100?.82f:.49f,0);
}
void warning(Mesh& m,const Road& a,float dir) {
    float x=8.85f;
    block(m,a,x,1.05f,.095f,{.051f,1.8f,.05f},steel,Metal);
    auto v=[&](float dx,float dy,float z=0.f){return offset(a,x+dx*dir,2.38f+dy,z);};
    m.tri(v(-1.04f,-.58f),v(1.04f,-.58f),v(0,1.2f),orange);
    m.tri(v(-.81f,-.44f,-.035f),v(.81f,-.44f,-.035f),v(0,.94f,-.035f),white);
    auto stroke=[&](float x1,float y1,float x2,float y2){
        Vec3 p=v(x1,y1,-.07f),q=v(x2,y2,-.07f);
        Vec3 d=normalize(cross(a.f,q-p))*.081f;
        m.quad(p-d,p+d,q+d,q-d,ink);
    };
    stroke(-.15f,-.32f,-.15f,.11f);
    stroke(-.18f,.05f,.18f,.29f);
    m.tri(v(.065f,.415f,-.07f),v(.29f,.358f,-.07f),v(.19f,.113f,-.07f),ink);
}
void lamp(Mesh& m,const Road& a,float side) {
    auto p=[&](float x,float y){return offset(a,side*x,y);};
    m.rod(p(8.95f,-2),p(8.95f,6.51f),.087f,steel*.66f,Metal,8);
    m.rod(p(8.95f,6.5f),p(8.17f,7.21f),.076f,steel*.66f,Metal);
    m.rod(p(8.17f,7.21f),p(5.62f,7.6f),.069f,steel*.66f,Metal);
    block(m,a,5.48f*side,7.6f,0,{.47f,.088f,.211f},ink,Metal);
    block(m,a,5.48f*side,7.5f,0,{.45f,.018f,.19f},rgb(0xffe6af),LampWhite);
}
void wires(Mesh& m,const Track& t,const Road& a) {
    float x=-11.66f;
    auto pole=[&](const Road& r){return offset(r,x,0);};
    Vec3 p=pole(a);
    m.rod(p-up*4,p+up*10,.12f,rgb(0x726252),Wood,7);
    m.box(p+up*9.43f,{1.44f,.088f,.095f},steel*.6f,Metal,a.r,up,a.f);
    auto b=t.at(a.s+24*t.spacing);
    if((a.s<1540&&b.s>=1540) || b.gallery) return;
    for(float dx:{-1.09f,1.09f}) {
        Vec3 c=p+a.r*dx+up*9.75f,e=pole(b)+b.r*dx+up*9.75f;
        m.rod(c-up*.35f,c,.084f,rgb(0x625448),Stone);
        Vec3 from=c;
        for(int j=1;j<=6;j++) {
            float q=j/6.f;
            Vec3 to=lerp(c,e,q)-up*(q*(1-q)*4);
            m.rod(from,to,.019f,ink,Plastic,3);
            from=to;
        }
    }
}
void flag(Mesh& m,const Road& a,float side,int j) {
    float x=side*8.94f;
    block(m,a,x,2.1f,0,{.043f,3.54f,.055f},ink,Metal);
    auto point=[&](float y,float u) {
        return offset(a,x+side*u*.78f,y,u*.71f+sinf(.7f*y+j)*.11f*u);
    };
    for(int k=0;k<18;k++) {
        float y=1.6f+k*.218f;
        float w=k>=15?1-(k-15)*.22f:1;
        float w2=k>=14?1-(k-14)*.22f:1;
        Vec3 col=j%2==0?orange:teal;
        if(k==8 || k==10 || k==12) col=white;
        m.quad(point(y,0),point(y+.218f,0),point(y+.218f,w2),point(y,w),col);
    }
}
void roadside(Mesh& m,const Track& t,int i) {
    const Road& a=t.rows[i];
    if(a.gallery) return;
    bool sharp=fabsf(a.s-t.hairpin)<54;
    if(sharp?i%9==0:i%18==4) {
        if(fabsf(a.curvature)>.0044f && (a.s<1060||a.s>1170))
            chevron(m,a,a.curvature>0?-1.f:1.f);
    }
    if(i%24==0 && i+24<int(t.rows.size()) && (a.s<1540||a.s>1720)) wires(m,t,a);
    if(i%21==12 && (a.s<327 || a.s>2330 || (a.s>736 && a.s<903) || (a.s>1300 && a.s<1560)))
        lamp(m,a,i%2==0?-1.f:1.f);
    if((a.s<70||a.s>2710) && i%10==0) {
        flag(m,a,-1.f,i/10);
        flag(m,a,1.f,i/10);
    }
}

float wave(float x,float z) {
    return .52f*sinf(.081f*x-.033f*z)*cosf(.078f*z+.047f*x)
        + .28f*sinf(.175f*x+.101f*z)+.2f*cosf(.513f*z-.225f*x);
}
struct Land {
    Vec3 p;
    Vec3 color;
    float dist;
    float s;
};
Land ground(const Track& t,Rng& rng,float x,float z) {
    Vec3 p{x,0,z};
    const Road& r=t.rows[t.nearest(p)];
    float d=hypotf(p.x-r.p.x,p.z-r.p.z);
    bool inner=dot(p-r.p,r.r)<0;
    float w=wave(x,z);
    float h=r.p.y+(inner?-1.f:1.f)*r.r.y*std::min(d,9.f)-1.35f;
    if (inner) {
        float rise=std::max(0.f,d-11.4f);
        float cliff=.56f+.23f*sinf(r.s*.079f)+.23f*sinf(r.s*.014f)+.28f*w;
        h+=rise*cliff;
        float inland=63.f+18.f*sinf(z*.023f)*cosf(x*.018f)+24.f*w+12.f*sinf(x*.041f+.044f*z);
        float mix=clamp((d-19)/22,0,1);
        h=lerp(h,inland,mix*mix*(3-2*mix));
    } else {
        float slope=.77f+.21f*sinf(.032f*r.s)+.22f*w;
        h-=slope*std::max(d-10.f,0.f);
        h=std::min(h,100.f-d);
    }
    p.y=h;
    Vec3 grass=lerp(rgb(0x5c6838),rgb(0xabb063),clamp(.43f+w*.68f+rng.rnd(-.07f,.07f),0,1));
    Vec3 col=lerp(rgb(0xad977e),rgb(0xe4d8c3),clamp(.52f+.8f*w,0,1));
    col=h<2?rgb(0xf0dcaf):lerp(col,grass,clamp(.45f+w*1.1f+(inner?.14f:-.21f),0,1));
    return {p,col,inner?-d:d,r.s};
}

void slab(Mesh& m,Rng& rng,Vec3 p,float w,float h,bool close=true) {
    Vec3 base=lerp(rgb(0x997f6e),rgb(0xeed9b7),rng.rnd(.32f,.92f));
    Vec3 lower[7],upper[7],bevel[7],foot[7];
    Vec3 lean{w*rng.rnd(-.28f,.28f),0,w*rng.rnd(-.21f,.31f)};
    float spin=rng.rnd(0,2*pi);
    for(int j=0;j<7;j++) {
        float a=spin+j*2*pi/7;
        Vec3 ext=Vec3{cosf(a),0,sinf(a)}*(w*rng.rnd(.76f,1));
        lower[j]=p+ext-up*(w*1.55f);
        upper[j]=p+ext*rng.rnd(.36f,.81f)+lean+up*(h*rng.rnd(.65f,1));
        bevel[j]=lerp(upper[j],p+ext,.19f)+ext*(.09f+.07f*sinf(j*3.1f+spin));
        foot[j]=lerp(upper[j],p+ext,.68f)+ext*(.085f+.09f*sinf(j*2.7f-spin));
    }
    for(int j=0;j<7;j++) {
        int k=(j+1)%7;
        Vec3 col=base*rng.rnd(.71f,.98f);
        if(close) {
            m.quad(lower[j],foot[j],foot[k],lower[k],col*.89f,Rock);
            m.tri(foot[j],bevel[j],bevel[k],col,Rock);
            m.tri(foot[j],bevel[k],foot[k],col*.93f,Rock);
            m.quad(bevel[j],upper[j],upper[k],bevel[k],col*1.03f,Rock);
        } else m.quad(lower[j],upper[j],upper[k],lower[k],col,Rock);
        m.tri(upper[k],upper[j],p+lean+up*(h*1.04f),base,Rock);
    }
}

void pine(Mesh& m,Mesh& lod,Rng& rng,Vec3 p,float h,int species,bool close) {
    Vec3 trunk=rgb(0x634737)*rng.rnd(.68f,1);
    Vec3 green=lerp(rgb(0x254839),rgb(0x70843a),rng.rnd(.05f,.85f));
    if(species==1) green=green*.7f;
    if(species==3) green=lerp(rgb(0x5a6e2a),rgb(0xb7bd59),rng.rnd());
    Vec3 bend={rng.rnd(-.13f,.13f),1,rng.rnd(-.08f,.08f)};
    if(species==1) bend.x*=.3f;
    Vec3 top=p+bend*h;
    float width=h*(species==1?.084f:species==2?.34f:species==3?.61f:.227f);
    if(species!=3) {
        auto bark=p-up*.74f;
        m.rod(bark,lerp(p,top,.89f),h*.016f,trunk,Wood,6);
        lod.rod(bark,lerp(p,top,.85f),h*.018f,trunk,Wood,3);
    }
    int tiers=species==1?3:species==2?2:species==3?1:4;
    float bottom=species==1?.08f:species==2?.62f:species==3?0.f:.28f;
    // One silhouette for the far stands and a separate crown of jagged
    // branch fans near the road. Vertex tints keep the inner needles dark.
    auto canopy=[&](Mesh& out,float start,float end,float radius,int points,Vec3 shade){
        Vec3 center=lerp(p,top,start);
        Vec3 tip=lerp(p,top,end);
        float rot=rng.rnd(0,pi);
        auto hi=out.add({tip,up,shade*1.18f,Leaf});
        auto lo=out.add({center-up*(radius*.31f),-up,shade*.42f,Leaf});
        auto idx=lo+1;
        for(int j=0;j<points;j++){
            float a=rot+2*pi*j/points;
            Vec3 radial{cosf(a),0,sinf(a)};
            float r=radius*((j&1)?rng.rnd(.58f,.8f):rng.rnd(.95f,1.15f));
            out.add({center+radial*r+up*(radius*rng.rnd(-.32f,.32f)),
                normalize(radial+up*.48f),shade*rng.rnd(.66f,1.1f),Leaf});
        }
        for(int j=0;j<points;j++){
            out.tri(idx+j,hi,idx+(j+1)%points);
            out.tri(idx+j,idx+(j+1)%points,lo);
        }
    };
    // Stacked crowns avoid a sudden solid cone silhouette at the LOD boundary.
    Rng saved=rng;
    for(int j=0;j<tiers;j++){
        float f=float(j)/tiers;
        canopy(lod,lerp(bottom,.88f,f),lerp(bottom,1.f,std::min(1.f,f+1.62f/tiers)),
               width*(1.07f-.66f*f),9,green*(.71f+.33f*f));
    }
    rng=saved;
    for(int j=0;j<tiers;j++) {
        float t=float(j)/tiers;
        canopy(m,lerp(bottom,.91f,t),lerp(bottom,1.f,std::min(1.f,t+1.9f/tiers)),
            width*(close?.49f:.82f)*(1-(species==1?.23f:.71f)*t),16,green*(.68f+.23f*t));
    }
    if(!close && species==3) return;
    // Radial branch whorls built in phyllotactic order. The sprays taper
    // toward the crown, with deeply shaded undersides and pale outer shoots.
    Rng leaves=rng;
    int count=!close?8:species==3?10:species==2?32:species==1?23:46;
    float rot=leaves.rnd(0,6.28f);
    for(int k=0;k<count;k++) {
        float u=k/float(count),az=rot+k*2.4f+leaves.rnd(-.3f,.3f);
        Vec3 along{cosf(az),0,sinf(az)}, across=cross(along,up);
        float size=width*leaves.rnd(.74f,1.14f);
        if(species==0) size*=powf(1-u,.62f);
        if(species==1) size*=.45f+.55f*sinf((.1f+.9f*u)*pi);
        if(species==2 || species==3) size*=1-.63f*u;
        float level=lerp(bottom,1.f,u);
        float thick=h*leaves.rnd(.023f,.057f)*(species==3?2.45f:1.f);
        Vec3 origin=lerp(p,top,level);
        Vec3 tip=origin+along*size+up*leaves.rnd(-thick,thick);
        Vec3 mid=lerp(origin,tip,.61f);
        Vec3 shade=green*leaves.rnd(.78f,1.29f)*(.77f+.37f*u);
        Vec3 spread=across*(leaves.rnd(.33f,.54f)*size);
        auto hi=m.add({mid+up*thick,up,shade*1.17f,Leaf});
        auto lo=m.add({mid-up*(thick*.56f),-up,shade*.46f,Leaf});
        auto idx=lo+1;
        constexpr int points=10;
        for(int j=0;j<points;j++){
            float a=2*pi*j/points;
            Vec3 edge=lerp(origin,tip,.5f+cosf(a)*.56f)
                      +spread*(sinf(a)*((j&1)?.51f:1.f))+up*(thick*leaves.rnd(-.59f,.39f));
            m.add({edge,normalize(along*cosf(a)+across*sinf(a)+up*.25f),
                shade*leaves.rnd(.72f,1.19f),Leaf});
        }
        for(int j=0;j<points;j++) {
            m.tri(idx+j,hi,idx+(j+1)%points);
            m.tri(idx+j,idx+(j+1)%points,lo);
        }
        if(k%3==0 && species!=3) {
            Vec3 base=origin-up*(.11f*h);
            m.tri(base-across*(h*.012f),mid,base+across*(h*.012f),trunk,Wood);
        }
    }
}

void villa(Mesh& m,Rng& rng,Vec3 p) {
    float turn=rng.rnd(-.26f,.26f);
    Vec3 r{cosf(turn),0,sinf(turn)},f=cross(r,up);
    float h=rng.rnd(7.5f,14.f),x=rng.rnd(3.1f,5.f),z=rng.rnd(3,5);
    Vec3 plaster=lerp(rgb(0xffdaae),rgb(0xfff7e5),rng.rnd());
    Vec3 tile=lerp(rgb(0x904933),rgb(0xd67f53),rng.rnd());
    m.box(p+up*(h*.5f-9),{x,h*.5f+9,z},plaster,Wall,r,up,f);
    m.box(p+up*h,{x+.27f,.25f,z+.31f},tile,Stone,r,up,f);
    Vec3 top=p+up*(h+1.77f);
    for(float side:{-1.f,1.f}){
        Vec3 a=p+r*(x+.28f)*side+up*(h+.2f);
        Vec3 b=f*(z+.32f);
        m.quad(a-b,a+b,top+b,top-b,tile,Stone);
        m.tri(p+up*(h+.2f)-r*x+b*side,p+up*(h+.2f)+r*x+b*side,top+b*side,plaster,Wall);
        for(float y=h-1.6f;y>-.7f;y-=3.1f) for(int j=-1;j<=1;j++){
            auto window=[&](Vec3 c,Vec3 dir){
                Vec3 dx=dir*.69f,dy=up*.89f;
                m.quad(c-dx-dy,c+dx-dy,c+dx+dy,c-dx+dy,rgb(0x354752),Matte);
            };
            window(p+up*y+f*(z+.02f)*side+r*float(j)*x*.63f,r);
            window(p+up*y+r*(x+.02f)*side+f*float(j)*z*.63f,f);
        }
    }
}
// Cut the shoreline from the actual terrain triangles. Two broken ribbons
// mark dark shallow water and foam without imposing a wave pattern inland.
void surf(Mesh& m,Vec3 a,Vec3 b,Vec3 c) {
    if (std::min({a.y,b.y,c.y})>0 || std::max({a.y,b.y,c.y})<0) return;
    if((a.y>0)==(b.y>0)) std::swap(a,c);
    else if((a.y>0)==(c.y>0)) std::swap(a,b);
    if(a.y==0||a.y==b.y||a.y==c.y) return;
    Vec3 p=lerp(a,b,a.y/(a.y-b.y)),q=lerp(a,c,a.y/(a.y-c.y));
    Vec3 outward=normalize(cross(q-p,up));
    if(dot(a-p,outward)*a.y>0) outward=-outward;
    float l=1.5f+.86f*wave(p.x,p.z),r=1.5f+.86f*wave(q.x,q.z);
    p.y=q.y=.036f;
    m.quad(p,q,q+outward*(r*2.7f),p+outward*(l*2.7f),rgb(0x349d9a));
    p.y=q.y=.082f;
    m.quad(p,q,q+outward*r,p+outward*l,rgb(0xbde2da),PaintLine);
}
void island(World& world,const Track& t) {
    constexpr int cw=16,w=cw*14,d=cw*13;
    std::vector<Land> cells((w+1)*(d+1));
    Rng rng{582199};
    auto cell=[&](int i,int j)->Land& {return cells[j*(w+1)+i];};
    for(int j=0;j<=d;j++)for(int i=0;i<=w;i++)
        cell(i,j)=ground(t,rng,-940+i*5.f+rng.rnd(-.6f,.6f),-420+j*5.f+rng.rnd(-.6f,.6f));
    for(int v=0;v<d;v+=cw) for(int u=0;u<w;u+=cw) {
        Mesh terrain, trees, lod;
        for(int j=v;j<v+cw;j++) for(int i=u;i<u+cw;i++) {
            auto &a=cell(i,j),&b=cell(i,j+1),&c=cell(i+1,j+1),&e=cell(i+1,j);
            if(std::max({a.p.y,b.p.y,c.p.y,e.p.y})<-.2f) continue;
            Vec3 n=normalize(cross(b.p-e.p,c.p-a.p));
            bool cliff=n.y<.85f;
            Mat mat=cliff?Rock:Grass;
            auto add=[&](const Land& l) {
                Vec3 col=cliff?lerp(l.color,stone,clamp(.62f+(.7f-n.y),.1f,1)):l.color;
                return terrain.add({l.p,n,col,mat});
            };
            auto h=add(a);add(b);add(c);add(e);
            terrain.tri(h,h+1,h+2);terrain.tri(h,h+2,h+3);
            surf(terrain,a.p,b.p,c.p);
            surf(terrain,a.p,c.p,e.p);
            float dd=fabsf(a.dist);
            if(dd<11.7f || a.p.y<.8f) continue;
            float wavy=wave(a.p.x,a.p.z);
            bool inside=a.dist<0;
            bool start=a.s<280 || a.s>2700;
            if(i==191 && (j==85||j==88||j==93||j==110||j==122)) {
                Rng grove{uint32_t(j)*3529u};
                pine(trees,lod,grove,a.p-up*.38f,j==85?20.f:16.f,(j%3==1||j==85)?2:0,true);
                continue;
            }
            bool village=(a.p.x< -142 && a.p.x> -325 && a.p.z>287 && a.p.z<406)
                || (a.p.x< -612 && a.p.z<325 && a.p.z>248)
                || (a.p.x> -140 && a.p.x< -25 && a.p.z< -104 && a.p.z> -217);
            if(village && i%3==0 && j%3==0 && dd>22 && rng.rnd()>.21f) {
                villa(terrain,rng,a.p); continue;
            }
            if ((cliff||wavy<-.38f||dd<18) && rng.rnd()<(inside?.51f:.19f)) {
                float extent=rng.rnd(1.7f,std::min(6.6f,.7f*(dd-8)));
                slab(terrain,rng,a.p,extent,extent*rng.rnd(.58f,inside?2.36f:1.04f),dd<(start?32:19));
            }
            float density=inside?.138f:.044f;
            if(dd<31) density=inside?.41f:.11f;
            if(start && dd<28) density=inside?.42f:.15f;
            if(village) density*=.24f;
            if(rng.rnd()>density*(.96f+wavy*.91f)) continue;
            float r=rng.rnd();
            int type=r<.17f?1:r<.37f?2:r<.51f?3:0;
            float height=type==3?rng.rnd(1.1f,3.8f):rng.rnd(6.2f,16.3f);
            if(n.y<.56f)continue;
            if(cliff){type=3;height=std::min(height,2.2f);}
            pine(trees,lod,rng,a.p-up*.38f,height,type,dd<(start?39:28));
        }
        if(!terrain.v.empty()) part(world)=std::move(terrain);
        if(!trees.v.empty()) {
            part(world,147)=std::move(trees);
            part(world,1230,false,147)=std::move(lod);
        }
    }
}
void lighthouse(Mesh& m,Rng& rng,Vec3 p) {
    // Massive limestone footing and a tapered beacon above the coastal shelf.
    slab(m,rng,p,14,7);
    for(int k=0;k<15;k++) {
        float a=k*2*pi/15;
        Vec3 position=p+Vec3{cosf(a),0,sinf(a)}*rng.rnd(8,19);
        slab(m,rng,position,rng.rnd(4,9),rng.rnd(1,6));
    }
    auto ring=[&](float a,float y,float r) {return p+Vec3{r*cosf(a),y,r*sinf(a)};};
    auto band=[&](float y1,float r1,float y2,float r2,Vec3 c, Mat mat) {
        for(int k=0;k<16;k++) {
            float a=k*pi/8,b=(k+1)*pi/8;
            m.quad(ring(a,y1,r1),ring(a,y2,r2),ring(b,y2,r2),ring(b,y1,r1),c,mat);
        }
    };
    band(2,7,9,7,stone,Stone);
    band(9,7,9,4,white,Stone);
    band(9,4,18,3.55f,white,Wall);
    band(18,3.55f,23,3.3f,orange,Wall);
    band(23,3.3f,28,3.05f,white,Wall);
    band(28,3.05f,32,2.85f,orange,Wall);
    band(32,2.85f,33,3.75f,white,Stone);
    band(33,3.75f,33.4f,3.75f,ink,Metal);
    band(33.4f,3.75f,33.4f,2,white,Metal);
    band(33.4f,2,34.4f,2,ink,Metal);
    band(34.4f,2,37.3f,2,rgb(0xffcd86),LampWhite);
    band(37.3f,2.4f,39,.2f,orange,Metal);
    m.rod(p+up*38,p+up*41,.083f,ink,Metal);
    for(int i=0;i<16;++i) {
        float a=i*pi/8;
        m.rod(ring(a,33.4f,3.61f),ring(a,34.57f,3.61f),.045f,ink,Metal,4);
        m.rod(ring(a,34.57f,3.61f),ring(a+pi/8,34.57f,3.61f),.061f,ink,Metal,4);
        if(i%2==0) m.rod(ring(a,34,2),ring(a,37.6f,2),.097f,ink,Metal,4);
    }
    for(int j=0;j<4;++j) for(int i=0;i<4;i++) {
        float a=i*pi/2,h=12.f+5.4f*j,r=4.2f-.05f*(h-9);
        m.quad(ring(a-.103f,h,r),ring(a+.103f,h,r),ring(a+.103f,h+1.6f,r-.08f),
            ring(a-.103f,h+1.6f,r-.08f),ink,Metal);
    }
}
void sailboat(Mesh& m,Vec3 p,float heading,float scale,Vec3 color) {
    Vec3 r=Vec3{cosf(heading),0,sinf(heading)}*scale,f=cross(r,up);
    auto v=[&](float x,float y,float z){return p+r*x+up*(y*scale)+f*z;};
    for(float side:{-1.f,1.f}) {
        m.quad(v(0,-.8f,-7),v(0,1.6f,-8.4f),v(2.6f*side,1.24f,.2f),v(1.7f*side,-.41f,.2f),white);
        m.quad(v(2.6f*side,1.24f,.2f),v(1.7f*side,-.41f,.2f),v(1.6f*side,-.67f,6),v(2.3f*side,1.3f,7),ink);
    }
    m.rod(p,v(0,18,0),.109f*scale,ink,Metal);
    m.tri(v(0,17.8f,0),v(0,3.5f,0),v(2.3f,3.5f,7.3f),white);
    m.tri(v(0,16.3f,-.41f),v(.1f,3,-.48f),v(1.64f,2.58f,-7.8f),color);
}
void coast(World& world) {
    Mesh& water=part(world,10000,false);
    water.quad({-3900,0,-3900},{-3900,0,3900},{3900,0,3900},{3900,0,-3900},rgb(0x176e8d),Water);
    Rng rng{61144};
    lighthouse(part(world),rng,{58,0,298});
    for(int k=0;k<22;k++) {
        float a=k*.137f;
        float dist=rng.rnd(650,940);
        Vec3 loc{-250+cosf(a)*dist,0,204+sinf(a)*dist};
        sailboat(part(world,1270,false),loc,rng.rnd(-1,1),rng.rnd(.8f,1.7f),k%4==0?orange:white);
    }
    Vec3 center{-360,0,70};
    for(int layer=0;layer<2;layer++){
        auto& m=part(world,10000,false);
        for(int sector=0;sector<10;sector++){
            auto ring=[&](int j,int row) {
                float angle=j*pi/160;
                float scale=1.f+layer*.83f;
                float dist=scale*(895+row*144+64*sinf(9*angle+layer)+73*sinf(4*angle)
                    +23*sinf(17*angle+.72f*row)+9*cosf(62*angle));
                float crest=clamp(.53f-.67f*cosf(angle-.65f)+.34f*sinf(angle*5+layer*2.7f),0,1);
                float y=crest*(row==0 ? 0.f:row==1 ? 46.f:row==2 ? 104.f:172.f);
                y*=scale*(1+layer*.38f)*(1+.29f*cosf(7*angle+layer*3.1f)+.13f*sinf(21*angle+row)
                    +.065f*sinf(39*angle+layer)+.027f*sinf(99*angle+row));
                return center+Vec3{sinf(angle)*dist,y-11,cosf(angle)*dist};
            };
            for(int j=sector*32;j<(sector+1)*32;j++) for(int k=0;k<3;k++){
                Vec3 col=lerp(rgb(0x38594b),rgb(0x898789),rng.rnd(k*.22f,k*.22f+.4f));
                Vec3 a=ring(j,k),b=ring(j+1,k),c=ring(j+1,k+1),e=ring(j,k+1);
                m.tri(a,e,c,col,Rock);
                m.tri(a,c,b,col*.93f,Rock);
            }
        }
    }
}
}

void buildWorld(const Track& t,World& world) {
    world.reserve(1024);
    int n=int(t.rows.size())-1;
    Rng rng{0x3945};
    for(int j=0;j<n;j+=32) {
        Mesh& m=part(world,840);
        Mesh& props=part(world,390);
        Mesh& details=part(world,112,false);
        for(int i=j;i<std::min(n,j+32);i++) {
            const Road &a=t.rows[i],&b=t.rows[i+1];
            roadSurface(m,a,b,i);
            rails(m,a,b,i,1);
            rails(m,a,b,i,-1);
            if(a.gallery) gallery(m,a,b,i);
            roadside(props,t,i);
            wear(details,t,a,i,rng);
        }
    }
    arch(part(world,1140),t);
    auto& signs=part(world,600);
    for(int d:{150,100,50}) marker(signs,t.at(t.hairpin-d),d);
    for(float s:{198.f,302.f,587.f,731.f,1050.f,1398.f,1809.f,1881.f,2323.f,2450.f}) {
        Road r=t.at(s);
        warning(part(world,334),r,t.at(s+99).curvature<0?-1.f:1.f);
    }
    island(world,t);
    coast(world);
}

}
