#include "track.h"
#include <algorithm>
#include <cmath>

namespace astra {
namespace {
// Periodic, uniform cubic B-spline. Collinear controls at the origin leave
// 384 m without horizontal steering input on the downhill start straight.
constexpr Vec3 cp[] = {
    {0,47,-162},{0,50,-95},{0,50,0},{0,44,110},{0,30,225},{0,16,330},
    {-16,12,395},{-68,10,448},{-145,9,465},{-215,9,450},{-290,12,417},
    {-343,15,418},{-422,17,475},{-498,20,472},{-565,24,435},{-717,31,423},
    {-769,34,410},{-782,35,380},{-765,36,350},{-706,38,343},{-575,47,334},
    {-495,53,303},{-445,55,230},{-435,51,110},{-455,49,35},{-520,46,-45},
    {-515,45,-145},{-415,42,-198},{-314,42,-176},{-241,40,-199},
    {-147,42,-275},{-72,44,-270},{0,44,-225}
};
constexpr int nodes = int(std::size(cp));
Vec3 spline(int i, float t) {
    float k = 1-t;
    return (cp[(i+1)%nodes]*(k*k*k) + cp[(i+2)%nodes]*(4-6*t*t+3*t*t*t)
           +cp[(i+3)%nodes]*(4-6*k*k+3*k*k*k) + cp[(i+4)%nodes]*(t*t*t)) / 6;
}
float det(Vec3 a, Vec3 b) { return a.x*b.z-a.z*b.x; }
float d2(Vec3 a) { return a.x*a.x + a.z*a.z; }

// Overlapping hollows in road coordinates. The four gallery hollows occupy
// the original alternating damp patches. A positive offset is on the right.
struct Hollow { float s, lateral, along, across, mm; };
constexpr Hollow hollows[] = {
    {  35, -1.72f, 11, 2.45f, 2.8f}, {  41,  1.65f,  9, 2.15f, 2.3f}, // launch
    { 624, -2.34f, 12, 2.14f, 2.7f}, { 632, -1.16f,  7, 1.04f, 1.8f}, // bend exit
    {1087,  2.28f, 15, 2.44f, 8.6f}, {1099,  1.18f,  9, 1.83f, 5.3f}, // braking
    {1610, -2.74f,  9, 2.09f, 2.8f}, {1645,  1.78f, 11, 2.61f, 6.8f}, // gallery
    {1675, -1.41f, 11, 2.14f, 4.1f}, {1689,  2.38f,  8, 2.35f, 5.7f},
    {1977, -3.72f, 11, 1.51f, 3.8f},                                  // inside apex
    {2148, -1.83f, 13, 2.62f,10.8f}, {2158, -2.88f,  7, 1.75f, 7.4f}, // saddle
    {2650,  2.31f,  9, 2.22f, 5.5f}, {2692, -2.10f, 13, 2.53f,11.8f}, // return straight
    {2699, -1.36f,  9, 1.84f, 6.7f}
};
float smooth(float x) { x=clamp(x,0,1); return x*x*(3-2*x); }

// Smooth lattice noise independent of traffic and visual random streams.
float noise(float x,float y) {
    int a=int(std::floor(x)),b=int(std::floor(y));
    auto corner=[](int i,int j) {
        uint32_t v=uint32_t(i)*0x9e3779b9u+uint32_t(j)*0x41c64e6du;
        v=(v^(v>>16))*0x7feb352du;
        v=(v^(v>>15))*0x846ca68bu;
        return float(v>>8)*(2.f/16777216.f)-1;
    };
    float u=smooth(x-a);
    return lerp(lerp(corner(a,b),corner(a+1,b),u),
                lerp(corner(a,b+1),corner(a+1,b+1),u),smooth(y-b));
}
}

int Track::cell(Vec3 p) {
    int u = int(clamp((p.x+960)/32,0,side-1));
    int v = int(clamp((p.z+576)/32,0,side-1));
    return v*side+u;
}

Track::Track() {
    constexpr int fine=nodes*128;
    std::vector<Vec3> curve(fine+1);
    std::vector<double> arc(fine+1);
    for (int j=0;j<=fine;j++) {
        curve[j]=spline(j/128,(j%128)/128.f);
        if (j) arc[j]=arc[j-1]+astra::length(curve[j]-curve[j-1]);
        if (j==15*128) hairpin=float(arc[j]);
    }
    length=float(arc.back());
    int count=int(std::round(length/1.5f));
    spacing=length/count;
    rows.resize(count+1);
    bins.resize(side*side);
    int k=1;
    for(int i=0;i<count;i++) {
        Road& a=rows[i];
        a.s=spacing*i;
        while (arc[k]<a.s) k++;
        a.p=lerp(curve[k-1],curve[k],float((a.s-arc[k-1])/(arc[k]-arc[k-1])));
        a.width=width;
        a.wall=wall;
        a.gallery=a.s>=1590 && a.s<1710;
        int c=cell(a.p);
        for (int y=-1;y<=1;y++) for (int z=-1;z<=1;z++) {
            int row=c/side+y, col=c%side+z;
            if(row>=0 && col>=0 && row<side && col<side)
                bins[row*side+col].push_back(i);
        }
    }
    auto around=[&](int i)->Road& {return rows[(i+count)%count];};
    for(int i=0;i<count;i++)
        rows[i].f=normalize(around(i+1).p-around(i-1).p);
    for(int i=0;i<count;i++) {
        Road& a=rows[i];
        a.curvature=cross(around(i-4).f,around(i+4).f).y/(8*spacing);
        float bank=-.094f*std::tanh(7.7f*cross(around(i-8).f,around(i+8).f).y);
        Vec3 right=normalize(cross({0,1,0},a.f));
        a.r=normalize(right+cross(a.f,right)*bank);
        a.u=cross(a.f,a.r);
    }
    rows[count]=rows[0];
    rows[count].s=length;
}

Road Track::at(float s) const {
    if (rows.empty()) return {{0,0,s},{0,0,1},{1,0,0},{0,1,0},s,width,wall,0,false};
    s-=length*std::floor(s/length);
    int i=std::min(int(s/spacing),int(rows.size())-2);
    Road a=rows[i];
    const Road& b=rows[i+1];
    float t=(s-a.s)/spacing;
    a.p=lerp(a.p,b.p,t);
    a.f=normalize(lerp(a.f,b.f,t));
    a.u=normalize(cross(a.f,lerp(a.r,b.r,t)));
    a.r=cross(a.u,a.f);
    a.curvature=lerp(a.curvature,b.curvature,t);
    a.s=s;
    return a;
}

float Track::kerb(const Road& a) {
    float t=clamp((std::abs(a.curvature)-.002f)*450,0,1);
    return t*t*(3-2*t);
}
Vec3 Track::point(const Road& a,float lateral) {
    float d=std::abs(lateral);
    float y=-.034f*std::min(d/width,1.f);
    float peak=clamp(std::min((d-width)/.32f,(6-d)/.38f),0,1);
    return a.p+a.r*lateral+a.u*(y+.057f*peak*kerb(a));
}
bool Track::wetSection(float s) {
    for (const auto& h:hollows) if (std::abs(s-h.s)<1.3f*h.along+2) return true;
    return false;
}

float Track::waterDepth(const Road& a,float lateral) {
    float edge=width-std::abs(lateral);
    if (edge<=0 || std::abs(a.f.y)>=.08f) return 0;
    float depth=0;
    for (const auto& h:hollows) {
        float ds=a.s-h.s;
        if (std::abs(ds)>1.3f*h.along) continue;
        float dz=ds/h.along;
        float dx=(lateral-h.lateral)/h.across;
        float basin=1-dz*dz-dx*dx;
        if (basin<-.6f) continue;
        float broad=noise(a.s*.26f,lateral*.78f);
        float fine=noise(a.s*1.35f,lateral*2.7f);
        float flecks=noise(a.s*3.1f,lateral*5.2f);
        // Bias accumulation toward the low side of the bank and downhill.
        // Surface irregularities become most prominent at the shoreline.
        float bias=clamp(-a.r.y*dx*2-a.f.y*dz*1.6f,-.19f,.19f);
        float fill=basin+.25f*broad+.105f*fine+.045f*flecks+bias;
        float film=.37f*smooth((fill+.09f)*3.1f);
        float pool=(h.mm-.37f)*smooth((fill-.13f)*1.13f);
        depth=std::max(depth,film+pool);
    }
    if (depth<=0) return 0;
    // The crown sheds water toward the verges. Suppress standing water on
    // fast-draining grades and let the shoulder drains break up the edges.
    float crown=.52f+.48f*smooth(std::abs(lateral)/1.52f);
    float slope=(1-smooth((std::abs(a.f.y)-.041f)/.039f))*
                (1-.52f*smooth((std::abs(a.r.y)-.045f)/.053f));
    return depth*crown*slope*smooth(edge/.75f);
}
Surface Track::surface(const Road& a,float lateral) {
    if (std::abs(lateral)>width) {
        if (std::abs(lateral)<6 && kerb(a)>.35f) return Surface::Curb;
        return std::sin(a.s*(pi*32/2755.75f)+std::copysign(2.f,lateral))>.28f ?
            Surface::Grass : Surface::Gravel;
    }
    return waterDepth(a,lateral)>0 ? Surface::Wet : Surface::Dry;
}

int Track::nearest(Vec3 p) const {
    if(rows.empty()) return 0;
    const auto& local=bins[cell(p)];
    int best=0;
    float dist=1.e30f;
    auto check=[&](int j) {
        float d=d2(rows[j].p-p);
        if (d<dist) { best=j; dist=d; }
    };
    for(int idx:local) check(idx);
    if (dist>32*32) for(int j=0;j<int(rows.size())-1;j++) check(j);
    return best;
}

Contact Track::query(Vec3 p) const {
    if (rows.empty()) return {at(p.z),{p.x,0,p.z},{0,1,0},p.x,testSurface,testDepth};
    // Locate the sector by intersecting the longitudinal ray in plan with the
    // cross-sections. Banking and grade make the projected road non-rectangular.
    int i=nearest(p);
    int n=int(rows.size())-1;
    float axis=det(rows[i].r,p-rows[i].p);
    if(std::abs(axis)<.02f) {
        // The small crown height also has a horizontal component on a grade.
        // Test the actual segment at row boundaries to avoid switching early.
        float u=det(p-rows[i].p,rows[i].f)/det(rows[i].r,rows[i].f);
        int j=0;
        while(j<7 && x[j+1]<u) ++j;
        Vec3 left=point(rows[i],x[j]);
        axis=det(point(rows[i],x[j+1])-left,p-left);
    }
    if (axis<0) i=(i+n-1)%n;
    const Road &a=rows[i], &b=rows[i+1];
    float before=det(a.r,p-a.p), after=det(b.r,b.p-p);
    float t=clamp(before/std::max(.0001f,before+after),0,1);
    Road r=at((i+t)*spacing);
    float lateral=det(p-r.p,r.f)/std::max(.5f,det(r.r,r.f));
    float d=clamp(lateral,-wall,wall);
    int j=0;
    while (j<7 && x[j+1]<d) ++j;
    auto eastOf=[&](int k) {
        Vec3 l=point(a,x[k]);
        return det(point(b,x[k])-l,p-l)<0;
    };
    if(j>0 && d-x[j]<.02f && !eastOf(j)) --j;
    else if(j<7 && x[j+1]-d<.02f && eastOf(j+1)) ++j;
    // Diagonal from (a, x0) to (b, x1), vertical tyre intersection using
    // barycentric coordinates. Only extrapolate the contact height at the rail.
    Vec3 v0=point(a,x[j]), v1=point(b,x[j+1]);
    if (d!=lateral) {
        Vec3 rail=point(a,d), edge=point(b,d)-rail;
        float u=((p.x-rail.x)*edge.x+(p.z-rail.z)*edge.z)/d2(edge);
        p=rail+edge*clamp(u,0,1);
    }
    Vec3 v2=det(v1-v0,p-v0)>0 ? point(b,x[j]) : point(a,x[j+1]);
    Vec3 e=v1-v0,h=v2-v0;
    Vec3 norm=normalize(cross(e,h));
    if(norm.y<0) norm=-norm;
    p.y=v0.y-((p.x-v0.x)*norm.x+(p.z-v0.z)*norm.z)/norm.y;
    if (j==3 || j==4) {
        float water=waterDepth(r,lateral);
        return {r,p,norm,lateral,water>0 ? Surface::Wet : Surface::Dry,water};
    }
    return {r,p,norm,lateral,surface(a,(x[j]+x[j+1])*.5f)};
}
}
