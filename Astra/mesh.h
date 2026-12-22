#pragma once
#include "geom.h"
#include <vector>
namespace astra {
enum Mat : uint32_t { Matte, Asphalt, WetRoad, PaintLine, Stone, Grass, Leaf, Metal, Plastic, Rubber, Paint, Glass, Lamp, Brake, Reverse, Water, Dirt, Rock, Wall, Wood, Disc, Chrome, Net, LampWhite, Skid, Smoke, Spark, ContactShade, Stripe };
struct Vertex { Vec3 p,n,color; Mat mat=Matte; Vec2 uv={}; };
constexpr Vec3 rgb(unsigned c) { return {float((c>>16)&255u)/255,float((c>>8)&255u)/255,float(c&255u)/255}; }
struct Mesh {
    std::vector<Vertex> v;
    std::vector<uint32_t> i;
    uint32_t add(Vertex a){v.push_back(a);return static_cast<uint32_t>(v.size()-1);}
    void tri(uint32_t a,uint32_t b,uint32_t c){i.push_back(a);i.push_back(b);i.push_back(c);}
    void tri(Vec3 a,Vec3 b,Vec3 c,Vec3 col,Mat m=Matte){
        Vec3 n=normalize(cross(b-a,c-a));
        auto k=add({a,n,col,m}); add({b,n,col,m,{1,0}});add({c,n,col,m,{0,1}});tri(k,k+1,k+2);
    }
    void quad(Vec3 a,Vec3 b,Vec3 c,Vec3 d,Vec3 col,Mat m=Matte,Vec2 uv0={0,0},Vec2 uv1={1,1}){
        Vec3 n=normalize(cross(b-a,c-a));
        auto k=add({a,n,col,m,uv0});add({b,n,col,m,{uv1.x,uv0.y}});
        add({c,n,col,m,uv1});add({d,n,col,m,{uv0.x,uv1.y}});
        tri(k,k+1,k+2);tri(k,k+2,k+3);
    }
    void box(Vec3 p,Vec3 h,Vec3 color,Mat mat=Matte,Vec3 r={1,0,0},Vec3 u={0,1,0},Vec3 f={0,0,1}){
        Vec3 a[]={r*h.x,u*h.y,f*h.z};
        for(int k=0;k<3;++k) for(float s:{-1.f,1.f}){
            auto c=p+a[k]*s,x=a[(k+1)%3]*s,y=a[(k+2)%3];
            quad(c-x-y,c+x-y,c+x+y,c-x+y,color,mat);
        }
    }
    void rod(Vec3 a,Vec3 b,float radius,Vec3 col,Mat mat=Matte,int sides=6){
        Vec3 f=normalize(b-a),r=normalize(cross(f,fabsf(f.y)<.9f?Vec3{0,1,0}:Vec3{1,0,0}))*radius,u=cross(f,r);
        Vec3 x=r;
        for(int k=1;k<=sides;++k){
            float angle=2*pi*float(k)/float(sides);
            Vec3 y=r*cosf(angle)+u*sinf(angle);
            quad(a+x,a+y,b+y,b+x,col,mat); x=y;
        }
    }
};
struct Chunk {Mesh mesh;float nearDist=0,farDist=10000;bool shadow=true;};
using World=std::vector<Chunk>;
struct Track;
void buildWorld(const Track&,World&);
void buildRival(int id, Mesh& body,Mesh& glass,Mesh& wheel,Mesh& caliper);
void buildCar(Mesh& body,Mesh& glass,Mesh& wheel,Mesh& caliper);
}
