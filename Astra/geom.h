#pragma once
#include <cmath>
#include <cstdint>
#include <algorithm>
namespace astra {
// Right handed world, local +X right, +Y up, +Z nose. Matrices store columns.
constexpr float pi=3.14159265358979323846f;
struct Vec2 { float x=0,y=0; };
struct Vec3 {
    float x=0,y=0,z=0;
    constexpr Vec3 operator-() const { return {-x,-y,-z}; }
    constexpr Vec3 operator+(Vec3 b) const { return {x+b.x,y+b.y,z+b.z}; }
    constexpr Vec3 operator-(Vec3 b) const { return {x-b.x,y-b.y,z-b.z}; }
    constexpr Vec3 operator*(float t) const { return {x*t,y*t,z*t}; }
    constexpr Vec3 operator/(float t) const { return *this*(1/t); }
    constexpr Vec3& operator+=(Vec3 b) { return *this=*this+b; }
    constexpr Vec3& operator-=(Vec3 b) { return *this=*this-b; }
    constexpr Vec3& operator*=(float t) { return *this=*this*t; }
    constexpr Vec3& operator/=(float t) { return *this=*this/t; }
};
constexpr Vec3 operator*(float t,Vec3 v) { return v*t; }
constexpr float dot(Vec3 a,Vec3 b) {return a.x*b.x+a.y*b.y+a.z*b.z;}
constexpr Vec3 cross(Vec3 a,Vec3 b) {return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};}
constexpr float length2(Vec3 a) {return dot(a,a);}
inline float length(Vec3 a) {return sqrtf(length2(a));}
inline Vec3 normalize(Vec3 a,Vec3 fallback={0,1,0}) {float d=length2(a); return d>1.e-14f?a/sqrtf(d):fallback;}
constexpr float clamp(float x,float a,float b) {return x<a?a:x>b?b:x;}
template<class T> constexpr T lerp(T a,T b,float t) {return a+(b-a)*t;}
struct Quat {
    float x=0,y=0,z=0,w=1;
    Quat operator+(Quat b)const{return {x+b.x,y+b.y,z+b.z,w+b.w};}
    Quat operator*(float s)const{return {x*s,y*s,z*s,w*s};}
    Quat operator*(Quat b)const{return {w*b.x+x*b.w+y*b.z-z*b.y,w*b.y+y*b.w+z*b.x-x*b.z,
                                       w*b.z+z*b.w+x*b.y-y*b.x,w*b.w-x*b.x-y*b.y-z*b.z};}
};
inline Quat conjugate(Quat q) {return {-q.x,-q.y,-q.z,q.w};}
inline Vec3 rotate(Quat q,Vec3 a) {Vec3 v{q.x,q.y,q.z}; return a+2*cross(v,cross(v,a)+q.w*a);}
inline Quat normalize(Quat q) {float l=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;return l>1e-14f?q*(1/sqrtf(l)):Quat{};}
inline Quat axisAngle(Vec3 a,float angle) {Vec3 v=a*sinf(angle*.5f);return {v.x,v.y,v.z,cosf(angle*.5f)};}
inline Quat basis(Vec3 r,Vec3 u,Vec3 f) {
    float t=r.x+u.y+f.z;
    if(t>0) return normalize(Quat{u.z-f.y,f.x-r.z,r.y-u.x,1+t});
    if(r.x>u.y && r.x>f.z) return normalize(Quat{1+r.x-u.y-f.z,u.x+r.y,f.x+r.z,u.z-f.y});
    if(u.y>f.z) return normalize(Quat{u.x+r.y,1+u.y-f.z,u.z+f.y,f.x-r.z});
    return normalize(Quat{f.x+r.z,u.z+f.y,1+f.z-r.x,r.y-u.x});
}
inline Quat nlerp(Quat a,Quat b,float t) {
    if(a.x*b.x+a.y*b.y+a.z*b.z+a.w*b.w<0)b=b*(-1);
    return normalize(a*(1-t)+b*t);
}
struct Vec4 { float x,y,z,w; };
struct Matrix {
    Vec4 c[4];
    Vec4 operator*(Vec4 v)const {
        return {c[0].x*v.x+c[1].x*v.y+c[2].x*v.z+c[3].x*v.w,
                c[0].y*v.x+c[1].y*v.y+c[2].y*v.z+c[3].y*v.w,
                c[0].z*v.x+c[1].z*v.y+c[2].z*v.z+c[3].z*v.w,
                c[0].w*v.x+c[1].w*v.y+c[2].w*v.z+c[3].w*v.w};
    }
    Matrix operator*(const Matrix& m) const {return {{*this*m.c[0],*this*m.c[1],*this*m.c[2],*this*m.c[3]}};}
};
inline Vec4 v4(Vec3 v,float w=0){return {v.x,v.y,v.z,w};}
inline Matrix model(Vec3 p={},Quat q={}) {
    return {{v4(rotate(q,{1,0,0})),v4(rotate(q,{0,1,0})),v4(rotate(q,{0,0,1})),v4(p,1)}};
}
inline Matrix view(Vec3 p,Vec3 r,Vec3 u,Vec3 f) {
    return {{{r.x,u.x,f.x,0},{r.y,u.y,f.y,0},{r.z,u.z,f.z,0},{-dot(r,p),-dot(u,p),-dot(f,p),1}}};
}
// Positive forward depth. NDC depth [0,1], viewport Y points down.
inline Matrix perspective(float slope,float aspect,float n=.08f,float f=4500) {
    return {{{1/(slope*aspect),0,0,0},{0,-1/slope,0,0},{0,0,f/(f-n),1},{0,0,-n*f/(f-n),0}}};
}
}
