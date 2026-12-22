#pragma once
#include "mesh.h"
#include "race.h"
#include <string>
#include <filesystem>
namespace astra {
namespace fs=std::filesystem;
extern fs::path home;
void logLine(const std::string& line);
struct Camera {
    Vec3 p, f, u, r;
    float slope;
};
struct Competition;
enum class Rt { Auto, On, Off };
inline const char* modeName(Rt mode){return mode==Rt::Auto?"AUTO":mode==Rt::On?"ON":"OFF";}
struct Graphics {
    Rt request=Rt::Auto;
    bool rt=false;
    std::string warning;
    int instances=0;
    float buildMs=-1,reflectionMs=-1;
    double deviceMiB=0;
};
struct Info {
    const Competition* event=nullptr;
    Graphics graphics;
    float blocked=0;
    bool pause=false, debug=false, hood=false, bench=false;
    int option=0,lost=0,steps=0,decals=0,particles=0;
    float fps=0,ms=0,elapsed=0,penaltyFlash=0;
};
struct UiVert { float x,y; uint32_t color; };
using Ui=std::vector<UiVert>;
void buildHud(Ui&,float aspect,const Track&,const Race&,const Info&);
struct Frame {
    Camera camera;
    Car car, rivals[3];
    int count=1;
    Car& at(int id){return id?rivals[id-1]:car;}
    const Car& at(int id)const{return id?rivals[id-1]:car;}
    Mesh fx;
    Ui hud;
    float time=0,dt=0,shade=0;
    bool refresh=true;
};
struct Renderer;
Renderer* createRenderer(void* window,bool benchmark,int shadowSize,int faces,bool msaa,Rt request,bool simulate);
Graphics status(Renderer*);
void destroyRenderer(Renderer*);
bool draw(Renderer*,Frame&,bool resize,const wchar_t* capture=nullptr);
std::string graphicsInfo(Renderer*);
float getAspect(Renderer*);
}
