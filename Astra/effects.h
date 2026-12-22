#pragma once
#include "game.h"

namespace astra {

// Mechanical events are sampled by the fixed-step simulation. Rendering only
// projects the shadow and builds a camera-visible batch from the stored data.
class Effects {
    struct Edge {
        Vec3 left, right, normal;
        float distance=0, opacity=0;
    };
    struct Segment { Edge a,b; };
    struct Trail { Segment ink; float age; bool wake; };
    struct Trace {
        Edge edge;
        Vec3 position, across;
        Surface surface=Surface::Dry;
        float amount=0;
        bool open=false;
    };
    enum class Spray { None, Drop, Sheet, Mist };
    struct Particle {
        Vec3 p, velocity, color;
        float age, life, radius, expansion, density, gravity;
        Mat type;
        Spray spray{};
        Vec3 floorNormal{};
        float height{};
    };
    static constexpr size_t capacity=147456, limit=1024, trailLimit=4800;
    Trace wheel[4]{}, film[4]{};
    float emission[4]{};
    std::vector<Segment> marks;
    std::vector<Trail> trails;
    std::vector<Particle> motes;
    size_t cursor=0;
    uint32_t seed=0x5d0c28u;
    bool seeded=false;
    float random();
    void ink(const Track&,Trace&,const Wheel&,Vec3 velocity,float strength,bool temporary);
    void spray(const Car&,int index,Vec3 velocity,float strength);
    void collision(const Track&,const Car&);
public:
    Effects();
    void step(const Track&,const Car&);
    void render(const Track&,Frame&,Info&);
    void render(const Track&,Frame&,Info&,const Car&);
    void reset(bool restart);
};
}
