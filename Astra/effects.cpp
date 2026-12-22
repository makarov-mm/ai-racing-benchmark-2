#include "effects.h"

namespace astra {
namespace {
constexpr float dt=float(tickSeconds);
constexpr float wakeLife=.49f, printLife=4.5f;
float smooth(float x) { x=clamp(x,0,1); return x*x*(3-2*x); }

// Each corner is queried on the same road triangles as the suspension.
// Clip against the drivable asphalt before projection rather than projecting
// onto a raised curb. A small lift also clears painted road markings.
Vec3 pavement(const Track& track,Vec3 p) {
    Contact c=track.query(p);
    if (std::abs(c.lateral)>Track::width) {
        p=Track::point(c.road,std::copysign(Track::width-.001f,c.lateral));
        c=track.query(p);
    }
    return c.p+c.n*.008f;
}

void shade(const Track& track,Mesh& dst,Vec3 p,Vec3 right,Vec3 fwd,int columns,int rows,float dark) {
    for (int j=0;j<=rows;++j) for (int i=0;i<=columns;++i) {
        float u=float(i)/float(columns), v=float(j)/float(rows);
        Contact c=track.query(p+right*(2*u-1)+fwd*(2*v-1));
        uint32_t k=dst.add({c.p+c.n*.015f,c.n,{dark,0,0},ContactShade,{u,v}});
        if (i && j) {
            uint32_t b=k-uint32_t(columns+1);
            dst.tri(b-1,k-1,k);
            dst.tri(b-1,k,b);
        }
    }
}
}

Effects::Effects() {
    marks.reserve(capacity);
    trails.reserve(trailLimit);
    motes.reserve(limit);
}
void Effects::reset(bool restart) {
    for (auto& trail:wheel) trail={};
    for (auto& trail:film) trail={};
    for (auto& volume:emission) volume=0;
    motes.clear();
    if (restart) {
        cursor=0;
        marks.clear();
        trails.clear();
        seed=0x5d0c28u;
        seeded=false;
    }
}
float Effects::random() {
    seed=1664525u*seed+1013904223u;
    return float(seed>>8)/16777216.f;
}

void Effects::ink(const Track& track,Trace& t,const Wheel& w,Vec3 velocity,float strength,bool temporary) {
    bool paved=w.surface==Surface::Dry || w.surface==Surface::Wet;
    if (!paved || !w.contact || w.load<40 || t.surface!=w.surface) t={};
    if (!paved || !w.contact || w.load<40) return;
    t.surface=w.surface;
    t.amount=lerp(t.amount,strength,strength>t.amount?.33f:.15f);
    bool close=t.amount<.025f || w.speed<.75f;
    if (!t.open && close) return;
    Vec3 lateral=normalize(cross(w.n,velocity),t.across);
    if (dot(t.across,lateral)<0) lateral=-lateral;
    auto edge=[&](Vec3 p,Vec3 axis,float distance,float opacity) {
        Vec3 span=axis*.112f;
        return Edge{pavement(track,p-span),pavement(track,p+span),w.n,distance,opacity};
    };
    if (!t.open) {
        t.open=true;
        t.position=w.p;
        t.across=lateral;
        t.edge=edge(w.p,lateral,0,0);
        return;
    }
    float dist=length(w.p-t.position);
    if (dist>1.8f || (close && dist<.025f)) { t={}; return; }
    if (!close && dist<.19f) return;
    float opacity=temporary ? (w.surface==Surface::Wet?.34f:.63f) : .87f;
    float value=close?0.f:t.amount*opacity;
    Edge begin=t.edge;
    int pieces=int(std::ceil(dist/.38f));
    for (int j=1;j<=pieces;++j) {
        float f=float(j)/float(pieces);
        Vec3 p=lerp(t.position,w.p,f), axis=normalize(lerp(t.across,lateral,f));
        Edge next=edge(p,axis,begin.distance+f*dist,lerp(begin.opacity,value,f));
        Segment part{t.edge,next};
        if (temporary) {
            if (trails.size()<trailLimit)
                trails.push_back({part,0,w.surface==Surface::Wet});
        } else {
            if (marks.size()<capacity) marks.push_back(part);
            else marks[cursor]=part;
            cursor=(cursor+1)%capacity;
        }
        t.edge=next;
    }
    t.position=w.p;
    t.across=lateral;
    if (close) t={};
}

void Effects::spray(const Car& car,int index,Vec3 velocity,float strength) {
    const Wheel& w=car.wheels[index];
    if (!w.contact || w.load<80 || motes.size()>=limit) return;
    if (w.water>0) {
        // A wheel sweeps a ribbon of water each step. Fractional emission
        // credit keeps a continuous sheet without tying density to FPS.
        float speed=w.speed;
        if (speed<.65f) return;
        float width=car.body().tyreWidth;
        float slip=clamp(std::abs(w.slip)+std::abs(w.angle),0,1);
        float load=clamp(std::sqrt(w.load/(.25f*tune::mass*tune::gravity)),0,1.26f);
        float volume=width*speed*w.water*load*(1+.45f*slip); // displaced litres/s
        float flow=volume/(volume+13);
        float& credit=emission[index];
        credit+=dt*465*flow;
        Vec3 planar=velocity-w.n*dot(w.n,velocity);
        Vec3 direction=normalize(planar,car.forward());
        Vec3 outward=normalize(cross(w.n,direction),car.right());
        if ((dot(outward,car.right())>0)!=(index%2==1)) outward=-outward;
        float force=clamp(speed/27,.22f,1.26f);
        while (credit>=1) {
            credit-=1;
            if (motes.size()>=limit) continue;
            float kind=random(), side=random()-.5f;
            Vec3 start=w.p+outward*(side*width)-direction*(.055f+random()*speed*dt)+w.n*.047f;
            Vec3 v=planar*(.18f+.16f*random());
            Particle p{start,v,rgb(0xb2cbd8),0,.36f,.012f,0,.4f,tune::gravity,
                       Smoke,Spray::Drop,w.n,.047f};
            if (kind<.46f) {
                // Low outward fan. A few drops leave the inner shoulder.
                float out=(random()<.16f?-1.f:1.f)*(2.2f+random()*4.1f);
                p.velocity+=(outward*out+w.n*(.88f+random()*1.65f)-direction*2.7f)*force;
                p.life=.28f+.24f*random();
                p.radius=.007f+.012f*random();
                p.density=.38f+.25f*random();
            } else if (kind<.75f) {
                // Rearward strands break into smaller drops in flight.
                p.spray=Spray::Sheet;
                p.velocity+=(outward*(1.9f+3*side)+w.n*(2.f+2.2f*random())-
                    direction*(5.2f+4*random()))*force;
                p.radius=.024f+.027f*random();
                p.life=.26f+.18f*random();
                p.density=.26f+.11f*random();
            } else {
                p.spray=Spray::Mist;
                p.velocity+=(outward*(1.5f+6*side)+w.n*(2.1f+1.6f*random()))*force;
                p.life=.54f+.32f*random();
                p.radius=.084f+.053f*random();
                p.gravity=1.65f;
                p.expansion=.48f+.28f*random();
                p.density=.15f+.089f*random();
            }
            p.density*=.57f+.6f*flow;
            motes.push_back(p);
        }
        return; // water suppresses smoking rubber even under full lock
    }
    bool loose=w.surface==Surface::Grass || w.surface==Surface::Gravel;
    float action=loose?smooth((w.speed-2)/12):strength*strength*(1-w.wetness);
    if (action<.01f || random()>dt*action*53) return;
    float side=random()-.5f;
    Vec3 p=w.p+w.n*.058f+car.right()*(side*.206f);
    Vec3 v=car.v*(.11f+random()*.15f)+car.right()*(side*2.7f)+w.n*(.88f+random()*1.41f);
    v-=car.forward()*clamp(w.omega*.043f,-4.f,4.f);
    if (loose && random()<.23f) {
        motes.push_back({p,v*1.35f,rgb(0x75634f),0,.4f+random()*.23f,.025f,0,.98f,9.81f,Smoke});
    } else {
        Vec3 color=loose?rgb(0xd5b98c):rgb(0xced3db);
        motes.push_back({p,v,color,0,.58f+.4f*random(),.089f,.5f+random()*.28f,.26f,1.08f,Smoke});
    }
}
void Effects::collision(const Track& track,const Car& car) {
    if (car.impact<2.1f) return;
    Contact c=track.query(car.hit);
    float along=dot(car.v,c.road.f);
    if (Track::concrete(c.road) || std::abs(along)<5) return;
    Vec3 away=c.road.r*(c.lateral<0?1.f:-1.f);
    int count=int(clamp(3+car.impact*1.8f,4,36));
    for (int i=0;i<count && motes.size()<limit;++i) {
        Vec3 p=c.p+away*.045f+c.n*(.43f+random()*.17f);
        Vec3 velocity=away*(1+3*random())+c.road.f*(along*random()*.76f)+c.n*(5*random()-1);
        motes.push_back({p,velocity,{1,.46f+.42f*random(),.10f},0,.143f+.23f*random(),
                         .009f+.012f*random(),0,1,9.81f,Spark});
    }
}
void Effects::step(const Track& track,const Car& car) {
    constexpr Vec3 wind{1.45f,.40f,-.27f};
    if (!seeded) {
        seed^=uint32_t(car.model)*0x9e3779b9u;
        seeded=true;
    }
    for (auto& t:trails) t.age+=dt;
    std::erase_if(trails,[](const Trail& t){return t.age>=(t.wake?wakeLife:printLife);});
    // The vector is reserved to the hard limit. Fragment children are
    // appended after the current range and first advance on the next step.
    for (size_t j=0,count=motes.size();j<count;++j) {
        auto& p=motes[j];
        p.age+=dt;
        float drag=p.spray==Spray::Mist ? 4.7f : p.spray!=Spray::None ? 1.65f :
            p.gravity<3 ? 2.54f : .71f;
        p.velocity+=(wind-p.velocity)*(dt*drag);
        p.velocity.y-=p.gravity*dt;
        p.p+=p.velocity*dt;
        if (p.spray!=Spray::None) {
            // Integrate height against the local tangent plane, then test
            // the actual road triangles near impact on grades and cambers.
            float normalSpeed=dot(p.velocity,p.floorNormal);
            p.height+=normalSpeed*dt;
            if (normalSpeed<0 && p.height<.065f) {
                Contact c=track.query(p.p);
                p.floorNormal=c.n;
                p.height=dot(p.p-c.p,c.n);
                if (p.height<=0) { p.life=0; continue; }
            }
            if (p.spray==Spray::Sheet && p.age>.31f*p.life) {
                p.spray=Spray::Drop;
                p.radius*=.38f;
                p.density*=1.33f;
                const Particle strand=p;
                for (int k=0;k<2 && motes.size()<limit;++k) {
                    Particle child=strand;
                    child.velocity+=Vec3{random()-.5f,random()*.7f-.35f,random()-.5f}*3;
                    child.radius*=.55f+random()*.4f;
                    child.life+=.09f*random();
                    motes.push_back(child);
                }
            }
        } else if (p.velocity.y<0 && p.gravity>=3) {
            auto c=track.query(p.p);
            if (p.p.y<c.p.y) {
                p.p=c.p+c.n*.01f;
                p.velocity=(p.velocity-c.n*(1.34f*dot(p.velocity,c.n)))*.63f;
                p.life=std::min(p.life,p.age+.079f);
            }
        }
    }
    std::erase_if(motes,[](const Particle& p){return p.age>=p.life;});
    for (int i=0;i<4;++i) {
        const auto& w=car.wheels[i];
        Vec3 velocity=car.v+cross(car.w,w.p-car.p);
        float skid=std::hypot(w.slip*.71f,w.angle);
        float amount=smooth((skid-.058f)/.167f)*smooth((w.speed-1.6f)/4.2f);
        amount*=std::min(1.f,std::sqrt(w.load/3200.f));
        float print=w.water>0 ? w.water/(w.water+.65f) : w.wetness*w.wetness*.76f;
        ink(track,film[i],w,velocity,print,true);
        ink(track,wheel[i],w,velocity,w.water>0?0:amount,false);
        spray(car,i,velocity,amount);
    }
    collision(track,car);
}

void Effects::render(const Track& track,Frame& frame,Info& info) {
    frame.fx.v.clear();
    frame.fx.i.clear();
    info.decals=info.particles=0;
    render(track,frame,info,frame.car);
}

void Effects::render(const Track& track,Frame& frame,Info& info,const Car& car) {
    const Camera& cam=frame.camera;
    Mesh& dst=frame.fx;
    info.decals+=int(marks.size()+trails.size());
    info.particles+=int(motes.size());
    auto drawStrip=[&](const Segment& segment,float fade,float spread,bool wake) {
        auto insert=[&](const Edge& e) {
            // The crest breaks unevenly along the tire path. Use the same
            // spatial phases on adjacent strip ends, independent of the view.
            float crest=wake ? .62f*std::sin(e.distance*4.8f)+.38f*std::sin(e.distance*13.9f) : 0;
            Vec3 inkColor={e.opacity*fade*(wake?.88f+.41f*crest:1.f),wake?1.f:0.f,0};
            Vec3 extra=(e.right-e.left)*(spread*(1+.36f*crest));
            dst.add({e.left-extra,e.normal,inkColor,Skid,{0,e.distance}});
            dst.add({e.right+extra,e.normal,inkColor,Skid,{1,e.distance}});
        };
        auto k=uint32_t(dst.v.size());
        insert(segment.a);
        insert(segment.b);
        dst.tri(k,k+2,k+1);
        dst.tri(k+1,k+2,k+3);
    };
    // At 19 cm minimum spacing the ring holds over two laps of continuous
    // sliding on all four wheels. Fade the oldest 512 before reusing a slot.
    for (size_t j=0;j<marks.size();++j) {
        const auto& segment=marks[j];
        Vec3 relative=segment.a.left-cam.p;
        float d2=length2(relative);
        if (d2>125*125 || dot(relative,cam.f)<-.5f) continue;
        size_t remaining=(j+capacity-cursor)%capacity;
        float fade=smooth(float(remaining)/512)*smooth((125-std::sqrt(d2))*.025f);
        drawStrip(segment,fade,0,false);
    }
    for (const Trail& trail:trails) {
        Vec3 relative=trail.ink.a.left-cam.p;
        if (length2(relative)>78*78 || dot(relative,cam.f)<-.5f) continue;
        float phase=trail.age/(trail.wake?wakeLife:printLife);
        drawStrip(trail.ink,1-smooth(phase),trail.wake?phase*1.72f:0,trail.wake);
    }
    if (dot(car.p-cam.p,cam.f)>-3) {
        Vec3 floor=car.p-car.up()*tune::ride;
        float height=std::max(0.f,floor.y-track.query(floor).p.y);
        const Body& body=car.body();
        shade(track,dst,floor,car.right()*(body.halfWidth*1.51f),
              car.forward()*(body.halfLength*1.27f),6,12,.84f/(1+3*height));
        for (auto& w:car.wheels) {
            if (w.contact) shade(track,dst,w.p,car.right()*(body.tyreWidth*1.03f),
                                 car.forward()*.447f,2,3,.89f);
        }
    }

    // Back-to-front compositing with depth tests against opaque geometry. Sort
    // indices so particle integration and emission order stay camera independent.
    struct Visible { float depth; int index; };
    std::array<Visible,limit> order;
    size_t count=0;
    for (size_t i=0;i<motes.size();++i) {
        float d=dot(motes[i].p-cam.p,cam.f);
        if (d>=.15f && d<=115) order[count++]={d,int(i)};
    }
    std::sort(order.begin(),order.begin()+count,[](Visible a,Visible b){
        return a.depth>b.depth;
    });
    for (size_t j=0;j<count;++j) {
        const Particle& p=motes[order[j].index];
        float distance=order[j].depth;
        float life=p.age/p.life, r=p.radius+p.age*p.expansion;
        float alpha=p.density*(1-smooth(life))*smooth((distance-.15f)*.7f);
        bool wet=p.spray!=Spray::None;
        if (wet) {
            alpha*=smooth(p.height/r)*(1-smooth((distance-31)/83));
            r*=.8f+.64f*smooth(distance/31);
        }
        Vec3 x=cam.r*r,y=cam.u*r;
        if (p.type==Spark || p.spray==Spray::Drop || p.spray==Spray::Sheet) {
            Vec3 v=p.velocity-cam.f*dot(cam.f,p.velocity);
            float stretch=p.spray==Spray::Sheet ? 2.1f*r : r;
            x=normalize(v,cam.r)*(stretch+(wet?.006f:.009f)*length(v));
            y=normalize(cross(cam.f,x),cam.u)*r;
        }
        // The particle shader gets a stable offset and the normalized age so
        // the vapour can evolve without sliding across the camera-facing quad.
        Vec3 n={alpha,p.life*(wet?-127.f:127.f),life};
        auto k=dst.add({p.p-x-y,n,p.color,p.type,{0,0}});
        dst.add({p.p+x-y,n,p.color,p.type,{1,0}});
        dst.add({p.p+x+y,n,p.color,p.type,{1,1}});
        dst.add({p.p-x+y,n,p.color,p.type,{0,1}});
        dst.tri(k,k+1,k+2);
        dst.tri(k,k+2,k+3);
    }
}
}
