#include "competition.h"

namespace astra {
namespace {
constexpr float dt=float(tickSeconds);

// A two-body contact manifold in the common road plane. Top and bottom
// limits keep different levels of the road independent. The solver uses
// the same mass and yaw inertia as the four wheel integrator.
struct Box {
    Vec3 axis[2];
    float size[2];
    Box(const Car& car, Vec3 up) {
        axis[0]=normalize(cross(up,car.forward()),car.right());
        axis[1]=cross(axis[0],up);
        size[0]=car.body().halfWidth;
        size[1]=car.body().halfLength;
    }
    float radius(Vec3 axisDirection) const {
        return size[0]*std::abs(dot(axis[0],axisDirection))+
               size[1]*std::abs(dot(axis[1],axisDirection));
    }
};

struct ContactPoint {
    Vec3 armA,armB;
    float target,normal{},friction{};
};

bool collide(Car& a, Car& b) {
    Vec3 between=b.p-a.p;
    if (length2(between)>30) return false;
    Vec3 up=normalize(a.up()+b.up());
    if (up.y<.85f) up={0,1,0};
    if (std::abs(dot(between,up))>1.3f) return false;
    Box boxes[2]={{a,up},{b,up}};
    int ref=0,edge=0;
    float depth=1.e6f;
    Vec3 n{};
    for (int i=0;i<2;++i) for (int j=0;j<2;++j) {
        Vec3 axis=boxes[i].axis[j];
        float offset=dot(axis,between);
        float overlap=boxes[i].size[j]+boxes[1-i].radius(axis)-std::abs(offset);
        if (overlap<0) return false;
        if (overlap<depth) {
            depth=overlap;
            ref=i;
            edge=j;
            n=offset>0 ? axis : -axis;
        }
    }

    // Clip the incident edge against both side planes of the reference
    // face. Keeping both points avoids spurious spin on square impacts.
    const Box &face=boxes[ref], &other=boxes[1-ref];
    Vec3 axis=ref ? -n : n;
    Vec3 origin=(ref?b.p:a.p)+axis*face.size[edge];
    int id=std::abs(dot(axis,other.axis[0]))>std::abs(dot(axis,other.axis[1]))?0:1;
    Vec3 center=(ref?a.p:b.p)-other.axis[id]*std::copysign(other.size[id],dot(axis,other.axis[id]));
    Vec3 side=face.axis[1-edge], along=other.axis[1-id];
    float u=dot(center-origin,side), v=dot(along,side);
    float hi=other.size[1-id],lo=-hi;
    if (std::abs(v)>.00001f) {
        float bound=face.size[1-edge]/std::abs(v);
        lo=clamp(-u/v-bound,lo,hi);
        hi=clamp(-u/v+bound,lo,hi);
    }
    ContactPoint points[2]{};
    int count=0;
    for (float end : {lo,hi}) {
        Vec3 p=center+along*end;
        float d=dot(p-origin,axis);
        if (d>.0001f) continue;
        p-=axis*(.5f*d);
        Vec3 ra=p-a.p,rb=p-b.p;
        Vec3 closing=a.v+cross(a.w,ra)-b.v-cross(b.w,rb);
        float approach=std::max(0.f,dot(closing,n));
        points[count++]={ra,rb,.055f*std::max(approach-.5f,0.f)};
        for (auto car : {&a,&b}) if (approach>car->impact) {
            car->impact=approach;
            car->hit=p;
        }
        if (hi-lo<.005f) break;
    }
    for (int pass=0;pass<8;++pass) for (int j=0;j<count;++j) {
        auto& p=points[j];
        auto impulse=[&](Vec3 dir, float bias, float& total, float low, float high) {
            float ra=dot(up,cross(p.armA,dir));
            float rb=dot(up,cross(p.armB,dir));
            float effective=2/tune::mass+(ra*ra+rb*rb)/tune::yawInertia;
            float relative=dot(b.v-a.v,dir)+rb*dot(up,b.w)-ra*dot(up,a.w);
            float change=clamp(total+(bias-relative)/effective,low,high)-total;
            total+=change;
            Vec3 kick=dir*(change/tune::mass);
            a.v-=kick;
            b.v+=kick;
            a.w-=up*(change*ra/tune::yawInertia);
            b.w+=up*(change*rb/tune::yawInertia);
        };
        impulse(n,p.target,p.normal,0,1.e6f);
        float limit=.32f*p.normal;
        impulse(cross(up,n),0,p.friction,-limit,limit);
    }
    Vec3 push=n*((depth+.0004f)*.5f);
    a.p-=push;
    b.p+=push;
    return true;
}

float difference(float s, float base, float length) {
    return std::remainder(s-base,length);
}
}

unsigned resolveContacts(const Track& track, Race (&drivers)[4], const Vec3 (&previous)[4]) {
    // Split relative translation into <= 15 cm segments near another car.
    // Preserve the integrated suspension and barrier corrections, then apply
    // the collision velocity change for the remainder of this physics tick.
    int steps=0;
    Vec3 travel[4],velocity[4],integrated[4];
    for (int i=0;i<4;++i) {
        const Car& car=drivers[i].car;
        integrated[i]=car.p;
        travel[i]=car.p-previous[i];
        velocity[i]=car.v;
        for (int j=0;j<i;++j) {
            float motion=length(travel[i]-travel[j]);
            if (length(car.p-drivers[j].car.p)>5.5f+motion) continue;
            steps=std::max(steps,1+int(motion/.15f));
        }
    }
    if (!steps) return 0;
    steps=std::min(16,steps);
    unsigned touched=0;
    bool movedByContact[4]{};
    if (steps>1) for (int i=0;i<4;++i) drivers[i].car.p=previous[i];
    for (int j=0;j<steps;++j) {
        if (steps>1) for (int i=0;i<4;++i) {
            Car& car=drivers[i].car;
            car.p+=(travel[i]+(car.v-velocity[i])*dt)/float(steps);
        }
        // Alternate pair and rail constraints for queues and wall squeezes.
        for (int pass=0;pass<10;++pass) {
            bool moved[4]{};
            unsigned hit=0;
            for (int a=0;a<4;a++) for (int b=a+1;b<4;b++)
                if (collide(drivers[a].car,drivers[b].car)) {
                    moved[a]=moved[b]=true;
                    movedByContact[a]=movedByContact[b]=true;
                    hit|=1u<<(a*4+b);
                }
            if (!hit) break;
            touched|=hit;
            for (int i=0;i<4;++i)
                if (moved[i]) resolveRails(drivers[i].car,track);
        }
    }
    // Interpolation during the narrow phase must not change the path of
    // an uninvolved car, even by round-off.
    if (steps>1) for (int i=0;i<4;i++)
        if (!movedByContact[i]) drivers[i].car.p=integrated[i];
    return touched;
}

void Competition::start(const Track& track, uint32_t seed) {
    *this=Competition{};
    for (int i=0;i<4;i++) {
        float s=-16.5f+4*i;
        drivers[i].grid(track,i,s,i%2 ? -2.2f : 2.2f);
        ai[i].plan(track,drivers[i],i,seed);
        for (int j=i+1;j<4;++j) passSide[i][j]=-1;
    }
    classify();
}

bool Competition::reset(const Track& track, int id) {
    Race& r=drivers[id];
    if (paused || done || r.finished || r.countdown>0) return false;
    // Search backwards only. Consider approach velocity as well as parked
    // neighbours. A delayed retry is preferable to a dangerous reset.
    float anchor=r.distance-std::max(0.f,r.progress-r.safeProgress);
    for (float back=2;back<=44;back+=3) {
        for (float x : {0.f,3.35f,-3.35f}) {
            float target=anchor-back;
            bool clear=true;
            for (int j=0;j<4;++j) if (j!=id) {
                const Car& other=drivers[j].car;
                auto q=track.query(other.p);
                float s=difference(q.road.s,target,track.length);
                float closing=dot(other.v,q.road.f);
                float predicted=s+closing*1.35f;
                float side=q.lateral+clamp(dot(other.v,q.road.r),-4,4);
                if (std::min(s,predicted)<7 && std::max(s,predicted)>-7 &&
                    std::min(side,q.lateral)<x+3.1f && std::max(side,q.lateral)>x-3.1f)
                    clear=false;
            }
            if (!clear) continue;
            r.respawn(track,target,x);
            auto& d=ai[id];
            d.goal=d.lane=x;
            d.stalled=d.reverse=d.rethink=d.stuck=d.hold=0;
            d.anchor=r.distance;
            d.recovering=false;
            ++resets;
            classify();
            return true;
        }
    }
    return false;
}

void Competition::classify() {
    // Preserve road order separately from corrected standings. Sort after
    // every driver has advanced so a same-tick finish uses plane fractions.
    for (int i=0;i<4;i++) {
        Race& a=drivers[i];
        order[i]=i;
        if (!a.finished) continue;
        a.place=1;
        for (int j=0;j<4;j++) {
            const Race& b=drivers[j];
            if (b.finished && (b.total<a.total || (b.total==a.total && j<i))) ++a.place;
        }
    }
    std::sort(order,order+4,[&](int i,int j) {
        const Race &a=drivers[i], &b=drivers[j];
        if (a.finished!=b.finished) return a.finished;
        if (!a.finished) return a.distance==b.distance ? i<j : a.distance>b.distance;
        double gap=(a.total+a.penalty)-(b.total+b.penalty);
        return gap==0 ? a.place<b.place : gap<0;
    });
    for (int k=0;k<4;k++) rank[order[k]]=k+1;
}

void Competition::step(const Track& track, Input player, bool autoDrive) {
    if (paused || done) return;
    if (drivers[0].countdown>0) {
        for (Race& r:drivers) r.advanceClock();
        return;
    }
    Traffic traffic[4]{};
    Input keys[4]{};
    Vec3 previous[4];
    for (int i=0;i<4;++i) {
        auto& r=drivers[i];
        auto& d=ai[i];
        if ((i || autoDrive) && !r.finished && d.recovering)
            reset(track,i);
        const Car& c=r.car;
        previous[i]=c.p;
        auto& t=traffic[i];
        t.road=track.query(c.p);
        t.speed=dot(c.v,t.road.road.f);
        t.lateralSpeed=dot(c.v,t.road.road.r);
        t.intent=(i || autoDrive || r.finished)?d.goal:t.road.lateral;
        t.radius=c.body().halfLength;
    }
    for (int i=0;i<4;i++) {
        auto& r=drivers[i];
        keys[i]=(i || autoDrive || r.finished)
            ? driving(track,ai[i],r,i,traffic,elapsed) : player;
        r.advanceClock();
        r.car.step(track,keys[i]);
    }
    elapsed+=tickSeconds;
    unsigned hit=resolveContacts(track,drivers,previous);
    int arrived=0;
    for (int i=0;i<4;++i) {
        Race& r=drivers[i];
        r.checkProgress(track,previous[i],r.car.p);
        if (r.finished) ++arrived;
        bool outside=std::abs(traffic[i].road.lateral)>Track::width;
        if (outside && !offTrack[i]) ++incidents;
        offTrack[i]=outside;
    }
    for (int i=0;i<4;i++) for (int j=i+1;j<4;++j) {
        if (hit&(1u<<(4*i+j))) {
            if (cool[i][j]<=0) ++contacts;
            cool[i][j]=.5f;
        } else cool[i][j]-=dt;
        const Race &a=drivers[i], &b=drivers[j];
        float diff=a.distance-b.distance;
        if (std::abs(diff)>4.8f && !a.finished && !b.finished) {
            int side=diff>0?1:-1;
            if (side!=passSide[i][j]) ++passes;
            passSide[i][j]=side;
        }
    }
    if (drivers[0].finished) {
        double deadline=drivers[0].total+30;
        remaining=deadline-elapsed;
        if (remaining<1.e-9) remaining=0;
        done=arrived==4 || remaining<=0;
        if (remaining<=0) for (Race& r:drivers) {
            if (!r.finished || r.total>deadline) {
                r.finished=false;
                r.dnf=true;
            }
        }
    }
    classify();
}
}

