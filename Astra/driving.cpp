#include "competition.h"

namespace astra {
namespace {
constexpr float dt=float(tickSeconds);
struct Skill {
    float pace,margin,delay,error,power,avoidWater;
};
// Margin is extra braking distance at 100 km/h. Only driver inputs vary.
constexpr Skill skills[]={
    {.94f, 4.f,.15f,.14f,.95f,.65f}, // test driver
    {.97f, 2.f,.10f,.08f,1.0f,1.0f}, // blue
    {.91f, 7.f,.20f,.20f,.89f,.6f},  // green
    {.84f,14.f,.32f,.38f,.76f,.1f}   // yellow
};

float moveToward(float a,float b,float step) {
    return a+clamp(b-a,-step,step);
}

float sample(const Track& track, const Driver& d, float s, float LinePoint::*member) {
    s-=track.length*std::floor(s/track.length);
    float u=s/track.spacing;
    int i=std::min(int(u),int(d.line.size())-2);
    return lerp(d.line[i].*member,d.line[i+1].*member,u-i);
}

struct Neighbour {
    float gap,speed,side,predicted,room;
};

// Consider the inside, centre, and outside lanes. Predict in road coordinates
// so a car around a bend is relevant and a car on the return leg isn't.
float trafficPlan(const Track& track,Driver& d,const Traffic* scene,int id,float freeLine,float v,float planned) {
    const auto& me=scene[id];
    Neighbour cars[3]{};
    int count=0;
    for (int i=0;i<4;i++) if (i!=id && scene[i].radius>0) {
        const auto& c=scene[i];
        float ds=std::remainder(c.road.road.s-me.road.road.s,track.length);
        float speed=std::max(0.f,c.speed);
        float braking=std::max(0.f,(v*v-speed*speed)/10.f);
        float catchUp=speed<.48f*v ? braking : std::min(braking,1.15f*(v-speed));
        if (ds>13+.28f*v+catchUp || ds< -12-std::max(0.f,(speed-v)*1.35f)) continue;
        float predicted=c.road.lateral+clamp(c.lateralSpeed*.48f,-.7f,.7f);
        predicted=lerp(predicted,c.intent,.4f);
        cars[count++]={ds,speed,c.road.lateral,predicted,me.radius+c.radius};
    }
    d.hold=std::max(0.f,d.hold-dt);
    if (!count) {
        if (d.hold<=0) d.goal=freeLine;
        return 80;
    }
    float here=me.road.lateral;
    float best=1.e7f, lane=d.goal;
    for (float x : {-3.04f,0.f,3.04f}) {
        float cost=.35f*std::abs(x-freeLine)+.76f*std::abs(x-here)+
            (d.hold>0?4.f:1.f)*std::abs(x-d.goal);
        for (int j=0;j<count;j++) {
            const auto& n=cars[j];
            float dx=x-n.predicted;
            float future=n.gap+(n.speed-v)*1.5f;
            bool nextTo=std::abs(n.gap)<7 || (future<7 && n.gap>0) || (future>-7 && n.gap<0);
            // Never cross another lane in use beside us. Yield to traffic
            // ahead if a third car blocks the exit of a proposed pass.
            if (nextTo && std::abs(n.side-here)>1.65f && dx*(here-n.side)<=0) cost+=140;
            float space=std::abs(dx);
            if (space<2.8f) {
                if (std::abs(n.gap)<7 && std::abs(n.side-here)>1.65f) cost+=120;
                if (n.gap>0 && (n.speed<v+.8f || n.gap<12)) cost+=18+4*(2.8f-space);
                if (n.gap<=0 && n.speed>v+.3f && std::abs(n.side-here)>1.65f) cost+=9;
            }
        }
        if (cost<best) { best=cost; lane=x; }
    }
    if (std::abs(lane-d.goal)>.9f) d.hold=1.25f;
    d.goal=lane;
    float limit=80;
    for (int j=0;j<count;j++) {
        const auto& n=cars[j];
        if (n.gap<=0) continue;
        float clear=std::abs(n.side-here);
        float toward=std::abs(n.predicted-lane);
        float gap=n.gap-n.room;
        float closing=v-n.speed;
        // Fast arrivals need reserve lateral grip to hold a wider line.
        if (closing>10 && gap<closing*2.7f && toward>2.65f) {
            limit=std::min(limit,planned*.85f);
            if (std::abs(lane)>2 && std::abs(n.side)<1)
                d.goal=std::copysign(3.55f,lane);
        }
        bool separating=toward>2.65f && (lane-n.predicted)*(here-n.side)>=-.3f;
        float toPass=std::max(0.f,2.7f-clear)/2.f+.3f;
        if (separating && (clear>2.5f || gap>1+std::max(0.f,closing)*toPass)) continue;
        if (clear>2.7f && (toward>2.4f || gap<2)) continue;
        float buffer=separating?1.f:2.6f+.24f*v;
        float safe=std::sqrt(std::max(0.f,n.speed*n.speed+10.f*(gap-buffer)));
        safe=std::min(safe,std::max(0.f,n.speed+(gap-buffer)*.9f));
        limit=std::min(limit,safe);
    }
    return limit;
}
}

void Driver::plan(const Track& track, const Race& race, int skill, uint32_t seed) {
    *this=Driver{};
    profile=skill;
    // A deterministic phase independent of any visual random stream.
    uint32_t h=seed*2654435761u+1013904223u;
    phase=(h>>8)*(2*pi/16777216.f);
    lane=track.query(race.car.p).lateral;
    goal=std::abs(lane)>1.5f?std::copysign(3.04f,lane):0.f;
    anchor=race.distance;
    const auto& style=skills[profile];
    int n=int(track.rows.size())-1;
    line.resize(n+1);
    auto point=[&](int i)->LinePoint& {return line[(i+n)%n];};
    auto water=[&](const Road& r,float x) {
        float half=race.car.body().halfTrack;
        return std::max(Track::waterDepth(r,x-half),Track::waterDepth(r,x+half));
    };
    std::vector<float> raw(n);
    for (int i=0;i<n;++i) {
        const Road& r=track.rows[i];
        LinePoint& a=line[i];
        a.curvature=r.curvature;
        a.grade=r.f.y;
        a.bank=r.r.y;
        a.bound=r.width-race.car.body().halfWidth-.65f;
        // Approach from outside and turn in towards the apex. Compare
        // alternative wet lines at both wheel tracks before smoothing.
        float nearBends=track.rows[(i+n-24)%n].curvature+track.rows[(i+24)%n].curvature;
        float desired=clamp(150*r.curvature-52*nearBends,-1.7f,1.7f);
        float best=1.e6f;
        for (int k=-5;k<=5;++k) {
            float x=clamp(desired+k*.52f,-a.bound,a.bound);
            float cost=(x-desired)*(x-desired)+water(r,x)*style.avoidWater;
            if (cost<best) { raw[i]=x; best=cost; }
        }
    }
    constexpr int radius=17;
    for (int i=0;i<n;++i) {
        auto& a=line[i];
        float weight=0;
        for (int k=-radius;k<=radius;++k) {
            float w=1+std::cos(k*pi/radius);
            a.offset+=w*raw[(i+n+k)%n];
            weight+=w;
        }
        a.offset/=weight;
        a.water=water(track.rows[i],a.offset);
        float mu=tune::grip(a.water,35).lateral;
        float bank=a.curvature>0?a.bank:-a.bank;
        float lateral=tune::gravity*(.91f*mu-bank);
        float curve=std::abs(a.curvature)/std::max(.75f,1-a.curvature*a.offset);
        a.speed=style.pace*std::min(65.f,std::sqrt(lateral/std::max(.0001f,curve)));
    }
    // Closed loop velocity envelope v^2 <= v0^2 + 2 a ds. Rearward
    // braking constraints include gradient and predicted tyre grip.
    for (int j=0;j<2;++j) for (int i=n-1;i>=0;--i) {
        auto& a=line[i];
        float speed=point(i+1).speed;
        float decel=tune::gravity*(.70f*tune::grip(a.water,speed).longitudinal+a.grade);
        a.speed=std::min(a.speed,std::sqrt(speed*speed+2*decel*track.spacing));
    }
    for (int j=0;j<2;++j) for (int i=0;i<n;++i) {
        auto& a=line[i];
        float speed=point(i-1).speed;
        float accel=std::max(.7f,style.power*std::min(5.8f,135.f/speed)-tune::gravity*a.grade);
        a.speed=std::min(a.speed,std::sqrt(speed*speed+2*accel*track.spacing));
    }
    line[n]=line[0];
}

Input driving(const Track& track,Driver& d,const Race& r,int id,const Traffic* scene,double elapsed) {
    const auto& style=skills[d.profile];
    const Car& c=r.car;
    const Contact& q=scene[id].road;
    const Road& road=q.road;
    float s=road.s,v=c.speed();
    Input result{};
    result.analog=true;
    if (elapsed<style.delay) { result.hand=true; return result; }
    // Launch, planning decisions and line choice depend on skill, but
    // stability feedback and emergency collision avoidance always run at 120 Hz.
    float ahead=5.f+v*.49f;
    float phase=d.phase+s*(2*pi/track.length);
    float error=style.error*(std::sin(phase*17.f)+.53f*std::cos(phase*9.f));
    if (d.profile==3) {
        float lapse=std::max(0.f,std::cos(phase*3));
        error+=.62f*lapse*lapse*lapse*lapse*std::sin(phase*11);
    }
    float freeLine=sample(track,d,s+ahead,&LinePoint::offset)+error;
    float limit=trafficPlan(track,d,scene,id,freeLine,v,d.target);
    d.lane=moveToward(d.lane,d.goal,(1.95f+.007f*v)*dt);
    float bound=sample(track,d,s+ahead,&LinePoint::bound);
    float desired=clamp(d.lane,-bound,bound);
    // Anticipate lateral run-out when changing lane in a corner. Aim
    // inward before an unloaded outer tyre reaches the shoulder.
    float forecast=q.lateral+.85f*scene[id].lateralSpeed;
    desired-=clamp(forecast-clamp(forecast,-3.3f,3.3f),-1.f,1.f);
    auto aim=track.at(s+ahead);
    Vec3 point=aim.p+aim.r*desired;
    float speedAlong=dot(c.v,c.forward());
    float slip=std::atan2(dot(c.v,c.right()),std::max(5.f,speedAlong));
    float yaw=dot(c.w,c.up());
    float facing=dot(c.forward(),road.f);
    float curvature=dot(c.right(),point-c.p)*2/(ahead*ahead);
    float correction=clamp(-.07f*slip-.115f*(yaw-v*road.curvature),-.06f,.06f);
    if (std::abs(slip)>.055f) correction+=.8f*(slip-clamp(slip,-.055f,.055f));
    result.steering=clamp(2*c.body().halfBase*curvature+correction,-tune::maxSteer,tune::maxSteer);
    d.rethink-=dt;
    if (d.rethink<=0) {
        d.rethink+=style.delay;
        float margin=v*(style.margin/27.78f+style.delay*.5f);
        float speed=sample(track,d,s,&LinePoint::speed);
        d.target=std::min(speed,sample(track,d,s+margin,&LinePoint::speed));
    }
    float target=std::min(d.target,limit);
    if (std::abs(d.lane)>2.f) target*=.96f;
    if (std::abs(forecast)>3.9f && d.lane*road.curvature<0) target*=.92f;
    if (std::abs(d.goal-q.lateral)>2.f && std::abs(road.curvature)>.002f) target*=.93f;
    if (r.finished) target=std::min(target,24.f);
    if (std::abs(q.lateral)>4.4f || facing<.85f) target=std::min(target,13.f);
    if (std::abs(slip)>.2f || std::abs(yaw)>1.f) target=std::min(target,8.f);
    if (facing<-.2f) target=0;
    float delta=target-v;
    if (delta>.08f) result.throttle=style.power*clamp(delta*.8f,0,1);
    if (delta<-.12f) result.pedal=clamp(-delta*.88f,0,1);
    if (target<.5f && speedAlong<.6f) { result.pedal=0; result.hand=true; }

    // A stalled driver tries a short controlled reverse with opposite lock,
    // braking to a stop before pulling away. A failed attempt queues a
    // traffic-checked recovery using exactly the player's penalty pathway.
    if (!r.finished) {
        if (r.distance>d.anchor+3 && !r.wrongWay && c.gear>0 && facing>.7f) {
            d.anchor=r.distance;
            d.stalled=d.stuck=0;
        }
        d.stuck+=dt;
        if ((std::abs(scene[id].speed)<1 || facing<.25f) && d.reverse<=0) d.stalled+=dt;
        else d.stalled=0;
        if (!r.valid || d.stuck>9) d.recovering=true;
        if (d.stalled>1.8f || (d.stuck>4.f && d.stuck<4.f+dt)) {
            d.reverse=1.85f;
            d.stalled=0;
        }
        if (d.reverse>0) {
            d.reverse=std::max(0.f,d.reverse-dt);
            result.hand=false;
            result.steering=-std::copysign(tune::maxSteer,result.steering);
            bool clear=true;
            for (int j=0;j<4;++j) if (j!=id && scene[j].radius>0) {
                const auto& car=scene[j];
                Vec3 offset=car.road.p-q.p;
                Vec3 velocity=car.road.road.f*car.speed+car.road.road.r*car.lateralSpeed;
                for (float time : {0.f,.25f,.5f,.75f,1.f}) {
                    Vec3 diff=offset+velocity*time;
                    float gap=dot(diff,c.forward());
                    if (gap<0 && gap>-9 && std::abs(dot(diff,c.right()))<2.8f) clear=false;
                }
            }
            result.throttle=(d.reverse<.55f || (!clear && speedAlong<-.15f))? .6f:0;
            result.pedal=(clear && d.reverse>=.55f && speedAlong> -3)? .7f:0;
        }
    }
    return result;
}
}



