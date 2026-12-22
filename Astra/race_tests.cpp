#include "competition.h"
#include <cstdio>

namespace astra {
namespace {
struct Checks {
    int passed{}, total{};
    void require(bool ok, const char* message) {
        ++total;
        if (ok) ++passed;
        std::printf("[%s] %s\n",ok?"PASS":"FAIL",message);
    }
};

void contactTests(Checks& out) {
    Track flat(Surface::Dry);
    Race r[4];
    auto put=[&](int i,float x,float z,float vx,float vz) {
        Car& c=r[i].car;
        c.model=i;
        c.reset(flat.at(z));
        c.p.x=x;
        c.v={vx,0,vz};
        for (auto& wheel:c.wheels) wheel.omega=vz/tune::radius;
    };
    auto advance=[&](bool brake=false) {
        Vec3 old[4];
        for (int i=0;i<4;i++) {
            Car& c=r[i].car;
            old[i]=c.p;
            c.step(flat,{false,brake && i==1});
        }
        return resolveContacts(flat,r,old);
    };
    put(2,0,100,0,0);
    put(3,0,140,0,0);
    put(0,0,0,0,46);
    put(1,0,7,0,29);
    unsigned hit=0;
    for (int i=0;i<40;i++) hit|=advance(true);
    const auto &a=r[0].car,&b=r[1].car;
    out.require(hit && b.p.z-a.p.z>4.48f && b.speed()>30 && a.speed()<40 &&
        std::abs(a.w.y)<.05f && std::abs(b.w.y)<.05f,
        "Rear-end impact under heavy braking transfers momentum without artificial spin");

    put(0,-1.05f,0,8,36);
    put(1,1.05f,2,-3,31);
    hit=0;
    for (int i=0;i<12 && !hit;i++) hit|=advance();
    out.require(hit && a.v.x<7 && b.v.x> -2 && std::abs(a.w.y)+std::abs(b.w.y)>.2f &&
                length2(a.v)+length2(b.v)<8*8+36*36+3*3+31*31,
                "Glancing side impact transfers yaw with bounded kinetic energy");
    put(0,4.52f,0,15,20);
    put(1,6.58f,0,0,20);
    float edge=0;
    hit=0;
    for (int i=0;i<120;i++) {
        hit|=advance();
        float extent=b.body().halfWidth*std::abs(b.right().x)+b.body().halfLength*std::abs(b.forward().x);
        edge=std::max(edge,b.p.x+extent);
    }
    out.require(hit && edge<Track::wall+.002f && b.p.x>a.p.x+1.97f && a.speed()<25.1f,
                "Two-car wall pinch resolves both rail and car constraints");
    for (int i=0;i<4;i++) put(i,0,i*5.f,0,i==0?68.f:0.f);
    hit=0;
    bool ordered=true;
    for (int i=0;i<120;i++) {
        hit|=advance();
        for (int j=1;j<4;j++) {
            const Car &u=r[j-1].car,&v=r[j].car;
            ordered &= v.p.z-u.p.z>u.body().halfLength+v.body().halfLength-.02f &&
                       std::isfinite(v.speed()) && v.speed()<68;
        }
    }
    constexpr unsigned chain=(1u<<1)|(1u<<6)|(1u<<11);
    out.require((hit&chain)==chain && ordered && r[3].car.speed()>8 && a.speed()<30,
                "Four-car pileup from 244.8 km/h keeps body order and finite speeds");

    put(0,0,0,0,68);
    put(1,0,4.6f,0,-68);
    Vec3 old[4];
    for (int i=0;i<4;++i) {
        old[i]=r[i].car.p;
        r[i].car.p+=r[i].car.v*float(tickSeconds);
    }
    hit=resolveContacts(flat,r,old);
    out.require(hit && b.p.z-a.p.z>4.48f && a.v.z<0 && b.v.z>0 &&
                std::abs(a.v.z+b.v.z)<.001f && a.speed()<5,
                "Head-on substeps preserve equal and opposite impulses without tunneling");
}

void ruleTests(Checks& out,const Track& track) {
    Competition g;
    g.start(track);
    Vec3 grid[4];
    bool good=true;
    for (int i=0;i<4;i++) {
        grid[i]=g.drivers[i].car.p;
        good &= g.rank[i]==4-i && g.drivers[i].car.model==i;
        for (const auto& w:g.drivers[i].car.wheels) good &= w.contact && w.load>1000;
        if (i>=2) good &= length(grid[i]-grid[i-2])>=2*g.drivers[i].car.body().halfLength+2;
    }
    for (int j=0;j<360;j++) g.step(track,{true});
    for (int i=0;i<4;i++)
        good &= length2(g.drivers[i].car.p-grid[i])==0 && g.drivers[i].car.speed()==0 &&
                !g.drivers[i].started && g.drivers[i].next==0 && g.drivers[i].countdown==0;
    out.require(good && g.elapsed==0,"Staggered grid, loaded tyres, four restrained cars for 360 ticks");
    for (int k=0;k<200;k++) g.step(track,{true});
    out.require(g.drivers[3].started && g.drivers[3].next==1 && !g.drivers[0].started &&
                g.drivers[3].total>g.drivers[3].time && g.drivers[0].time==0,
                "Independent first start-line crossings, grid run excluded from lap time");
    g.paused=true;
    Competition before=g;
    for (int k=0;k<500;k++) g.step(track,{true});
    bool frozen=!g.reset(track) && g.elapsed==before.elapsed;
    for (int i=0;i<4;i++)
        frozen &= length2(g.drivers[i].car.p-before.drivers[i].car.p)==0 &&
                  g.drivers[i].time==before.drivers[i].time && g.ai[i].stuck==before.ai[i].stuck;
    out.require(frozen,"Pause holds players, AI decisions, recovery and clocks");
    g.paused=false;
    for (int k=0;k<330;k++) g.step(track,{true});
    Race& r=g.drivers[0];
    int next=r.next;
    float distance=r.distance;
    double raw=r.total;
    r.checkProgress(track,r.car.p,track.at(1300).p);
    bool cut=!r.valid && r.distance==distance;
    bool recovery=g.reset(track);
    bool clear=true;
    for (int i=1;i<4;i++) clear &= length(g.drivers[i].car.p-r.car.p)>3;
    out.require(cut && recovery && clear && r.next==next && r.valid && r.distance<distance &&
                r.penalty==3 && r.resetCount==1 && r.total==raw && r.car.speed()==0,
                "Cut denied, safe recovery behind progress, +3 seconds separate from road time");
    g.start(track);
    out.require(g.rank[0]==4 && !r.finished && r.next==0 && !r.started && r.car.speed()==0 &&
                g.elapsed==0 && r.total==0 && r.penalty==0 && g.resets==0 && g.passes==0,
                "Restart clears standings, progress, controls and penalties");
    g.drivers[3].distance=track.length-.12f;
    g.drivers[1].distance=track.length+.04f;
    g.classify();
    bool seam=g.rank[1]==1 && g.rank[3]==2;
    for (int i=0;i<4;i++) {
        g.drivers[i].finished=true;
        g.drivers[i].total=120+i*.001;
    }
    g.drivers[1].penalty=3;
    g.classify();
    out.require(seam && g.rank[0]==1 && g.drivers[1].place==2 && g.rank[1]==4 && g.order[1]==2,
                "Continuous seam rank, sub-tick finish order and explicit penalty reclassification");
    g.start(track);
    for (int j=0;j<360;j++) g.step(track,{});
    r.finished=true;
    for (int k=0;k<3599;k++) g.step(track,{});
    bool waiting=!g.done;
    g.step(track,{});
    out.require(waiting && g.done && g.remaining==0 && g.drivers[2].dnf && !g.drivers[2].finished,
                "Live results expire 30 seconds after the player finishes");
    g.start(track);
    // Test fixture only. Start the test driver facing backwards and verify
    // that actual reverse gear engages before the bounded fallback.
    r.car.q=axisAngle(r.car.up(),pi)*r.car.q;
    bool reversed=false,backedUp=false;
    for (int j=0;j<120*15;j++) {
        float old=r.distance;
        g.step(track,{},true);
        reversed |= r.car.gear<0 && dot(r.car.v,r.car.forward())< -1;
        if (r.resetCount) {
            backedUp=reversed && r.distance<old && r.penalty==3 && !r.started;
            break;
        }
    }
    out.require(backedUp && g.contacts==0 && g.elapsed<10,
                "Spun AI tries reverse, then recovers safely behind progress with a penalty");
}

void replayTests(Checks& out,const Track& track) {
    Competition reference;
    for (int fps:{30,60,144}) {
        Competition race;
        race.start(track,42);
        Clock120 clock;
        int ticks=0;
        bool valid=true;
        int gates[4]{};
        for (int frame=0;frame<220*fps && !race.done;frame++) {
            int steps=clock.advance(1./fps);
            for (int k=0;k<steps && !race.done;k++,ticks++) {
                int next[4];
                for (int i=0;i<4;i++) next[i]=race.drivers[i].next;
                race.step(track,{},true);
                for (int i=0;i<4;i++) {
                    const Race& r=race.drivers[i];
                    if (next[i]!=r.next) ++gates[i];
                    valid &= r.valid && std::isfinite(length2(r.car.p)+length2(r.car.v));
                }
            }
        }
        if (fps==30) reference=race;
        bool identical=race.elapsed==reference.elapsed && race.passes==reference.passes &&
                       race.contacts==reference.contacts && clock.lost==0;
        for (int i=0;i<4;i++) {
            const Race &a=reference.drivers[i], &b=race.drivers[i];
            valid &= b.finished && !b.dnf && b.lap==2 && b.laps[1]>0 &&
                     b.total>b.laps[0]+b.laps[1] && b.record==0 && gates[i]+1==1+2*gateCount;
            identical &= race.rank[i]==reference.rank[i] && a.total==b.total && a.best==b.best &&
                         length2(a.car.p-b.car.p)==0 && length2(a.car.v-b.car.v)==0 &&
                         length2(a.car.w-b.car.w)==0 && length2(a.car.forward()-b.car.forward())==0;
        }
        std::printf("Race at %d FPS: %d ticks, %d passes, %d contacts, %d resets, %d off track\n",
                    fps,ticks,race.passes,race.contacts,race.resets,race.incidents);
        out.require(identical && valid && race.done && race.passes>0 && race.resets==0,
                    "Four cars complete two ordered laps, overtake and replay identically");
    }
}
}

int runRaceTests() {
    Track t;
    Checks out;
    contactTests(out);
    ruleTests(out,t);
    replayTests(out,t);
    std::printf("%d/%d race checks passed\n",out.passed,out.total);
    return out.passed==out.total?0:1;
}

namespace {
struct CleanResult {
    double lap{};
    float widest{};
    int incidents{};
    bool ok{};
};

CleanResult flyingLap(const Track& track, int skill, uint32_t seed) {
    // All three drivers use the very same red car and solo grid. Discard
    // the standing lap. The second lap has a rolling start for every seed.
    Race r;
    r.start(track);
    Driver d;
    d.plan(track,r,skill,seed);
    CleanResult result;
    bool outside=false;
    for (int tick=0;tick<120*235 && !r.finished && r.valid;tick++) {
        const Car& c=r.car;
        Traffic scene[4]{};
        auto q=track.query(c.p);
        scene[0]={q,dot(c.v,q.road.f),dot(c.v,q.road.r),d.goal,c.body().halfLength};
        result.widest=std::max(result.widest,std::abs(q.lateral));
        if (std::abs(q.lateral)>q.road.width && !outside) ++result.incidents;
        outside=std::abs(q.lateral)>q.road.width;
        Input keys=r.countdown>0 ? Input{} : driving(track,d,r,0,scene,r.total);
        r.step(track,keys);
        if (d.recovering) break;
    }
    result.lap=r.laps[1];
    result.ok=r.finished && r.valid && !r.resetCount && !result.incidents;
    return result;
}

enum class Scenario { Race, Slow, Block, Stall };

// All obstacle tests start on the production grid. Drive the player by
// throttle, steering, brake and handbrake. No position edits or scripted
// responses from the opponents. A rolling obstacle or a stopped player
// is encountered again when faster cars return on lap two.
Input obstacle(const Track& track,const Competition& race, Scenario situation) {
    const Car& c=race.drivers[0].car;
    Input keys{};
    keys.analog=true;
    if (situation==Scenario::Stall) {
        keys.hand=true;
        return keys;
    }
    auto q=track.query(c.p);
    float v=c.speed();
    float look=5+v*.54f;
    Vec3 point=track.at(q.road.s+look).p;
    keys.steering=4*c.body().halfBase*dot(point-c.p,c.right())/(look*look);
    float desired=12.f;
    if (situation==Scenario::Block && race.drivers[0].distance>60) desired=0;
    if (desired==0 && v<.4f) keys.hand=true;
    else if (v>desired+.1f) keys.pedal=.85f;
    else if (v<desired) keys.throttle=.6f;
    return keys;
}

bool fieldStudy(const Track& track, uint32_t seed, Scenario test) {
    Competition race;
    race.start(track,seed);
    int arrived=0;
    bool complete=test==Scenario::Race;
    bool valid=true;
    struct Approach { float brake{}, speed{}, wet{}, apex{}; } first[4]{};
    for (int tick=0;tick<120*245 && !race.done;tick++) {
        race.step(track,complete?Input{}:obstacle(track,race,test),complete);
        arrived=0;
        for (int i=0;i<4;i++) {
            const auto& r=race.drivers[i];
            if (r.finished) ++arrived;
            valid &= r.valid && std::isfinite(r.total+r.car.speed());
            if (complete && seed==42 && r.distance>=1050 && !first[i].apex) {
                auto& a=first[i];
                if (r.car.braking && !a.brake) {
                    a.brake=r.distance;
                    a.speed=r.car.speed()*3.6f;
                }
                for (const auto& w:r.car.wheels) a.wet=std::max(a.wet,w.water);
                if (r.distance>=track.hairpin) a.apex=r.car.speed()*3.6f;
            }
        }
        if (!complete && arrived==3) break;
    }
    constexpr const char* names[]={"race","slow","blocked","stalled"};
    std::printf("%-8s %u: %d finishes, %d passes, %d contacts, %d off track, %d resets. ",
                names[int(test)],seed,arrived,race.passes,race.contacts,race.incidents,race.resets);
    for (int i=0;i<4;i++) {
        const Race& r=race.drivers[i];
        if (r.finished) std::printf("%c %.3f ", "PBGY"[i],r.total+r.penalty);
        else std::printf("%c at %.1f m (x %+.2f m, %.1f km/h) ","PBGY"[i],r.distance,
                         track.query(r.car.p).lateral,r.car.speed()*3.6f);
    }
    std::printf("\n");
    if (complete && seed==42) for (int i=0;i<4;i++) {
        const auto& a=first[i];
        std::printf("  %c brakes at %.1f m, %.1f km/h, %.1f m before apex. Peak wet %.2f mm, apex %.1f km/h\n",
                    "PBGY"[i],a.brake,a.speed,track.hairpin-a.brake,a.wet,a.apex);
    }
    return arrived==(complete?4:3) && valid && race.passes>0 && race.resets==0;
}
}

int runAIStudy() {
    Track track;
    constexpr uint32_t seeds[]={42,43,44,45,46};
    bool ok=true;
    double previous=0;
    for (int skill=1;skill<=3;skill++) {
        constexpr const char* names[]={"","Blue","Green","Yellow"};
        int clean=0;
        double laps[5]{};
        for (uint32_t seed:seeds) {
            auto result=flyingLap(track,skill,seed);
            if (result.ok) laps[clean++]=result.lap;
            std::printf("%-6s %u: %.3f s flying lap, peak offset %.2f m, %s\n",names[skill],
                        seed,result.lap,result.widest,result.ok?"clean":"failed");
        }
        std::sort(laps,laps+clean);
        double median=clean?.5*(laps[(clean-1)/2]+laps[clean/2]):0;
        std::printf("%s median %.3f s, %d failures\n",names[skill],median,5-clean);
        ok &= clean==5 && median>previous;
        previous=median;
    }
    for (uint32_t seed:seeds) ok &= fieldStudy(track,seed,Scenario::Race);
    for (auto test:{Scenario::Slow,Scenario::Block,Scenario::Stall})
        ok &= fieldStudy(track,seeds[0],test);
    std::printf("[%s] Matched flying laps, full races and obstacle scenarios\n",ok?"PASS":"FAIL");
    return ok?0:1;
}

}

