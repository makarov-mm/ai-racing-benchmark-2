#include "competition.h"
#include "effects.h"
#include <cstdio>

namespace astra {
namespace {
struct Results {
    int total{}, failed{};
    void expect(bool ok, const char* name) {
        ++total;
        if (!ok) ++failed;
        std::printf("[%s] %s\n",ok ? "PASS" : "FAIL",name);
    }
};

bool healthy(const Car& c) {
    if (!std::isfinite(length2(c.p)+length2(c.v)+length2(c.w)+c.rpm) ||
        !std::isfinite(length2(c.forward())) || std::abs(length2(c.forward())-1)>.001f)
        return false;
    for (auto& w:c.wheels)
        if (!std::isfinite(w.load+w.slip+w.angle+w.travel+w.omega+w.spin+length2(w.p)+w.water+w.wetness) ||
            w.water<0 || w.water>12 || w.wetness<0 || w.wetness>1 ||
            w.load<0 || w.travel>tune::bump || w.travel<-tune::droop) return false;
    return true;
}

void geometry(Results& out,const Track& t) {
    Road a=t.at(-.01f), b=t.at(.01f);
    float seam=length(a.p-b.p);
    std::printf("Loop %.2f m, seam span at +/-1 cm = %.6f m\n",t.length,seam);
    out.expect(std::abs(seam-.02f)<.001f && dot(a.r,b.r)>.999f && dot(a.f,b.f)>.999f &&
               dot(a.u,b.u)>.999f && length(t.rows.front().p-t.rows.back().p)<.001f,
               "Track seam and transported frame");

    bool oriented=true, separated=true, aligned=true;
    float low=1.e6f,high=-1.e6f,straight=0,run=0;
    int count=int(t.rows.size())-1;
    for(int i=0;i<count;i++) {
        const Road& r=t.rows[i];
        const Road& next=t.rows[i+1];
        low=std::min(low,r.p.y);
        high=std::max(high,r.p.y);
        // The long straight straddles the finish line. Start its measurement
        // on the opposite side of the loop, in the mountain section.
        const Road& section=t.rows[(i+count/2)%count];
        run=std::abs(section.curvature)<.0001f ? run+t.spacing : 0;
        straight=std::max(straight,run);
        oriented &= dot(cross(r.r,r.u),r.f)>.999f && dot(r.u,next.u)>.99f &&
                    r.width>=4.5f && r.width<=6;
        for(float x:{-r.wall,r.wall}) {
            Vec3 edge=Track::point(next,x)-Track::point(r,x);
            oriented &= dot(edge,r.f)>t.spacing*.35f;
            Vec3 p=Track::point(r,x*.58f);
            Contact c=t.query(p);
            aligned &= std::abs(p.y-c.p.y)<.015f && dot(c.n,r.u)>.99f;
        }
        for(int j=i+1;j<count;j++) {
            if (std::min(j-i,count-(j-i))*t.spacing<20) continue;
            Vec3 d=t.rows[j].p-r.p;
            separated &= d.x*d.x+d.z*d.z>4*r.wall*r.wall;
        }
    }
    std::printf("Vertical range %.2f m, longest horizontal straight %.1f m\n",high-low,straight);
    out.expect(oriented && separated && aligned,"No edge inversion, branches separated, road/tyre geometry");
    out.expect(t.length>=2000 && t.length<=3000 && high-low>=35 && high-low<=60 && straight>=350,
               "Lap length, elevation and straight");
}

void coachwork(Results& out,int model) {
    Mesh body,glass,wheel,caliper;
    buildRival(model,body,glass,wheel,caliper);
    auto sound=[](const Mesh& m) {
        if (m.v.empty() || m.i.empty() || m.i.size()%3) return false;
        for (auto& v:m.v) {
            if (!std::isfinite(length2(v.p)+length2(v.n)) || std::abs(length2(v.n)-1)>.0005f)
                return false;
        }
        for (uint32_t k:m.i) if (k>=m.v.size()) return false;
        for (size_t j=0;j<m.i.size();j+=3) {
            Vec3 a=m.v[m.i[j]].p,b=m.v[m.i[j+1]].p,c=m.v[m.i[j+2]].p;
            if (length2(cross(b-a,c-a))<1.e-16f) return false;
        }
        return true;
    };
    out.expect(sound(body) && sound(glass) && sound(wheel) && sound(caliper),
               "Finite car vertices, unit normals, valid indices and nondegenerate triangles");
    // Sample against the enclosing tyre cylinder. Include the two end stops
    // and both steering locks. Wheel position is relative to model ground.
    float width=0, radius=0, gap=1;
    for (auto& vertex:wheel.v) {
        Vec3 p=vertex.p;
        width=std::max(width,std::abs(p.x));
        radius=std::max(radius,std::sqrt(p.y*p.y+p.z*p.z));
    }
    for (float side:{-1.f,1.f}) for (float end:{-1.f,1.f}) {
        for (int i=-4;i<=4;++i) {
            if (end<0 && i!=0) continue;
            Quat inverse=axisAngle({0,1,0},-tune::maxSteer*float(i)/4);
            for (float y:{-tune::droop,0.f,tune::bump}) {
                Vec3 hub{bodies[model].halfTrack*side,tune::radius+y,bodies[model].halfBase*end};
                for (auto& v:body.v) {
                    if (length2(v.p-hub)>.25f) continue;
                    Vec3 d=rotate(inverse,v.p-hub);
                    gap=std::min(gap,std::max(std::abs(d.x)-width,std::sqrt(d.y*d.y+d.z*d.z)-radius));
                }
            }
        }
    }
    std::printf("Model %d tyre radius %.4f m, minimum sampled skin-to-cylinder gap %.2f mm\n",
                model,radius,gap*1000);
    out.expect(std::abs(radius-tune::radius)<.0001f && gap>0,
               "Wheel clearance at static height, full droop and bump through steering range");
}

void trails(Results& out) {
    Track t(Surface::Dry);
    Frame f;
    Info info;
    Effects fx;
    f.car.reset(t.at(0));
    auto drive=[&](Input keys,int ticks) {
        for (int i=0;i<ticks;++i) {
            f.car.step(t,keys);
            fx.step(t,f.car);
        }
        f.camera={f.car.p-Vec3{0,-2,15},{0,0,1},{0,1,0},{1,0,0},1};
        fx.render(t,f,info);
    };
    drive({true},470);
    bool clean=info.decals==0 && info.particles==0;
    drive({true,false,false,true,true},105);
    int decals=info.decals,particles=info.particles;
    std::printf("Handbrake effects: %d strips, %d live particles\n",decals,particles);
    bool clipped=true,visible=false;
    for (auto& v:f.fx.v) if (v.mat==Skid) {
        visible=true;
        clipped &= std::abs(v.p.x)<=t.width && std::abs(v.p.y)<.015f;
    }
    out.expect(clean && decals>20 && particles>5 && clipped && visible,
               "Calm tyres, handbrake traces, surface projection and particle emission");
    fx.reset(false);
    fx.render(t,f,info);
    bool preserved=info.decals==decals && info.particles==0;
    fx.reset(true);
    fx.render(t,f,info);
    out.expect(preserved && info.decals==0 && info.particles==0,
               "Recovery preserves traces, full restart clears effects");
}

void dynamics(Results& out) {
    Track t(Surface::Dry);
    Car c;
    c.reset(t.at(0));
    Vec3 origin=c.p;
    c.p.y+=.04f;
    for (int i=0;i<2400;i++) c.step(t,{});
    std::printf("Settling after 20 s: position error %.6f m, speed %.6f m/s\n",length(c.p-origin),c.speed());
    out.expect(healthy(c) && length(c.p-origin)<.002f && c.speed()<.0001f,"Static equilibrium");
    c.reset(t.at(0));
    c.p.y+=1;
    c.step(t,{true});
    bool air=true;
    for (auto& w:c.wheels) air &= !w.contact && w.load==0;
    out.expect(air && c.v.z==0,"Airborne car has no drive force");

    c.reset(t.at(0));
    Car brakes;
    double launch=0;
    float top=0,previous=0;
    const float target=100/3.6f;
    for (int i=0;i<8400;i++) {
        float speed=c.speed();
        c.step(t,{true});
        if (launch==0 && c.speed()>=target) {
            float t100=(target-speed)/(c.speed()-speed);
            launch=(i+double(t100))*tickSeconds;
            brakes=c;
            brakes.v.z=target;
        }
        if (i==7200) previous=c.speed();
        top=std::max(top,c.speed());
    }
    float before=brakes.p.z;
    int ticks=0;
    while (brakes.speed()>.025f && ticks<1200) {
        brakes.step(t,{false,true});
        ticks++;
    }
    float stopping=brakes.p.z-before;
    std::printf("Dry flat: 0-100 %.3f s, 100-0 %.2f m, top %.2f km/h, gear %d\n",
                launch,stopping,top*3.6,c.gear);
    out.expect(launch>=5 && launch<=7,"Launch");
    out.expect(ticks<1200 && stopping>=35 && stopping<=45,"Braking distance (stop threshold 0.025 m/s)");
    out.expect(c.gear==6 && top*3.6>=220 && top*3.6<=260 && std::abs(previous-c.speed())<.2f,
               "Terminal speed and gearbox");
    float kmh[4]{};
    for(int i=0;i<4;i++) {
        Track surface{Surface(i)};
        c.reset(surface.at(0));
        for(int j=0;j<600;j++) c.step(surface,{true});
        kmh[i]=c.speed()*3.6f;
    }
    std::printf("Speed at 5 s: dry %.2f, wet %.2f, gravel %.2f, grass %.2f km/h\n",
                kmh[0],kmh[1],kmh[2],kmh[3]);
    out.expect(kmh[0]>kmh[1] && kmh[1]>kmh[2] && kmh[2]>kmh[3],"Surface grip");
    c.reset(t.at(0));
    for(int i=0;i<24;i++) c.step(t,{false,true});
    bool held=c.gear==1 && c.speed()<.01f;
    for(int i=0;i<100;i++) c.step(t,{false,true});
    float reverse=c.v.z;
    c.step(t,{true});
    out.expect(held && reverse<-1 && c.gear<0 && c.braking && c.v.z<0,"Reverse delay, W brakes before D");
    c.reset(t.at(0));
    for(int i=0;i<530;i++) c.step(t,{true});
    for(int i=0;i<30;i++) c.step(t,{true,false,false,true,true});
    bool locked=std::abs(c.wheels[2].omega)+std::abs(c.wheels[3].omega)<.1f &&
                c.wheels[0].omega>20 && c.wheels[1].omega>20 && c.wheels[3].slip<-.8f;
    float maxSlip=0;
    for(int i=0;i<110;i++) {
        c.step(t,{true,false,i<25});
        maxSlip=std::max(maxSlip,std::abs(dot(c.v,c.right())));
    }
    std::printf("Handbrake: peak side speed %.3f m/s, recovered %.3f m/s\n",maxSlip,dot(c.v,c.right()));
    out.expect(locked && maxSlip>1 && std::abs(dot(c.v,c.right()))<.25f && std::abs(c.w.y)<.2f,
               "Independent rear lock, simultaneous gas/steer, countersteer recovery");
}

void collisions(Results& out) {
    Track t(Surface::Dry);
    for(float angle : {.5f*pi,.2f}) {
        Car c;
        c.reset(t.at(0));
        c.q=axisAngle({0,1,0},angle);
        c.v=c.forward()*68;
        for(auto& wheel:c.wheels) wheel.omega=68/tune::radius;
        float edge=0,peak=0,hit=0;
        bool finite=true;
        for(int i=0;i<200;i++) {
            c.step(t,{});
            float extent=std::abs(c.p.x)+c.body().halfWidth*std::abs(c.right().x)+
                         c.body().halfLength*std::abs(c.forward().x);
            edge=std::max(edge,extent);
            peak=std::max(peak,c.speed());
            hit=std::max(hit,c.impact);
            finite &= healthy(c);
        }
        std::printf("Impact %.1f deg at 244.8 km/h: max extent %.5f m, exit %.2f km/h\n",
                    angle*180/pi,edge,c.speed()*3.6);
        out.expect(finite && peak<68.05f && edge<=Track::wall+.001f && hit>10 &&
                   (angle>1 ? c.speed()<6 : c.v.z>45 && c.v.z<67),
                   "No tunneling or speed gain, angle-dependent impulse");
    }
}

void waterField(Results& out,const Track& t) {
    bool bounded=true,bypass=true;
    float from=-1,peak=0,deepest=0;
    int zones=0;
    // Sample at 25 cm longitudinal, 12.5 cm lateral spacing. Count separated
    // zones and check for a full car-width of dry road beside deep pools.
    for (float s=0;s<t.length;s+=.25f) {
        Road r=t.at(s);
        float maxDepth=0,dry=0,longest=0;
        for (int j=-48;j<=48;++j) {
            float x=j*.125f,mm=Track::waterDepth(r,x);
            bounded &= std::isfinite(mm) && mm>=0 && mm<=12;
            if (mm>0) bounded &= std::abs(x)<t.width && std::abs(r.f.y)<.08f && Track::wetSection(r.s);
            maxDepth=std::max(maxDepth,mm);
            dry=(std::abs(x)<t.width && mm==0)?dry+.125f:0;
            longest=std::max(longest,dry);
        }
        if (maxDepth>=7) bypass &= longest>=2.7f;
        if (maxDepth>=.15f) {
            if (from<0) from=s;
            peak=std::max(peak,maxDepth);
        } else if (from>=0) {
            std::printf("Water %7.2f - %7.2f m, peak %5.2f mm\n",from,s-.25f,peak);
            deepest=std::max(deepest,peak);
            zones++;
            from=-1;
            peak=0;
        }
    }
    out.expect(zones>=6 && bounded && bypass && deepest>10,
               "Wet zones on asphalt, dry stretches, dry bypass beside deep pools");
    bool progressive=true;
    for (float speed:{0.f,12.f,20.f,35.f,56.f}) {
        tune::Tyre last=tune::grip(0,speed);
        for (int j=1;j<=120;j++) {
            tune::Tyre next=tune::grip(j*.1f,speed);
            progressive &= next.longitudinal<=last.longitudinal && next.lateral<=last.lateral &&
                next.lateral>.35f && next.longitudinal>.4f && next.rolling<.04f;
            last=next;
        }
    }
    out.expect(progressive && tune::grip(10,38).lateral<tune::grip(10,18).lateral &&
               tune::grip(10,38).longitudinal<tune::grip(10,18).longitudinal,
               "Progressive depth and speed effects, bounded hydroplaning");
}

Car rollingCar(const Track& t,float speed,float s=0,float offset=0,int model=0) {
    Car c;
    c.model=model;
    Road road=t.at(s);
    c.reset(road);
    if (t.rows.empty()) c.p+=road.r*offset;
    else c.p=Track::point(road,offset)+road.u*tune::ride;
    c.v=road.f*speed;
    c.gear=speed>35?5:speed>15?3:1;
    for (Wheel& w:c.wheels) w.omega=speed/tune::radius;
    return c;
}

void wetBraking(Results& out,const Track& t) {
    constexpr float speed=80/3.6f;
    bool finite=true;
    auto distance=[&](float mm) {
        Track flat(mm>0?Surface::Wet:Surface::Dry,mm);
        Car c=rollingCar(flat,speed);
        for (int j=0;j<1200 && c.speed()>.025f;++j) {
            c.step(flat,{false,true});
            finite &= healthy(c);
        }
        finite &= c.speed()<=.025f;
        return c.p.z;
    };
    float dry=distance(0),damp=distance(.45f),pooled=distance(10);
    std::printf("80 km/h stop (flat): dry %.2f m, damp 0.45 mm %.2f m, pooled 10 mm %.2f m\n",
                dry,damp,pooled);
    out.expect(finite && dry>20 && dry<30 && damp>dry+1 && pooled>damp+2 && pooled<50,
               "Dry, damp and pooled braking from identical initial wheel and body speeds");

    // The left front reaches the second return-straight pool first. As both
    // left tyres enter deeper water, the dry right tyres brake harder.
    Car c=rollingCar(t,speed,2680,-.25f);
    c.step(t,{false,true});
    bool single=c.wheels[0].water>.3f;
    for (int j=1;j<4;++j) single &= c.wheels[j].water==0;
    bool shared=true;
    for (int i=0;i<42;++i) {
        for (const auto& w:c.wheels) {
            Contact q=t.query(w.p);
            shared &= std::abs(w.water-Track::waterDepth(q.road,q.lateral))<.001f;
        }
        c.step(t,{false,true});
        finite &= healthy(c);
    }
    std::printf("Split stop, FL/FR/RL/RR %.2f %.2f %.2f %.2f mm, yaw rate %+.4f rad/s\n",
                c.wheels[0].water,c.wheels[1].water,c.wheels[2].water,c.wheels[3].water,c.w.y);
    out.expect(single && shared && finite,"One wheel enters first and contact depths match road samples");
    out.expect(c.wheels[0].water>5 && c.wheels[2].water>5 && c.wheels[1].water==0 &&
               c.wheels[3].water==0 && c.w.y>.02f && c.w.y<.3f,
               "Split-grip braking produces bounded yaw toward dry side");
}

void wetEffects(Results& out) {
    Track pooled(Surface::Wet,10),dry(Surface::Dry);
    Frame frame;
    Car& c=frame.car;
    Info info;
    Effects fx;
    auto drive=[&](const Track& t,Input input,int ticks) {
        for (int i=0;i<ticks;++i) {
            c.step(t,input);
            fx.step(t,c);
        }
        frame.camera={c.p+Vec3{0,2,-20},{0,0,1},{0,1,0},{1,0,0},1};
        fx.render(t,frame,info);
    };
    c=rollingCar(pooled,0);
    drive(pooled,{},120);
    bool held=c.wheels[0].water==10 && !info.particles && !info.decals;
    c=rollingCar(pooled,22);
    c.p.y+=4;
    drive(pooled,{},48);
    out.expect(held && !c.wheels[0].contact && c.wheels[0].water==0 && !info.particles && !info.decals,
               "No water emitted when stationary or airborne");
    c=rollingCar(pooled,0);
    drive(pooled,{false,true},240);
    float wake=0;
    int count=0;
    for (const auto& v:frame.fx.v) if (v.mat==Smoke && v.n.y<0) {
        wake+=v.p.z-c.p.z;
        ++count;
    }
    out.expect(c.gear<0 && c.v.z<0 && count>0 && wake>0,"Reverse spray trails actual direction of motion");

    fx.reset(true);
    c=rollingCar(pooled,23);
    drive(pooled,{false,false,false,false,true},36);
    bool smoke=false;
    for (const auto& v:frame.fx.v) smoke |= v.mat==Smoke && v.n.y>=0;
    out.expect(c.wheels[2].slip<-.8f && info.particles>0 && !smoke,"Wet rear lock displaces water without smoke");

    c=rollingCar(pooled,23);
    drive(pooled,{},60);
    float wet=c.wheels[0].wetness;
    fx.reset(true); // isolate fresh prints and emissions on the dry surface
    drive(dry,{},24);
    float film=c.wheels[0].wetness;
    bool prints=info.particles==0 && info.decals>0 && c.wheels[0].water==0;
    drive(dry,{},720);
    float end=c.wheels[0].wetness;
    out.expect(prints && !info.decals && wet>.9f && film>0 && film<wet && end==0 &&
               tune::grip(0,c.speed(),end).lateral==tune::tyres[0].lateral,
               "Wet tread makes short fading prints, stops spraying and regains dry grip");
}

void fourSprays(Results& out) {
    Track flat(Surface::Wet,12);
    Frame frame;
    frame.count=4;
    Effects fx[4];
    for (int i=0;i<4;i++) frame.at(i)=rollingCar(flat,45,(i/2)*9.f,i%2?2.f:-2.f,i);
    bool finite=true,all=true,wake=false;
    int peak=0;
    Info info;
    auto drawAll=[&] {
        frame.camera={frame.car.p+Vec3{0,2,-24},{0,0,1},{0,1,0},{1,0,0},1};
        frame.fx.i.clear();
        frame.fx.v.clear();
        info.particles=info.decals=0;
        for (int i=0;i<4;i++) {
            int before=info.particles;
            fx[i].render(flat,frame,info,frame.at(i));
            all &= info.particles>before && info.particles<=before+1024;
        }
        for (const auto& v:frame.fx.v) {
            finite &= std::isfinite(length2(v.p)+length2(v.n));
            wake |= v.mat==Skid && v.color.y==1;
        }
        for (uint32_t k:frame.fx.i) finite &= k<frame.fx.v.size();
        peak=std::max(peak,info.particles);
    };
    for (int j=1;j<=360;j++) {
        for (int i=0;i<4;i++) {
            auto& car=frame.at(i);
            car.step(flat,{});
            fx[i].step(flat,car);
            finite &= healthy(car);
        }
        if (j%12==0) drawAll();
    }
    std::printf("Four-car spray peak sampled at 10 Hz: %d / 4096 particles\n",peak);
    out.expect(finite && all && wake,"Four cars emit wakes and spray within per-driver limits");
    for (auto& e:fx) e.reset(true);
    drawAll();
    out.expect(!info.particles && !info.decals,"Restart clears spray and temporary water trails on all cars");
}

void timing(Results& out,const Track& t) {
    auto scenario=[&](int hz) {
        Race r;
        r.start(t);
        Clock120 clock;
        int tick=0;
        bool finite=true;
        for(int frame=0;frame<16*hz;frame++) {
            int n=clock.advance(1.0/hz);
            Car old=r.car;
            for(int i=0;i<n;i++,tick++) {
                old=r.car;
                Input control{tick<1500,tick>=1500,tick>=965 && tick<994,
                              tick>=910 && tick<965,tick>=935 && tick<965};
                r.step(t,control);
                finite &= healthy(r.car);
            }
            finite &= healthy(interpolate(old,r.car,clock.alpha()));
        }
        std::printf("%d FPS: ticks %d pos (%+.5f,%+.5f,%+.5f), speed %.6f\n",
                    hz,tick,r.car.p.x,r.car.p.y,r.car.p.z,r.car.speed());
        out.expect(finite && tick==1920 && clock.lost==0,"Finite state and exact tick count");
        return r;
    };
    Race a=scenario(30), b=scenario(60), c=scenario(144);
    auto equal=[&](const Race& r) {
        return length2(a.car.p-r.car.p)==0 && length2(a.car.v-r.car.v)==0 &&
            length2(a.car.w-r.car.w)==0 && length2(a.car.forward()-r.car.forward())==0 &&
            a.total==r.total && a.next==r.next && a.car.rpm==r.car.rpm;
    };
    out.expect(equal(b) && equal(c),"Identical 30 / 60 / 144 FPS outcomes");
    Clock120 delay;
    out.expect(delay.advance(.5)==12 && delay.lost==48,"Hitch clamp reports dropped ticks");
}

void gates(Results& out,const Track& t) {
    Road g=t.at(t.length/gateCount);
    Vec3 a=g.p+g.u*.5f-g.f*.4f, b=a+g.f*.8f;
    float f=0;
    out.expect(Race::crossing(g,a,b,f)==1 && std::abs(f-.5f)<.001f && Race::crossing(g,b,a,f)==-1 &&
               Race::crossing(g,a+g.u*4,b+g.u*4,f)==0 && Race::crossing(g,a+g.r*9,b+g.r*9,f)==0,
               "Gate forward, reverse, height, width");
    Race r;
    r.start(t);
    Vec3 p=r.car.p;
    for(int i=0;i<360;i++) r.step(t,{true});
    out.expect(r.countdown==0 && r.time==0 && length2(r.car.p-p)==0,"Countdown holds the car for 3 seconds");
    r.checkProgress(t,p,t.at(t.length*.65f).p);
    out.expect(!r.valid && r.next==1 && r.best==0 && r.record==0,"Shortcut rejected");
    r.reset(t);
    out.expect(r.valid && r.total==3 && r.time==3 && r.penalty==3 && r.car.speed()==0 && r.next==1,
               "Safe recovery, cleared velocity, three seconds on current lap");
    // Cross the start line repeatedly in both directions. Gate 1 remains due.
    for(int k=0;k<2;k++) {
        for(int i=1;i<=80;i++) {
            float offset=-4.5f+.25f*(i<=40 ? i : 80-i);
            Road road=t.at(offset);
            Vec3 q=road.p+road.u*.47f;
            r.checkProgress(t,p,q);
            p=q;
        }
    }
    out.expect(r.valid && r.lap==1 && r.next==1 && r.best==0,"Finish-line reversal cannot earn a lap");
    // Take small steps but miss the gate vertically.
    for(int i=1;i<=300;i++) {
        float s=-4.5f+.25f*i;
        Road road=t.at(s);
        float y=.47f+2.55f*clamp((s-50)*.2f,0,1);
        Vec3 q=road.p+road.u*y;
        r.checkProgress(t,p,q);
        p=q;
    }
    out.expect(!r.valid && r.next==1 && r.best==0,"Skipped gate invalidates progress");
}

void twoLaps(Results& out,const Track& t) {
    // Closed-loop driver for the test only. Its only output is the set of
    // pressed keys. No position, rotation or drivetrain values are injected.
    Race r;
    r.start(t);
    bool finite=true;
    float maxDeviation=0;
    int passed=0;
    for(int tick=0;tick<65000 && !r.finished && r.valid;tick++) {
        const Car& c=r.car;
        Contact ground=t.query(c.p);
        maxDeviation=std::max(maxDeviation,std::abs(ground.lateral));
        float look=5+c.speed()*.52f;
        Vec3 aim=t.at(ground.road.s+look).p;
        float error=dot(c.right(),aim-c.p);
        float delta=4*tune::halfBase*error/(look*look)-c.steer;
        int old=r.next;
        r.step(t,{c.speed()<12,c.speed()>13,delta<-.002f,delta>.002f});
        if (r.next!=old || r.finished) ++passed;
        finite &= healthy(c);
    }
    std::printf("Laps %.3f + %.3f = %.3f s, gates %d, peak lateral offset %.2f m\n",
                r.laps[0],r.laps[1],r.total,passed,maxDeviation);
    out.expect(r.finished && r.valid && finite && passed==2*gateCount && maxDeviation<t.width &&
               r.laps[0]>0 && r.laps[1]>0 && std::abs(r.total-r.laps[0]-r.laps[1])<.00001 &&
               r.best==std::min(r.laps[0],r.laps[1]) && r.record==r.best,
               "Two complete laps with wheel forces, ordered gates and best time");
    double record=r.record;
    r.start(t);
    out.expect(r.record==record && r.total==0 && r.penalty==0 && r.lap==1 && r.next==1 &&
               r.best==0 && r.car.speed()==0 && !r.finished,"Restart preserves only the lap record");
}
}

int runTests() {
    Results out;
    Track loop;
    geometry(out,loop);
    for (int model=0;model<4;++model) coachwork(out,model);
    dynamics(out);
    trails(out);
    collisions(out);
    waterField(out,loop);
    wetBraking(out,loop);
    wetEffects(out);
    fourSprays(out);
    timing(out,loop);
    gates(out,loop);
    twoLaps(out,loop);
    std::printf("%d/%d checks passed\n",out.total-out.failed,out.total);
    int raceFailures=runRaceTests();
    return out.failed || raceFailures ? 1 : 0;
}
}
