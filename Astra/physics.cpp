#include "physics.h"

namespace astra {
// Interpolate the original dry and wet curves. At higher speeds a deep film
// carries part of the load, with lateral authority fading slightly faster.
// On exit the tread retains a small fraction of the wet friction loss.
tune::Tyre tune::grip(float mm, float speed, float wetness) {
    const auto& dry=tyres[int(Surface::Dry)];
    if (mm<=0 && wetness<=0) return dry;
    const auto& wet=tyres[int(Surface::Wet)];
    auto smooth=[](float v) { v=clamp(v,0,1); return v*v*(3-2*v); };
    float film=mm/(mm+.60f);
    float fast=smooth((std::abs(speed)-10)/30);
    float blend=film*(.92f+.18f*fast)+(1-film)*.24f*wetness;
    float lift=smooth((mm-1.6f)/8.4f)*fast;
    return {
        lerp(dry.longitudinal,wet.longitudinal,blend)*(1-.31f*lift),
        lerp(dry.lateral,wet.lateral,blend)*(1-.38f*lift),
        lerp(dry.rolling,wet.rolling,blend)+.010f*lift,
        lerp(dry.peakRatio,wet.peakRatio,blend),
        lerp(dry.peakAngle,wet.peakAngle,blend)
    };
}

namespace {
using namespace tune;
constexpr float dt = float(tickSeconds);
constexpr float restingLoad = mass * gravity / 4;

float approach(float x, float goal, float rate) {
    return x + clamp(goal - x, -rate * dt, rate * dt);
}
Vec3 arm(const Body& body,int i) {
    return {i & 1 ? body.halfTrack : -body.halfTrack, -ride, i<2 ? body.halfBase : -body.halfBase};
}

// Inertia is diagonal in body space only. Both torque and angular velocity
// are kept in world space, including during simultaneous pitch and roll.
Vec3 inverseInertia(Quat q, Vec3 l) {
    Vec3 a = rotate(conjugate(q), l);
    return rotate(q, {a.x/pitchInertia,a.y/yawInertia,a.z/rollInertia});
}
Vec3 angularMomentum(Quat q, Vec3 w) {
    Vec3 a = rotate(conjugate(q), w);
    return rotate(q, {a.x*pitchInertia,a.y*yawInertia,a.z*rollInertia});
}

// Wheel moves on its suspension axis. Intersect the actual ground plane
// first at static ride height and again at the displaced contact patch.
void suspension(const Track& track, const Car& car, int i, Wheel& wheel) {
    Vec3 up = car.up();
    Vec3 center = car.p + rotate(car.q, arm(car.body(),i)) + up*radius;
    Contact c = track.query(center - up*radius);
    auto travel = [&] {
        return (radius-dot(center-c.p,c.n)) / std::max(.35f, dot(up,c.n));
    };
    c = track.query(center + up*clamp(travel(),-droop,bump) - c.n*radius);
    float d = travel();
    wheel.p = c.p;
    wheel.n = c.n;
    wheel.surface = c.surface;
    wheel.contact = d >= -droop && dot(up,c.n)>.25f;
    wheel.travel = clamp(d,-droop,bump);
    Vec3 velocity = car.v + cross(car.w,c.p-car.p);
    wheel.travelRate = wheel.contact ? -dot(velocity,c.n)/std::max(.35f,dot(up,c.n)) : 0;
    float bumpStop = 150000.f * std::max(0.f,d-bump);
    wheel.load = wheel.contact ? clamp(restingLoad + spring*wheel.travel +
                 damper*wheel.travelRate + bumpStop, 0, restingLoad*6) : 0;
    wheel.water = wheel.load>0 ? c.water : 0;
}

// Signed output torque at differential. The clutch slips during launch.
// Changing direction takes place only after braking to walking speed.
float transmission(Car& car, Input input) {
    float forwardSpeed = dot(car.v,car.forward());
    bool reverse = car.gear < 0;
    if (input.brake && !input.gas && !reverse && std::abs(forwardSpeed)<.35f) {
        car.reverseHold += dt;
        if (car.reverseHold >= .32f) {
            car.gear = -1;
            reverse = true;
            car.shiftTime = 0;
        }
    } else car.reverseHold = 0;
    if (input.gas && !input.brake && reverse && forwardSpeed>-.35f) {
        car.gear = 1;
        reverse = false;
        car.shiftTime = 0;
    }
    car.braking = (input.brake && !reverse) || (input.gas && reverse)
               || (input.gas && forwardSpeed<-.35f) || (input.brake && forwardSpeed>.35f);
    bool power = !car.braking && (reverse ? input.brake : input.gas);
    float request = input.analog ? clamp(reverse ? input.pedal : input.throttle,0,1) : 1.f;
    car.throttle = approach(car.throttle, power ? request : 0.f, power ? 8.f : 22.f);
    float ratio = ratios[reverse ? 0 : car.gear]*drive;
    float rear = .5f*(car.wheels[2].omega+car.wheels[3].omega);
    float coupled = rear * ratio * (30/pi);
    float launch = idle + (input.hand ? 4800.f : 1500.f)*car.throttle;
    car.rpm = lerp(car.rpm,clamp(std::max(coupled,launch),idle,limit),.16f);
    car.shiftTime = std::max(0.f,car.shiftTime-dt);
    if (!reverse && !input.hand && car.shiftTime<=0) {
        float roadRpm = forwardSpeed*ratio*(30/pi)/radius;
        if (car.gear<6 && roadRpm>6770.f) {
            ++car.gear;
            car.shiftTime = .22f;
        } else if (car.gear>1 && roadRpm<3490.f) {
            --car.gear;
            car.shiftTime = .18f;
        }
    }
    int k = int(car.rpm*.001f);
    float engine = lerp(torque[k],torque[k+1], car.rpm*.001f-k);
    float limiter = clamp((limit-coupled)/320.f,0,1);
    float clutch = clamp(1-car.shiftTime*7,0,1);
    if (car.braking || input.hand) return 0;
    float coast = 22.f*(1-car.throttle)*clamp((coupled-idle)/1100,0,1);
    return (car.throttle*engine*limiter-coast)*clutch*efficiency*ratio;
}

// Normalized combined slip: a smooth peak followed by a falling shoulder.
// Scaling the two components by their respective mu gives a friction ellipse.
float response(float x, float y) {
    float s = std::sqrt(x*x+y*y);
    return s<.00001f ? 3.025f : std::sin(1.375f*std::atan(2.2f*s))/s;
}
Vec3 patch(Wheel& wheel, Vec3 velocity, Vec3 heading,
           float axleTorque, bool front, float pressure, bool hand) {
    Vec3 side = normalize(cross(wheel.n,heading),{1,0,0});
    Vec3 rolling = cross(side,wheel.n);
    float along = dot(velocity,rolling);
    float across = dot(velocity,side);
    float speedRef = std::sqrt(along*along+3.8f*3.8f);
    wheel.speed = std::sqrt(along*along+across*across);
    // Uptake and shedding depend on distance rolled, with evaporation even
    // when stopped. Airborne wheels cannot pick up water or print a trail.
    float rollingSpeed=wheel.load>0 ? wheel.speed : 0;
    float pickup=wheel.water/(wheel.water+.35f);
    wheel.wetness=approach(wheel.wetness,pickup,pickup>wheel.wetness ?
        1.7f+.64f*rollingSpeed : .065f+.052f*rollingSpeed);
    Tyre rubber = (wheel.surface==Surface::Dry || wheel.surface==Surface::Wet) ?
        grip(wheel.water,wheel.speed,wheel.wetness) : tyres[int(wheel.surface)];
    wheel.angle = wheel.contact ? std::atan2(across,speedRef) : 0;
    float xLimit = rubber.longitudinal*wheel.load;
    float yLimit = rubber.lateral*wheel.load*(front ? 1.f : rearGrip);
    float y = -wheel.angle / (rubber.peakAngle*(front ? 1.06f : .91f));

    // Slip control and brake proportioning. The parking brake bypasses ABS.
    float brake = rubber.rolling*wheel.load*radius;
    if (pressure>0) {
        float demand = pressure*.5f*brakes*(front ? balance : 1-balance);
        float capacity = xLimit*radius*clamp(.935f-.27f*std::abs(y),.4f,.935f);
        brake += wheel.contact && std::abs(along)>1 ? std::min(demand,capacity) : demand;
    }
    if (!front && hand) brake += 3900;
    if (!front && wheel.load>0) {
        float cap = xLimit*radius*clamp(.985f-tractionCut*std::abs(y),.17f,.985f);
        axleTorque = clamp(axleTorque,-cap,cap);
    }

    // Solve the wheel torque balance implicitly. Explicit integration of
    // the stiff longitudinal slip curve alternates sign near zero speed.
    float freeOmega = wheel.omega + axleTorque*dt/wheelInertia;
    float brakingStep = brake*dt/wheelInertia;
    auto roll = [&](float force) {
        float value = freeOmega-force*radius*dt/wheelInertia;
        return value-clamp(value,-brakingStep,brakingStep);
    };
    auto ratio = [&](float omega) { return (radius*omega-along)/speedRef; };
    float lo = roll(xLimit), hi = roll(-xLimit);
    if (along==0 && roll(0)==0) lo=hi=0;
    for (int j=0; j<18 && hi-lo>1.e-5f; ++j) {
        float trial = .5f*(lo+hi);
        float x = ratio(trial)/rubber.peakRatio;
        if (roll(xLimit*x*response(x,y))>trial) lo=trial;
        else hi=trial;
    }
    wheel.omega = .5f*(lo+hi);
    wheel.spin = std::remainder(wheel.spin+wheel.omega*dt,2*pi);
    wheel.slip = wheel.contact ? ratio(wheel.omega) : 0;
    float x = wheel.slip/rubber.peakRatio;
    float scale = response(x,y);
    // Bounded displacement drag at the actual contact gives a steering tug
    // even while coasting with the wheels on one side in standing water.
    float plough=wheel.load*.028f*clamp(wheel.water*.12f,0,1)*clamp(along/32,-1,1);
    return rolling*(xLimit*x*scale-plough) + side*(yLimit*y*scale);
}
}

// A rail is a continuous one-sided boundary. Even if a corner completely
// traverses the metal sheet in one tick it is still outside its half-space.
// The broad phase uses the body's bounding radius, the narrow phase keeps
// all offending corners so that head-on impacts cannot pivot about one wheel.
void resolveRails(Car& car, const Track& track) {
    Contact center = track.query(car.p);
    if (std::abs(center.lateral)<center.road.wall-2.85f) return;
    struct Hit { Vec3 r, n; float depth, target, normalImpulse{}, tangentImpulse{}; };
    Hit hits[6];
    int count=0;
    const Body& body=car.body();
    for (float z : {-body.halfLength,0.f,body.halfLength}) {
        for (float x : {-body.halfWidth,body.halfWidth}) {
            Vec3 r = rotate(car.q,{x,0,z});
            Contact edge = track.query(car.p+r);
            float depth = std::abs(edge.lateral) - edge.road.wall;
            if (depth<=0) continue;
            Vec3 n = edge.lateral>0 ? -edge.road.r : edge.road.r;
            float approachSpeed = -dot(car.v+cross(car.w,r),n);
            hits[count++]={r,n,depth,.065f*std::max(approachSpeed-1,0.f)};
            if (approachSpeed>car.impact) {
                car.hit = car.p+r;
                car.impact = approachSpeed;
            }
        }
    }
    Vec3 correction{};
    for (int i=0;i<count;i++) {
        const auto& h=hits[i];
        correction += h.n*std::max(0.f,h.depth-dot(correction,h.n)+.0001f);
    }
    car.p += correction; // split positional projection, never changes energy
    for (int pass=0;pass<12;pass++) {
        for (int i=0;i<count;i++) {
            auto& [r,n,depth,target,jn,jt] = hits[i];
            auto impulse = [&](Vec3 dir, float bias, float& total, float low, float high) {
                Vec3 angular = inverseInertia(car.q,cross(r,dir));
                float inverseMass = 1/mass + dot(dir,cross(angular,r));
                float normalSpeed = dot(car.v+cross(car.w,r),dir);
                float j = clamp(total+(bias-normalSpeed)/inverseMass,low,high)-total;
                total += j;
                car.v += dir*(j/mass);
                car.w += angular*j;
            };
            impulse(n,target,jn,0.f,1.e7f);
            float friction = .21f*jn;
            Vec3 tangent = normalize(cross(n,center.road.u));
            impulse(tangent,0,jt,-friction,friction);
        }
    }
}

int Clock120::advance(double seconds) {
    remainder += std::max(0.0,seconds);
    int ticks = int((remainder+1.e-10)/tickSeconds);
    remainder = std::max(0.0,remainder-ticks*tickSeconds);
    lost += std::max(0,ticks-12);
    return std::min(12,ticks);
}

void Car::reset(const Road& road) {
    int keepModel=model;
    *this = Car{};
    model=keepModel;
    p = road.p + road.u*tune::ride;
    q = basis(road.r,road.u,road.f);
    for(int i=0;i<4;i++) {
        Wheel& wheel=wheels[i];
        wheel.p = p+rotate(q,arm(body(),i));
        wheel.n = road.u;
        wheel.contact = true;
        wheel.load = restingLoad;
    }
}

void Car::step(const Track& track, Input input) {
    if (input.analog) {
        input.gas=input.throttle>0;
        input.brake=input.pedal>0;
    }
    float speedAlong = dot(v,forward());
    float lock = maxSteer / (1 + .0086f*speedAlong*speedAlong);
    float key = input.analog ? float((input.steering>0)-(input.steering<0)) :
        float(int(input.right)-int(input.left));
    // At speed the small steering range is relative to the direction of
    // motion when countersteering. Otherwise a slide can outrun full lock.
    float drift = std::atan2(dot(v,right()),std::max(4.f,speedAlong));
    if (speedAlong>4 && !input.hand)
        lock += clamp(drift*key*.9f-dot(w,up())*key*.102f,0,maxSteer-lock);
    float demand = input.analog ? clamp(input.steering,-lock,lock) : lock*key;
    float rate = demand*steer>0 ? 4.1f*lock : 6.7f*std::max(lock,std::abs(steer));
    steer = approach(steer,demand,rate+.05f);
    float axleTorque = transmission(*this,input);
    float pressure = braking ? (input.analog ? clamp(std::max(input.pedal,input.throttle),0,1) : 1.f) : 0;
    float wheelbase=2*body().halfBase;
    Vec3 force = Vec3{0,-mass*gravity,0} - v*(drag*length(v));
    Vec3 moment{};
    for (int i=0;i<4;i++) {
        Wheel& wheel=wheels[i];
        suspension(track,*this,i,wheel);
        float x = arm(body(),i).x;
        wheel.steer = i<2 ? clamp(std::atan2(wheelbase*std::tan(steer),
            wheelbase-x*std::tan(steer)),-maxSteer,maxSteer) : 0;
        Vec3 heading = forward()*std::cos(wheel.steer)+right()*std::sin(wheel.steer);
        Vec3 r = wheel.p-p;
        Vec3 tyre = patch(wheel,v+cross(w,r),heading,i<2 ? 0 : axleTorque*.5f,
                          i<2,pressure,input.hand);
        Vec3 load = wheel.n*wheel.load + tyre;
        force += load;
        moment += cross(r,load);
    }
    v += force*(dt/mass);
    p += v*dt;
    w += inverseInertia(q,moment-cross(w,angularMomentum(q,w)))*dt;
    q = normalize(q + (Quat{w.x,w.y,w.z,0}*q)*(.5f*dt));
    impact=0;
    resolveRails(*this,track);
}

Car interpolate(const Car& a, const Car& b, float t) {
    Car c=b;
    c.p=lerp(a.p,b.p,t);
    c.v=lerp(a.v,b.v,t);
    c.w=lerp(a.w,b.w,t);
    c.q=nlerp(a.q,b.q,t);
    c.steer=lerp(a.steer,b.steer,t);
    for(int i=0;i<4;i++) {
        const Wheel &u=a.wheels[i], &v=b.wheels[i];
        Wheel& out=c.wheels[i];
        out.p=lerp(u.p,v.p,t);
        out.travel=lerp(u.travel,v.travel,t);
        out.spin=u.spin+std::remainder(v.spin-u.spin,2*pi)*t;
        out.steer=lerp(u.steer,v.steer,t);
        out.wetness=lerp(u.wetness,v.wetness,t);
    }
    return c;
}
}
