#include "race.h"

namespace astra {

namespace {
// A difference in signed arc length, including wrapping across the start line.
float delta(float now, float old, float length) {
    float ds=now-old;
    if (ds>.5f*length) ds-=length;
    if (ds<-.5f*length) ds+=length;
    return ds;
}
void placeCar(Car& car, const Track& track, float s, float lateral) {
    Road spot=track.at(s);
    spot.p=Track::point(spot,lateral);
    car.reset(spot);
    // Let the springs and dampers find their loaded travel on the crowned
    // surface before the grid brake takes over. Keep the assigned grid slot.
    for (int j=0;j<90;++j) {
        car.step(track,{false,false,false,false,true});
        car.p=spot.p+spot.u*dot(car.p-spot.p,spot.u);
        car.v=spot.u*dot(car.v,spot.u);
        car.w-=spot.u*dot(car.w,spot.u);
    }
    car.v=car.w={};
    for (auto& wheel:car.wheels) wheel.omega=wheel.spin=0;
}
}

void Race::start(const Track& track) {
    double keep=record;
    *this=Race{};
    record=keep;
    started=true;
    for (int i=0;i<gateCount;i++) gates[i]=track.at(i*track.length/gateCount);
    distance=safeProgress=progress=-4.5f;
    Road gridRoad=track.at(safeProgress);
    safeS=lastS=gridRoad.s;
    car.reset(gridRoad);
}

void Race::grid(const Track& track, int model, float position, float lateral) {
    start(track);
    record=0;
    competition=true;
    started=false;
    next=0;
    distance=safeProgress=progress=position;
    safeS=lastS=track.at(position).s;
    car.model=model;
    placeCar(car,track,position,lateral);
}

void Race::reset(const Track& track) {
    if (competition || finished || countdown>0) return;
    car.reset(track.at(safeS));
    lastS=safeS;
    progress=safeProgress;
    distance=((lap-1)*gateCount+(next?next-1:gateCount-1))*track.length/gateCount+progress;
    penalty+=3;
    time+=3;
    total+=3;
    valid=true;
    fault=Fault::None;
    wrongWay=false;
}

void Race::respawn(const Track& track, float position, float lateral) {
    // Even when moved behind an already validated gate, its successor
    // stays due. The extra metres have to be driven again before it counts.
    int passed=(lap-1)*gateCount+(next?next-1:gateCount-1);
    progress=position-(started?passed*track.length/gateCount:0.f);
    distance=position;
    safeProgress=progress;
    safeS=lastS=track.at(position).s;
    placeCar(car,track,position,lateral);
    penalty+=3;
    ++resetCount;
    valid=true;
    fault=Fault::None;
    wrongWay=false;
}

int Race::crossing(const Road& gate, Vec3 from, Vec3 to, float& fraction) {
    float d0=dot(from-gate.p,gate.f);
    float d1=dot(to-gate.p,gate.f);
    int direction = d0<0 && d1>=0 ? 1 : d0>0 && d1<=0 ? -1 : 0;
    if (!direction) return 0;
    fraction=d0/(d0-d1);
    Vec3 local=lerp(from,to,fraction)-gate.p;
    float height=dot(local,gate.u);
    if (height<-.1f || height>2.6f || std::abs(dot(local,gate.r))>gate.wall) return 0;
    return direction;
}

void Race::checkProgress(const Track& track, Vec3 from, Vec3 to) {
    if (!valid || finished || countdown>0) return;
    Contact c=track.query(to);
    float ds=delta(c.road.s,lastS,track.length);
    float spacing=track.length/gateCount;
    float travel=length(to-from);
    float height=dot(to-c.p,c.n);
    // At 120 Hz a legal step at maximum speed is about 0.56 m. Reject both
    // jumps in world space and changes of branch on nearby stretches of road.
    if (travel>1.5f || std::abs(ds)>1.8f*travel+1 ||
        std::abs(c.lateral)>c.road.wall+.2f || height<0 || height>3.5f) {
        valid=false;
        fault=Fault::Cut;
        return;
    }
    lastS=c.road.s;
    progress+=ds;
    float facing=dot(car.forward(),c.road.f);
    wrongWay=facing<-.2f || dot(car.v,c.road.f)<-1.6f;
    float fraction=0;
    float due=started?spacing:0;
    if (progress>due-3 && crossing(gates[next],from,to,fraction)==1) {
        if (wrongWay || facing<=0) {
            valid=false;
            fault=Fault::Backward;
            progress-=ds;
            return;
        }
        progress=delta(c.road.s,gates[next].s,track.length);
        safeS=gates[next].s;
        safeProgress=0;
        if (next==0) {
            // Grid approach counts towards overall time only. Split the
            // first and final ticks exactly at the start / finish plane.
            double residual=(1-fraction)*tickSeconds;
            if (!started) {
                started=true;
            } else {
                double lapTime=time-residual;
                laps[lap-1]=lapTime;
                if (best<=0 || lapTime<best) best=lapTime;
                if (!competition && (record<=0 || best<record)) record=best;
                if (lap==2) {
                    finished=true;
                    time=lapTime;
                    total=competition ? total-residual : laps[0]+laps[1];
                    distance=2*track.length;
                    return;
                }
                ++lap;
                if (!competition) penalty=0;
            }
            time=residual;
        }
        next=(next+1)%gateCount;
        due=spacing;
    }
    if (progress>due+3 || progress < (competition ? std::min(-spacing,safeProgress-8) : -spacing)) {
        valid=false;
        fault=progress<0 ? Fault::Backward : Fault::Missed;
        progress-=ds;
        return;
    }
    int gatesPassed=(lap-1)*gateCount+(next?next-1:gateCount-1);
    distance=(started?gatesPassed*spacing:0)+std::min(progress,due);
    // A recovery point can never skip a pending gate. A driver who backs
    // away from a missed gate retains the last legal recovery position.
    if (progress>=safeProgress && progress<due-4 && facing>.8f &&
        dot(car.up(),c.n)>.95f && std::abs(c.lateral)<c.road.width-1 &&
        height<.85f && !wrongWay) {
        safeS=c.road.s;
        safeProgress=progress;
    }
}

void Race::advanceClock() {
    countdown=std::max(-1.0,countdown-tickSeconds);
    if (countdown>0 && countdown<1.e-9) countdown=0;
    if (countdown<0 && !finished) {
        total+=tickSeconds;
        if (started) time+=tickSeconds;
    }
}

void Race::step(const Track& track, Input input) {
    if (finished) return;
    advanceClock();
    if (countdown>=0) return;
    Vec3 prev=car.p;
    car.step(track,input);
    checkProgress(track,prev,car.p);
}
}

