#include <windows.h>
#include "effects.h"
#include "competition.h"
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <cstdio>

namespace astra {
fs::path home;
void logLine(const std::string& line){
    std::ofstream(home/"astra.log",std::ios::app)<<line<<'\n';
    OutputDebugStringA((line+"\n").c_str());
}
namespace {
double seconds(){
    static const double frequency=[](){LARGE_INTEGER f;QueryPerformanceFrequency(&f);return double(f.QuadPart);}();
    LARGE_INTEGER t;QueryPerformanceCounter(&t);return t.QuadPart/frequency;
}
enum Code { Escape=1,W=17,R=19,Enter=28,A=30,S=31,D=32,C=46,Space=57,F3=61,Up=72,Down=80 };
struct Control {
    bool held[256]{},tap[256]{};
    bool quit=false,resize=false,minimized=false,lostFocus=false;
    void clear(){std::fill_n(held,256,false);std::fill_n(tap,256,false);}
    Input input()const{return {held[W],held[S],held[A],held[D],held[Space]};}
} keys;
LRESULT CALLBACK procedure(HWND window,UINT message,WPARAM wp,LPARAM lp){
    int code=(lp>>16)&255;
    switch(message){
        case WM_CLOSE:keys.quit=true;return 0;
        case WM_DESTROY:PostQuitMessage(0);return 0;
        case WM_SIZE:keys.minimized=wp==SIZE_MINIMIZED;keys.resize=true;return 0;
        case WM_KILLFOCUS:keys.clear();keys.lostFocus=true;return 0;
        case WM_KEYDOWN:
            if(!keys.held[code] && !(lp&(1<<30)))keys.tap[code]=true;
            keys.held[code]=true;return 0;
        case WM_KEYUP:keys.held[code]=false;return 0;
        case WM_ERASEBKGND:return 1;
        case WM_GETMINMAXINFO:{
            auto limits=reinterpret_cast<MINMAXINFO*>(lp);
            limits->ptMinTrackSize={760,520};return 0;
        }
    }
    return DefWindowProcW(window,message,wp,lp);
}
struct Rig {
    Vec3 heading{},velocity{};
    float distance=1,shock=0;
    Camera update(const Track& track,const Frame& f,float dt,bool hood,bool cut,float time){
        const Car& c=f.car;
        auto ground=track.query(c.p);
        float speed=c.speed(),blend=clamp(dot(c.v,c.forward())/18.f,0,.54f);
        Vec3 aim=normalize(lerp(c.forward(),normalize(c.v,c.forward()),blend));
        if(cut){heading=aim;velocity={};distance=1;shock=0;}
        float bump=0;
        for(auto& w:c.wheels)if(w.surface==Surface::Curb)bump=std::max(bump,fabsf(w.travelRate)*.18f);
        shock=std::max(shock*expf(-dt*7),clamp(c.impact*.14f+bump,0,1));
        for(float remaining=dt;remaining>0;remaining-=.008f){
            float h=std::min(.008f,remaining);
            velocity+=((aim-heading)*289-velocity*34)*h;
            heading=normalize(heading+velocity*h,aim);
        }
        Vec3 up=normalize(lerp(Vec3{0,1,0},ground.n,.22f));
        float shake=shock*.035f*sinf(time*79);
        Camera cam{};
        if(hood){
            cam.p=c.p+c.up()*(.61f+shake*.45f)+c.forward()*.77f;
            cam.f=normalize(c.forward()-c.up()*.068f);
            up=normalize(lerp(up,c.up(),.52f));
        }else{
            Vec3 center=c.p+c.up()*.47f;
            Vec3 back=normalize(lerp(heading,aim,.16f));
            Vec3 boom=-back*(6.09f+std::min(.68f,speed*.012f))+up*(1.22f+shake);
            float rise=f.count>1?clamp(.94f-speed*.033f,.12f,.94f):0;
            boom+=up*rise-back*(rise*.66f);
            // Lift above a following vehicle before the camera enters its roof.
            for(int i=1;i<f.count;i++){
                auto& rival=f.at(i);Vec3 gap=rival.p-center;
                if(dot(gap,back)>=0||length2(gap)>110)continue;
                float t=clamp(dot(gap,boom)/length2(boom),.1f,1);
                auto q=center+boom*t-rival.p;
                float x=fabsf(dot(q,rival.right()))-rival.body().halfWidth;
                float z=fabsf(dot(q,rival.forward()))-rival.body().halfLength;
                float proximity=clamp(1.7f-std::max(x,z),0,1);
                boom+=up*(clamp((1.62f-dot(q,rival.up()))/t,0,1.3f)*proximity);
            }
            float maxDist=1;
            for(int j=1;j<=20;++j){
                Vec3 probe=center+boom*(j*.05f);
                auto q=track.query(probe);
                if(fabsf(q.lateral)>q.road.wall-.38f||dot(probe-q.p,q.n)<.26f||
                   (q.road.gallery && dot(probe-q.p,q.n)>4.12f)){
                    maxDist=(j-1)*.05f;break;
                }
            }
            distance=std::min(maxDist,distance+dt*.88f);
            cam.p=center+boom*distance;
            if(distance<.53f)cam.p+=up*(1.9f*(.53f-distance));
            Vec3 focus=center+back*(5.1f+speed*.038f)+c.v*.032f-up*(.29f+.31f*rise+shake);
            cam.f=normalize(focus-cam.p);
        }
        cam.r=normalize(cross(up,cam.f),c.right());cam.u=cross(cam.f,cam.r);
        cam.slope=tanf((hood?30.f:25.2f)*pi/180.f+clamp(speed/70,0,1)*.081f);
        return cam;
    }
};
struct Perf {
    struct Sample { double ms; int tick; float build,reflection;double memory;};
    std::vector<Sample> samples;
    double start=0,previous=0,warm=0;
    bool started=false;
    void save(Renderer* gpu,const Competition* race,uint32_t seed){
        auto graphics=status(gpu);
        std::string name=race?(graphics.rt?"race-rt":"race-raster"):"benchmark";
        std::ofstream out(home/(name+".csv"));
        out<<(race?"frame,frame_ms,tick,tlas_ms,reflection_ms,vulkan_allocated_MiB\n":"frame,frame_ms\n")<<std::fixed<<std::setprecision(5);
        std::vector<double> times;
        double build=0,reflection=0,peak=0;
        for(auto& row:samples){
            times.push_back(row.ms);build+=row.build;reflection+=row.reflection;peak=std::max(row.memory,peak);
            out<<times.size()<<','<<row.ms;
            if(race)out<<','<<row.tick<<','<<row.build<<','<<row.reflection<<','<<row.memory;
            out<<'\n';
        }
        std::sort(times.begin(),times.end());
        auto n=times.size();
        std::ostringstream s;s<<graphicsInfo(gpu)<<std::fixed<<std::setprecision(4)<<"\n"
            <<n<<" frames in "<<previous-start<<" s, FPS "<<n/(previous-start)
            <<", median "<<(times[n/2]+times[(n-1)/2])*.5<<" ms, p99 "<<times[size_t(ceil(n*.99))-1]<<" ms, warmup "<<warm<<" s excluded\n"
            <<"Mean TLAS "<<build/n<<" ms, "<<graphics.instances<<" instances, mean reflection "<<reflection/n
            <<" ms, peak sampled allocation "<<peak<<" MiB\n";
        if(race){
            s<<"Seed "<<seed<<", passes "<<race->passes<<", contacts "<<race->contacts<<", incidents "<<race->incidents
             <<", resets "<<race->resets<<", end tick "<<samples.back().tick<<"\n";
            s<<std::setprecision(9);
            for(int i:race->order){
                auto& r=race->drivers[i];
                s<<i<<" P"<<race->rank[i]<<" lap "<<r.lap<<" next "<<r.next<<" distance "<<r.distance
                 <<" position "<<r.car.p.x<<" "<<r.car.p.y<<" "<<r.car.p.z<<" penalty "<<r.penalty<<"\n";
            }
        }
        logLine(s.str());std::ofstream summary(home/(name+".txt"));summary<<s.str();
        if(!out||!summary)throw std::runtime_error("Cannot write benchmark next to executable");
    }
};
void benchmarkCar(const Track& t,Frame& f,float s){
    auto road=t.at(s);auto& c=f.car;
    c.reset(road);float speed=t.length/60.f;
    c.v=road.f*speed;c.gear=4;c.rpm=5600;
    for(int k=0;k<4;k++){
        auto& w=c.wheels[k];w.spin=fmodf(s/tune::radius,2*pi);
        w.steer=k<2?atanf(road.curvature*2.65f):0;
    }
}
void inject(HWND w,int scan,bool down){
    SendMessage(w,down?WM_KEYDOWN:WM_KEYUP,0,LPARAM(scan)<<16);
}
const wchar_t* smokeStep(HWND w,int frame,const Race& race,const Info& info){
    auto ensure=[](bool pass,const char* test){
        if(!pass)throw std::runtime_error(std::string("Smoke test failed: ")+test);
        logLine(std::string("PASS ")+test);
    };
    auto press=[&](int code){inject(w,code,true);inject(w,code,false);};
    switch(frame){
        case 0:inject(w,W,true);break;
        case 12:return L"start.bmp";
        case 70:ensure(race.car.speed()==0&&race.countdown>0,"grid lock");break;
        case 160:ensure(race.car.speed()>6,"W after GO");return L"drive.bmp";
        case 161:press(Escape);break;
        case 165:ensure(info.pause && std::abs(race.total-2.366666667)<.01,"Esc pause, frozen clock");return L"pause.bmp";
        case 166:press(Escape);break;
        case 170:ensure(!info.pause,"resume");SetWindowPos(w,nullptr,0,0,1064,665,SWP_NOMOVE|SWP_NOZORDER);break;
        case 174:{
            RECT area{};GetClientRect(w,&area);
            ensure(area.right!=1280 && area.bottom!=720,"window resize");press(C);break;
        }
        case 178:ensure(info.hood,"hood view");return L"hood.bmp";
        case 179:press(C);press(F3);inject(w,D,true);inject(w,Space,true);break;
        case 195:inject(w,D,false);inject(w,Space,false);return L"drift.bmp";
        case 198:press(R);break;
        case 200:ensure(race.penalty==3,"recovery");press(Enter);break;
        case 205:ensure(race.countdown>2 && race.total==0 && race.car.speed()==0,"restart");break;
        case 206:
            ShowWindow(w,SW_MINIMIZE);
            ensure(keys.minimized,"minimize");
            ShowWindow(w,SW_RESTORE);
            ensure(!keys.minimized,"restore");
            SendMessage(w,WM_KILLFOCUS,0,0);break;
        case 209:ensure(info.pause && !keys.held[W],"focus loss");press(Down);break;
        case 210:press(Down);break;
        case 211:press(Down);break;
        case 212:press(Enter);break;
        case 214:throw std::runtime_error("Exit menu failed");
    }
    return nullptr;
}
// Controlled optical test only. The identical stationary transforms are reloaded
// in both paths, with the yellow car above the upper edge of the primary view.
void fixtureFrame(const Track& t,Frame& f){
    struct State{Camera camera;Car cars[4];} state{};
    auto path=home/"pool-test.bin";
    std::ifstream input(path,std::ios::binary);
    if(!input.read(reinterpret_cast<char*>(&state),sizeof(state))){
        for(int i=0;i<4;i++){
            auto r=t.at(i==3?2696.f:2640.f+i*7);r.p=Track::point(r,-2);
            state.cars[i].model=i;state.cars[i].reset(r);
        }
        auto r=t.at(2683);auto& view=state.camera;
        view.p=Track::point(r,-.87f)+r.u*2.40f;view.f=normalize(r.f-r.u*.533f-r.r*.08f);
        view.r=normalize(cross(r.u,view.f));view.u=cross(view.f,view.r);view.slope=.246f;
        std::ofstream(path,std::ios::binary).write(reinterpret_cast<const char*>(&state),sizeof(state));
    }
    for(int i=0;i<4;i++)if(state.cars[i].model!=i)throw std::runtime_error("Invalid reflection test state");
    f.camera=state.camera;
    for(int i=0;i<4;++i)f.at(i)=state.cars[i];
    f.time=0;f.shade=0;
}
int run(HINSTANCE app,std::wstring args){
    auto option=[&](const wchar_t* flag){return args.find(flag)!=std::wstring::npos;};
    bool compare=option(L"--compare"),bench=option(L"--benchmark")||compare,smoke=option(L"--smoke");
    bool fixture=option(L"--fixture"),show=option(L"--showcase");
    bool automatic=bench||show||fixture;
    bool solo=bench?!option(L"--race"):!fixture&&!show&&option(L"--time-trial");
    SetProcessDpiAwarenessContext(DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2);
    WNDCLASSEX wc{sizeof(wc)};wc.hInstance=app;wc.lpfnWndProc=procedure;wc.lpszClassName=L"AstraCircuit";
    wc.hCursor=LoadCursor(nullptr,IDC_ARROW);
    if(!RegisterClassEx(&wc))throw std::runtime_error("RegisterClassEx failed");
    int sw=GetSystemMetrics(SM_CXSCREEN),sh=GetSystemMetrics(SM_CYSCREEN);
    int h=automatic?1080:std::min({900,sh-110,(sw-36)*9/16});
    if(smoke||option(L"--720"))h=720;
    if(option(L"--1080"))h=1080;
    RECT rect{0,0,h*16/9,h};
    DWORD style=automatic?WS_POPUP:WS_OVERLAPPEDWINDOW;
    AdjustWindowRect(&rect,style,FALSE);
    int w=rect.right-rect.left;h=rect.bottom-rect.top;
    HWND window=CreateWindow(wc.lpszClassName,L"ASTRA   /   Costa Sol",style,std::max(0,(sw-w)/2),std::max(0,(sh-h)/2),w,h,nullptr,nullptr,app,nullptr);
    if(!window)throw std::runtime_error("CreateWindow failed");
    int shadows=option(L"--low-shadows")?1024:option(L"--high-shadows")?3072:2048;
    int faces=option(L"--one-face")?1:option(L"--full-probe")?6:2;
    Rt request=option(L"--rt off")?Rt::Off:option(L"--rt on")?Rt::On:Rt::Auto;
    uint32_t seed=42;
    size_t index=args.find(L"--seed ");
    if(index!=std::wstring::npos)seed=uint32_t(wcstoul(args.c_str()+index+7,nullptr,10));
    auto create=[&](){return createRenderer(window,automatic,shadows,faces,!option(L"--no-msaa"),request,option(L"--simulate-no-rt"));};
    std::unique_ptr<Renderer,decltype(&destroyRenderer)> renderer(create(),destroyRenderer);
    Track track;Competition event;Race& race=event.drivers[0];Rig rig;Frame f;Info info;Effects effects[4];Clock120 clock;Perf perf;
    auto recordFile=home/"record.txt";
    if(solo){
        std::ifstream(recordFile)>>race.record;
        if(!std::isfinite(race.record)||race.record<=0)race.record=0;
    }else{info.event=&event;f.count=4;}
    Car prev[4]{};
    auto restart=[&](){
        if(solo)race.start(track);else event.start(track,seed);
        if(bench&&!solo)for(int j=0;j<360;j++)event.step(track,{},true);
        for(int i=0;i<f.count;++i){prev[i]=event.drivers[i].car;effects[i].reset(true);}
        f.time=0;f.refresh=true;clock={};info.penaltyFlash=info.blocked=0;
    };
    restart();info.bench=bench&&solo;
    ShowWindow(window,SW_SHOW);UpdateWindow(window);keys.resize=false;
    int frame=0,frames=0,tick=0;
    bool gotFinish=false;
    double last=seconds(),begin=last,fpsStart=last;
    while(!keys.quit){
        MSG msg;
        while(PeekMessage(&msg,nullptr,0,0,PM_REMOVE)){
            if(msg.message==WM_QUIT)keys.quit=true;
            TranslateMessage(&msg);DispatchMessage(&msg);
        }
        if(keys.quit)break;
        if(keys.minimized){WaitMessage();last=seconds();continue;}
        const wchar_t* capture=smoke?smokeStep(window,frame,race,info):nullptr;
        std::wstring filename;
        if(smoke&&option(L"--switch")){
            auto press=[&](int code){inject(window,code,true);inject(window,code,false);};
            if(frame==162||frame==163)press(Down);
            if(frame==164)press(Enter);
            if(frame==165)logLine("Mode switch while paused, rank "+std::to_string(event.rank[0])+" distance "+std::to_string(race.distance));
        }
        double now=seconds(),elapsed=smoke?1./30.:now-last;last=now;
        if(automatic && keys.tap[Escape])break;
        if(!automatic){
            if(keys.lostFocus){info.pause=true;info.option=0;}
            if(keys.tap[Escape]){info.pause=!info.pause;info.option=0;elapsed=0;}
            if(keys.tap[F3])info.debug=!info.debug;
            if(keys.tap[C]){info.hood=!info.hood;f.refresh=true;}
            if(info.pause){
                if(keys.tap[W]||keys.tap[Up])info.option=(info.option+3)%4;
                if(keys.tap[S]||keys.tap[Down])info.option=(info.option+1)%4;
            }
            if(keys.tap[Enter]){
                if(info.pause&&info.option==3)break;
                if(info.pause&&info.option==2){
                    request=Rt((int(request)+1)%3);renderer.reset();renderer.reset(create());
                    f.refresh=true;last=seconds();
                }else{
                    if(!info.pause||info.option==1)restart();
                    info.pause=false;
                }
                elapsed=0;
            }
            if(!info.pause && !race.finished && keys.tap[R] && race.countdown<=0){
                if(solo)race.reset(track);
                if(solo||event.reset(track)){
                    prev[0]=race.car;effects[0].reset(false);f.refresh=true;info.penaltyFlash=1.6f;
                    logLine("Player recovery +3 s at "+std::to_string(race.total));
                }else info.blocked=1.4f;
            }
        }
        keys.lostFocus=false;std::fill_n(keys.tap,256,false);
        f.dt=info.pause?0:clamp(float(elapsed),0,.1f);info.steps=0;
        float impulse=0;
        if(bench&&!perf.started&&now-begin>=3){
            perf.started=true;perf.warm=now-begin;perf.previous=perf.start=now;
        }
        double sec=perf.started?now-perf.start:0.;
        if(bench&&solo){
            float arc=track.length*float(sec)/60-4.5f;
            if((option(L"--captures")||compare)&&!perf.started){
                struct View {float s;const wchar_t* name;};
                const View shot[]={{3,L"arch.bmp"},{225,L"coast.bmp"},{664,L"bends.bmp"},
                    {track.hairpin-48,L"braking.bmp"},{track.hairpin,L"hairpin.bmp"},
                    {1643,L"gallery.bmp"},{2195,L"ridge.bmp"}};
                if(frame<int(std::size(shot))){
                    arc=shot[frame].s;capture=shot[frame].name;f.refresh=true;
                }else if(compare)break;
                else if(frame==int(std::size(shot)))f.refresh=true;
            }
            benchmarkCar(track,f,arc);
            race.car=f.car;race.time=sec;race.total=sec;race.countdown=-1;
        }else{
            double oldRecord=race.record;
            auto running=[&](){return solo?!race.finished:!event.done;};
            float alpha=clock.alpha();
            if(!info.pause&&running()&&!fixture){
                if(bench){
                    double ticks=std::min(7200.,sec*120.);
                    info.steps=std::clamp(int(ticks)-tick,0,12);
                    alpha=float(ticks-int(ticks));
                }else if(show){
                    info.steps=frame==0?0:tick<2600|| (tick>=4320&&tick<5200)?4:12;
                    alpha=1;f.dt=float(info.steps*tickSeconds);
                }else{
                    info.steps=clock.advance(elapsed);info.lost=clock.lost;alpha=clock.alpha();
                }
                for(int j=0;j<info.steps&&running();j++){
                    int resets[4]{};
                    for(int i=0;i<f.count;i++){prev[i]=event.drivers[i].car;resets[i]=event.drivers[i].resetCount;}
                    if(solo)race.step(track,keys.input());else event.step(track,keys.input(),automatic);
                    ++tick;
                    impulse=std::max(impulse,race.car.impact);
                    for(int i=0;i<f.count;++i){
                        const auto& d=event.drivers[i];
                        if(resets[i]!=d.resetCount){
                            effects[i].reset(false);prev[i]=d.car;f.refresh=true;
                            logLine("Recovery +3 s for car "+std::to_string(i)+" at "+std::to_string(d.total)+" s, "+std::to_string(d.distance)+" m");
                        }
                        if(race.countdown<=0)effects[i].step(track,d.car);
                    }
                }
                info.penaltyFlash=std::max(0.f,info.penaltyFlash-f.dt);
                info.blocked=std::max(0.f,info.blocked-f.dt);
            }
            if(solo&&race.record!=oldRecord){
                std::ofstream save(recordFile);save<<std::setprecision(12)<<race.record;
                if(!save)logLine("Unable to save record");
            }
            for(int i=0;i<f.count;i++)f.at(i)=interpolate(prev[i],event.drivers[i].car,running()?alpha:1);
            f.car.impact=impulse;
        }
        if(show){
            if(tick==0)capture=L"grid.bmp";
            if(tick==240)capture=L"grid-settled.bmp";
            if(tick>=780&&tick<=972&&(tick%12==0||(tick>=892&&tick<=920))){
                filename=L"spray-"+std::to_wstring(tick)+L".bmp";capture=filename.c_str();
            }
            if(tick>=1116&&tick<=2136&&(tick%84==0||(tick>=2052&&tick%12==0))){
                filename=L"pass-"+std::to_wstring(tick)+L".bmp";capture=filename.c_str();
            }
            bool hood=tick>=2140&&tick<2496;
            if(hood!=info.hood){info.hood=hood;f.refresh=true;}
            if(tick==2220)capture=L"hood.bmp";
            if(tick>=4350&&tick<5050&&tick%60==0){
                filename=L"approach-"+std::to_wstring(tick)+L".bmp";capture=filename.c_str();
            }
            if(race.finished&&!gotFinish){capture=L"finish-live.bmp";gotFinish=true;}
            if(event.done)capture=L"finish.bmp";
            if(tick>32000)throw std::runtime_error("Capture race timed out");
        }
        if(!info.pause&&!(solo?race.finished:event.done))f.time+=f.dt;
        if(bench&&!solo)f.time=float(sec);
        bool covered=track.query(f.car.p).road.gallery;
        f.shade=lerp(f.shade,covered?1.f:0.f,f.refresh?1.f:1.f-expf(-f.dt*12));
        f.camera=rig.update(track,f,info.pause?0:f.dt,info.hood,f.refresh,f.time);
        if(fixture){
            fixtureFrame(track,f);
            if(frame==7){
                capture=L"outside.bmp";
                auto& view=f.camera;
                auto& car=f.at(3);
                float y=0;
                for(float a:{-1.f,1.f})for(float b:{-1.f,1.f}){
                    auto d=car.p+car.right()*a*1.12f+car.forward()*b*2.12f-car.up()*.51f-view.p;
                    y=std::min(y==0?100.f:y,dot(d,view.u)/(dot(d,view.f)*view.slope));
                }
                if(y<=1)throw std::runtime_error("Test car entered the primary frustum");
                logLine("Yellow lower bounds above center (top = 1): "+std::to_string(y));
            }
        }
        f.fx.v.clear();f.fx.i.clear();info.decals=info.particles=0;
        for(int i=f.count-1;i>=0;i--)effects[i].render(track,f,info,f.at(i));
        info.graphics=status(renderer.get());
        if(show&&tick==944)info.debug=true;
        if(!fixture)buildHud(f.hud,getAspect(renderer.get()),track,race,info);
        if(show&&tick==944){info.debug=false;capture=L"telemetry.bmp";}
        bool drawn=draw(renderer.get(),f,keys.resize,capture);keys.resize=false;
        if(!drawn)continue;
        ++frame;++frames;
        double end=seconds();
        auto stats=status(renderer.get());
        if(capture){
            std::ostringstream line;line<<fs::path(capture).string()<<" tick "<<tick<<" s "<<race.distance<<" particles "<<info.particles
                <<" passes "<<event.passes<<" active "<<(stats.rt?"RT":"RASTER")<<" instances "<<stats.instances
                <<" TLAS "<<stats.buildMs<<" reflection "<<stats.reflectionMs<<" ms";logLine(line.str());
        }
        if((show&&event.done)||(fixture&&frame>=8))break;
        if(end-fpsStart>.35){info.fps=float(frames/(end-fpsStart));info.ms=1000/info.fps;fpsStart=end;frames=0;}
        if(bench&&perf.started){
            perf.samples.push_back({(end-perf.previous)*1000.,tick,stats.buildMs,stats.reflectionMs,stats.deviceMiB});perf.previous=end;
            if(end-perf.start>=60&&(solo||tick>=7200)){perf.save(renderer.get(),solo?nullptr:&event,seed);break;}
        }
    }
    renderer.reset();DestroyWindow(window);
    if(smoke){if(frame<211)return 4;logLine("PASS exit menu");}
    return 0;
}
}
}
int WINAPI wWinMain(HINSTANCE app,HINSTANCE,LPWSTR cmd,int){
    using namespace astra;
    wchar_t file[32768]{};GetModuleFileNameW(nullptr,file,32768);home=fs::path(file).parent_path();
    std::wstring args(cmd);
    bool study=args.find(L"--ai-study")!=std::wstring::npos;
    if(study||args.find(L"--tests")!=std::wstring::npos){
        AttachConsole(ATTACH_PARENT_PROCESS);
        FILE* stream=nullptr;
        freopen_s(&stream,study?"ai-study.log":"tests.log","w",stdout);
        int rc=study?runAIStudy():runTests();fflush(stdout);return rc;
    }
    try{
        std::ofstream(home/"astra.log")<<"ASTRA  |  COSTA SOL   MSVC "<<_MSC_FULL_VER<<"\n";
        return run(app,args);
    }catch(const std::exception& e){
        logLine(e.what());
        if(args.empty())MessageBoxA(nullptr,e.what(),"Astra",MB_OK|MB_ICONERROR);
        return 1;
    }
}
