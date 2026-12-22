#include "game.h"
#include "competition.h"
#include <cstdio>
namespace astra {
namespace {
using U=uint32_t;
constexpr U white=0xfffaffff,dim=0xffc7b9ac,mint=0xffc9ff55,ink=0xff21150c,
            dark=0xd51b1109,orange=0xff327bff,red=0xff4444ff;
constexpr U colours[]={0xff5040fc,0xffff9950,0xff75dc39,0xff41eaff};
constexpr const char* names[]={"YOU","BLUE","GREEN","YELLOW"};
template<class... T>std::string fmt(const char* f,T... a){char b[256];std::snprintf(b,sizeof(b),f,a...);return b;}
std::string timeText(double sec){
    int ms=int(sec*1000+.5);
    return fmt("%02d:%02d.%03d",ms/60000,ms/1000%60,ms%1000);
}
// Each glyph stores seven horizontal spans, from top to baseline.
const uint8_t font[][7]={
    {14,17,19,21,25,17,14},{4,12,4,4,4,4,14},{14,17,1,6,8,16,31},
    {30,1,1,14,1,1,30},{2,6,10,18,31,2,2},{31,16,16,30,1,1,30},
    {14,16,16,30,17,17,14},{31,1,2,4,8,8,8},{14,17,17,14,17,17,14},{14,17,17,15,1,1,14},
    {14,17,17,31,17,17,17},{30,17,17,30,17,17,30},{15,16,16,16,16,16,15},
    {30,17,17,17,17,17,30},{31,16,16,30,16,16,31},{31,16,16,30,16,16,16},
    {15,16,16,23,17,17,15},{17,17,17,31,17,17,17},{14,4,4,4,4,4,14},
    {7,2,2,2,2,18,12},{17,18,20,24,20,18,17},{16,16,16,16,16,16,31},
    {17,27,21,21,17,17,17},{17,25,25,21,19,19,17},{14,17,17,17,17,17,14},
    {30,17,17,30,16,16,16},{14,17,17,17,21,18,13},{30,17,17,30,20,18,17},
    {15,16,16,14,1,1,30},{31,4,4,4,4,4,4},{17,17,17,17,17,17,14},
    {17,17,17,17,17,10,4},{17,17,17,21,21,27,17},{17,17,10,4,10,17,17},
    {17,17,10,4,4,4,4},{31,1,2,4,8,16,31},
    {0,0,4,0,0,4,0},{0,0,0,0,0,6,6},{0,0,0,31,0,0,0},{1,1,2,4,8,16,16},
    {0,4,4,31,4,4,0},{0,8,4,2,4,8,0},{4,4,4,4,4,0,4},{0}
};
struct Pen {
    Ui& data; float width,height;
    void point(Vec2 p,U c){data.push_back({2*p.x/width-1,2*p.y/height-1,c});}
    void tri(Vec2 a,Vec2 b,Vec2 c,U col){point(a,col);point(b,col);point(c,col);}
    void quad(Vec2 a,Vec2 b,Vec2 c,Vec2 d,U col){tri(a,b,c,col);tri(a,c,d,col);}
    void rect(float x,float y,float w,float h,U col,float skew=0){
        quad({x+skew,y},{x+w+skew,y},{x+w,y+h},{x,y+h},col);
    }
    void line(Vec2 a,Vec2 b,float h,U col){
        float x=b.x-a.x,y=b.y-a.y,scale=.5f*h/sqrtf(x*x+y*y+.00001f);
        x*=scale;y*=scale;
        quad({a.x-y-x,a.y+x-y},{b.x-y+x,b.y+x+y},{b.x+y+x,b.y-x+y},{a.x+y-x,a.y-x-y},col);
    }
    void text(float x,float y,std::string_view s,float size,U col,bool center=false,float italic=0){
        if(center)x-=(float(s.size())*6-1)*size*.5f;
        for(char ch:s){
            int k=ch>='0'&&ch<='9'?ch-'0':ch>='A'&&ch<='Z'?ch-'A'+10:
                ch==':'?36:ch=='.'?37:ch=='-'?38:ch=='/'?39:ch=='+'?40:ch=='>'?41:ch=='!'?42:43;
            for(int j=0;j<7;j++){
                int bits=font[k][j];
                for(int i=0;i<5;){
                    if(!(bits&(16>>i))){++i;continue;}
                    int from=i++;
                    while(i<5 && (bits&(16>>i)))++i;
                    rect(x+(from+(6-j)*italic)*size,y+j*size,(i-from)*size,size,col,size*italic);
                }
            }
            x+=size*6;
        }
    }
    // Slanted instrument numerals with cut corners.
    void digit(float x,float y,int d,float s,U col){
        static const int code[]={119,36,93,109,46,107,123,37,127,111};
        auto p=[&](float a,float b){return Vec2{x+s*(a+.154f*(72-b)),y+s*b};};
        for(int i=0;i<7;i++)if(code[d]&(1<<i)){
            bool h=i%3==0;
            float a=h?22.f:(i%3==1?5.f:39.f),b=h?5+float(i/3)*31:(i<3?20.5f:51.5f);
            auto v=[&](float u,float w){return p(a+(h?u:w),b+(h?w:u));};
            float e=h?21.f:15.5f;
            quad(v(-e+4,-5),v(e-4,-5),v(e-4,5),v(-e+4,5),col);
            tri(v(-e,0),v(-e+4,-5),v(-e+4,5),col);
            tri(v(e,0),v(e-4,-5),v(e-4,5),col);
        }
    }
    void map(const Track& t,const Car& c,const Competition* event,bool debug){
        float x=debug?width-64:261,y=height-(debug?292:119);
        auto proj=[&](Vec3 p){return Vec2{x+p.x*.272f,y+(100-p.z)*.218f};};
        for(int pass=0;pass<2;pass++){
            Vec2 prev=proj(t.rows[0].p);
            for(size_t i=6;i<t.rows.size()+6;i+=6){
                Vec2 q=proj(t.rows[std::min(i,t.rows.size()-1)].p);
                line(prev,q,pass?3.3f:7.7f,pass?0xffefe7de:ink);prev=q;
            }
        }
        Vec2 p=proj(c.p); Vec3 f=c.forward();
        if(event) {
            Vec2 points[4];
            for(int i=0;i<4;i++) points[i]=proj(event->drivers[i].car.p);
            // Cars on the same few metres of road must stay legible on a
            // whole-lap map. Spread overlapping markers around their centroid.
            for(int pass=0;pass<12;pass++) for(int a=0;a<3;a++) for(int b=a+1;b<4;b++) {
                float dx=points[a].x-points[b].x,dy=points[a].y-points[b].y;
                float length=sqrtf(dx*dx+dy*dy);
                float gap=a?17.f:21.f;
                if(length>gap) continue;
                if(length<.001f){dx=0;dy=1;length=1;}
                float factor=.5f*(gap-length)/length;
                points[a].x+=dx*factor;points[b].x-=dx*factor;
                points[a].y+=dy*factor;points[b].y-=dy*factor;
            }
            p=points[0];
            for(int i=1;i<4;i++) {
                Vec2 q=points[i];
                for(float r : {8.4f,5.9f}) {
                    Vec2 last{q.x+r,q.y};
                    for(int j=1;j<=12;j++) {
                        float a=float(j)*pi/6;
                        Vec2 next{q.x+r*cosf(a),q.y+r*sinf(a)};
                        tri(last,next,q,r>7?ink:colours[i]);
                        last=next;
                    }
                }
            }
        }
        for(float s:{1.45f,1.f}){
            auto a=[&](float l,float r){return Vec2{p.x+(f.x*l+f.z*r)*s,p.y+(-f.z*l+f.x*r)*s};};
            tri(a(12,0),a(-8,8),a(-8,-8),s>1?ink:event?colours[0]:mint);
        }
        if(event) tri({p.x,p.y-3},{p.x+3,p.y+2},{p.x-3,p.y+2},white);
    }
    void controls(float x,float y){
        const char* labels[]={"W  THROTTLE     S  BRAKE / REV","A D  STEER      SPACE  E-BRAKE","R  RECOVER +3   C  CAMERA","ENTER  RESTART  ESC  PAUSE"};
        for(auto s:labels){text(x,y,s,2.1f,white);y+=25;}
    }
};
// Relative progress is displayed in metres. Only the result screen switches
// to time gaps, once the leading car has recorded a finish time.
void leaderboard(Pen& p,const Competition& event) {
    auto& player=event.drivers[0];
    p.rect(36,34,398,90,dark,10);
    p.rect(36,34,6,90,mint,10);
    p.text(61,50,"POS",2,mint);
    p.text(59,79,fmt("%d/4",event.rank[0]),4,white,false,.11f);
    p.text(152,50,"LAP",2,mint);
    p.text(150,79,fmt("%d/2",player.lap),4,white,false,.11f);
    p.text(244,50,"RACE TIME",2,mint);
    p.text(241,81,timeText(player.total),3.29f,white,false,.11f);
    p.rect(35,129,323,134,dark);
    for(int k=0;k<4;k++) {
        int id=event.order[k];
        auto& r=event.drivers[id];
        float y=136+k*31.f;
        if(!id) p.rect(35,y,323,28,0x24c9ff55);
        p.rect(48,y+5,6,18,colours[id],2);
        p.text(65,y+7,std::to_string(k+1),2,dim);
        p.text(90,y+7,names[id],2.08f,id?white:mint);
        if(id) {
            float gap=r.distance-player.distance;
            p.text(185,y+7,r.finished?"FINISH":fabsf(gap)<.5f?"LEVEL":fmt("%+.0f M",gap),1.98f,dim);
        } else p.text(185,y+7,"PLAYER",1.98f,mint);
        if(r.penalty) p.text(281,y+7,fmt("+%.0f S",r.penalty),1.95f,orange);
    }
    if(player.penalty) {
        p.rect(35,267,323,31,dark);
        p.text(48,276,fmt("PENDING PENALTY  +%.0f S",player.penalty),2,orange);
    }
}

void raceResults(Pen& p,const Competition& event) {
    float x=(p.width-1040)*.5f,y=p.height*.5f-246,m=p.width*.5f;
    p.rect(x,y,1040,492,0xf21e130a);
    p.rect(x,y,1040,5,mint);
    p.text(x+38,y+34,"ASTRA  /  COSTA SOL",2.45f,mint,false,.11f);
    p.text(x+34,y+72,event.done?"RACE RESULTS":"LIVE RESULTS",4.92f,white,false,.13f);
    p.text(x+822,y+44,"YOUR PLACE",2.2f,dim);
    p.text(x+823,y+77,fmt("%d / 4",event.rank[0]),4.6f,mint,false,.13f);
    constexpr float col[]={32,126,222,381,558,706,878};
    constexpr const char* labels[]={"PLACE","ROAD","DRIVER","BEST LAP","PENALTY","TOTAL","GAP"};
    for(int i=0;i<7;i++)p.text(x+col[i],y+146,labels[i],2,dim);
    p.rect(x+28,y+171,984,1,0x55ffffff);
    bool changed=false;
    const auto& first=event.drivers[event.order[0]];
    double best=first.total+first.penalty;
    for(int k=0;k<4;k++) {
        int id=event.order[k];
        const Race& r=event.drivers[id];
        float row=y+182+49*k;
        U tint=!id?mint:white;
        if(!id) p.rect(x+24,row,992,43,0x26c9ff55,5);
        p.rect(x+202,row+11,7,21,colours[id],2);
        auto cell=[&](int i,std::string_view text,U colour){p.text(x+col[i],row+13,text,2.38f,colour);};
        changed|=r.finished && r.place!=k+1;
        cell(0,r.dnf?"DNF":r.finished?std::to_string(k+1):"--",r.dnf?orange:tint);
        cell(1,r.finished?std::to_string(r.place):"--",r.finished&&r.place!=k+1?orange:dim);
        cell(2,names[id],tint);
        cell(3,r.best?timeText(r.best):"--:--.---",tint);
        cell(4,fmt("+%.0f S",r.penalty),r.penalty?orange:dim);
        cell(5,r.dnf?"DNF":r.finished?timeText(r.total+r.penalty):fmt("LAP %d/2",r.lap),tint);
        cell(6,r.finished?(k?fmt("+%.3f S",r.total+r.penalty-best):"LEADER"):"--",tint);
    }
    p.text(m,y+393,changed?"PENALTIES CHANGED THE FINISH ORDER. ROAD SHOWS THE ORIGINAL PLACE.":
        "TOTAL INCLUDES PENALTIES. ROAD SHOWS THE FINISH ORDER.",2.05f,changed?orange:dim,true);
    p.rect(x+28,y+428,984,1,0x55ffffff);
    p.text(x+37,y+449,event.done?"FINAL CLASSIFICATION":fmt("WAITING FOR FINISHERS   %02d S",int(ceil(event.remaining))),2.24f,dim);
    p.text(x+723,y+449,"ENTER  /  RESTART",2.5f,mint);
}

void pauseMenu(Pen& p,const Info& info) {
    float m=p.width*.5f,y=p.height*.5f-307;
    const Graphics& g=info.graphics;
    p.rect(m-326,y,652,614,0xf21e130a);
    p.rect(m-326,y,652,5,mint);
    p.text(m,y+33,"ASTRA    /    COSTA SOL",2.25f,mint,true,.12f);
    p.text(m,y+77,"PAUSED",6.4f,white,true,.15f);
    const char* items[]={"CONTINUE","RESTART","GRAPHICS","EXIT"};
    for(int i=0;i<4;i++) {
        bool on=i==info.option;
        if(on)p.rect(m-264,y+152+i*50,522,43,mint,6);
        std::string label=items[i];
        if(i==2) label+=fmt("  /  RT %s",modeName(g.request));
        p.text(m,y+163+i*50,label,3,on?ink:white,true,.08f);
    }
    p.text(m,y+366,fmt("RT REQUEST  %s    ACTIVE  %s",modeName(g.request),g.rt?"RT":"RASTER"),2.17f,mint,true);
    if(!g.warning.empty())p.text(m,y+396,g.warning,2,orange,true);
    p.text(m,y+438,info.option==2?"ENTER  /  CYCLE AUTO - ON - OFF":"W / S  SELECT    ENTER  CONFIRM",2,dim,true);
    p.rect(m-263,y+479,526,1,0x55ffffff);
    p.controls(m-184,y+500);
}

void diagnostics(Pen& p,const Race& race,const Info& info) {
    float top=p.height-363;
    p.rect(35,top,612,328,0xeb19100a);
    auto stat=[&](std::string txt,U col=white){top+=23.6f;p.text(54,top,txt,1.98f,col);};
    auto& c=race.car;
    stat(info.fps?fmt("%.1f FPS  %.2f MS  STEPS %d  LOST %d",info.fps,info.ms,info.steps,info.lost):"FPS --   FRAME --",mint);
    stat(fmt("%.1f KM/H   %.0f RPM   GEAR %d",c.speed()*3.6f,c.rpm,c.gear));
    stat("    SURF    N   SLIP    ANG   TRAVEL MM  H2O MM",dim);
    const char* tyre[]={"FL","FR","RL","RR"};const char* surf[]={"DRY","WET","GRVL","GRASS","CURB"};
    for(int i=0;i<4;i++) {
        auto& b=c.wheels[i];
        stat(fmt("%s  %-5s %5.0f %5.2f  %5.2f     %5.1f   %5.2f",tyre[i],b.contact?surf[int(b.surface)]:"AIR",
                 b.load,b.slip,b.angle,b.travel*1000,b.water),b.water>.05f?mint:white);
    }
    stat(fmt("DECALS %d   PARTICLES %d",info.decals,info.particles));
    stat(fmt("GATE %02d/48   %s   F3  TELEMETRY",race.next?race.next:gateCount,race.valid?"VALID":"INVALID"),mint);
    const Graphics& g=info.graphics;
    stat(fmt("RT REQUEST  %s    ACTIVE  %s",modeName(g.request),g.rt?"RT":"RASTER"),mint);
    if(g.rt) stat(fmt("TLAS INSTANCES %d   MEMORY %.0f MIB",g.instances,g.deviceMiB));
    else if(!g.warning.empty())stat(g.warning,orange);
    else stat(fmt("DEVICE MEMORY %.0f MIB",g.deviceMiB));
    auto ms=[](float v){return v>=0?fmt("%.2f",v):"--";};
    stat("GPU MS   TLAS "+ms(g.buildMs)+"   REFLECTIONS "+ms(g.reflectionMs));
}
}
void buildHud(Ui& verts,float aspect,const Track& t,const Race& race,const Info& info){
    verts.clear();
    float h=std::max(900.f,1240.f/aspect),w=h*aspect,m=w/2;
    Pen p{verts,w,h};auto& c=race.car;
    bool help=race.countdown>0&&!info.pause;
    const auto& g=info.graphics;
    if(info.bench&&!info.event){
        p.rect(28,27,373,48,dark);
        p.text(46,43,fmt("ASTRA / BENCH  %02d S  /  %s",int(race.time),g.rt?"RT":"RASTER"),2.02f,mint);
        return;
    }
    if(!info.pause&&!race.finished){
        if(info.event)leaderboard(p,*info.event);
        else {
            p.rect(36,34,350,95,dark,10);p.rect(36,34,5,95,mint,10);
            p.text(63,51,"LAP",2.05f,mint);
            p.text(56,81,fmt("%d/2",race.lap),4.05f,white,false,.11f);
            p.text(155,50,timeText(race.time),3.7f,white,false,.11f);
            p.text(153,94,"BEST",2.1f,dim);
            p.text(219,94,race.record?timeText(race.record):"--:--.---",2.1f,mint);
            if(race.penalty>0){p.rect(34,136,183,32,dark);p.text(47,145,fmt("PENALTY +%.0f S",race.penalty),2,orange);}
        }
        p.map(t,c,info.event,info.debug);
        float x=w-336,y=h-180;
        p.rect(x,y,296,144,dark,17);
        p.rect(x+11,y+107,277,2,0x55ffffff);
        int speed=std::min(999,int(c.speed()*3.6f+.5f));
        for(int i=0;i<3;i++){
            int div=i==0?100:i==1?10:1;
            p.digit(x+32+i*51,y+19,speed/div%10,1,(speed>=div||i==2)?white:0x35ffffff);
        }
        p.text(x+193,y+74,"KM/H",2,dim);
        p.rect(x+243,y+20,43,70,mint,8);
        p.text(x+267,y+40,c.gear<0?"R":std::to_string(c.gear),4.2f,ink,true,.1f);
        for(int i=0;i<33;i++){
            auto tint=i>=28?red:mint;
            p.rect(x+14+8.31f*i,y+116,6.51f,13,i<c.rpm*33/7800?tint:(tint&0xffffff)|0x44'000000,3);
        }
        if(help){
            p.rect(w-454,34,416,147,dark);
            p.text(w-431,49,"ASTRA  /  COSTA SOL",2.4f,mint,false,.1f);
            p.controls(w-431,80);
        }
        if(!g.warning.empty()&&race.total<3.) {
            p.rect(w-544,190,506,64,dark);
            p.text(w-527,201,"RT UNAVAILABLE  /  USING RASTER",2.1f,orange);
            p.text(w-527,229,g.warning,1.93f,white);
        }
        if(race.countdown>-.85){
            std::string number=race.countdown>0?std::to_string(int(ceil(race.countdown))):"GO";
            p.rect(m-53,22,97,77,dark,9);
            p.text(m-3,38,number,6.3f,race.countdown>0?white:mint,true,.12f);
            for(int i=0;i<3;i++)p.rect(m-53+i*33,102,30,6,i<3-race.countdown?mint:ink,1);
        }
        if(!race.valid||race.wrongWay||info.penaltyFlash>0||info.blocked>0){
            p.rect(m-256,154,512,47,dark);
            const char* cause=race.fault==Race::Fault::Cut?"COURSE CUT  /  R TO RECOVER":
                race.fault==Race::Fault::Backward?"REVERSE PASS  /  R TO RECOVER":"MISSED GATE  /  R TO RECOVER";
            p.text(m,169,info.blocked>0?"TRAFFIC NEARBY  /  RETRY R SHORTLY":!race.valid?cause:
                race.wrongWay?"WRONG WAY  /  TURN BACK OR PRESS R":"RECOVERY  +3 S",2.19f,orange,true);
        }else if(race.lap==2 && race.time<4.){
            p.rect(m-167,40,328,48,dark,7);
            p.text(m,55,"LAP 01   "+timeText(race.laps[0]),2.7f,mint,true);
        }
        if(info.debug)diagnostics(p,race,info);
    }else{
        p.rect(0,0,w,h,0x870e0903);
        if(info.pause) pauseMenu(p,info);
        else if(info.event) raceResults(p,*info.event);
        else{
            float y=h*.5f-238;
            p.rect(m-276,y,552,476,0xf21e130a);
            p.rect(m-276,y,552,5,mint);
            p.text(m,y+33,"ASTRA    /    COSTA SOL",2.25f,mint,true,.12f);
            p.text(m,y+84,"FINISH",6.4f,white,true,.15f);
            p.text(m,y+156,timeText(race.total),5,mint,true,.09f);
            const char* title[]={"LAP 01","LAP 02","BEST LAP","RECORD"};
            double times[]={race.laps[0],race.laps[1],race.best,race.record};
            for(int i=0;i<4;i++){
                p.text(m-184,y+228+i*40,title[i],2.65f,dim);
                p.text(m+39,y+228+i*40,timeText(times[i]),2.65f,i==3?mint:white);
            }
            p.text(m,y+420,"ENTER  /  RACE AGAIN",2.65f,mint,true);
        }
    }
}
}
