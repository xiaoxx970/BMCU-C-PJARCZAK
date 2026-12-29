// Host simulation: g++ -std=c++11 -O2 -Isrc test/slip_assist_sim.cpp -o /tmp/sim && /tmp/sim
// Simplified model; it checks the decision logic, not real motor/filament forces.
#include "slip_assist.h"
#include <cstdio>
#include <functional>
#include <initializer_list>
struct R { bool jam=false; double jam_t=0, starved=0, gear=0, minpct=100; int assists=0; bool silent=false; };
// target/band follow the P1S on_use settings; stroke = buffer mm for 100 pct
static bool worm=false; // self-locking gearbox: gripped filament moves only with the gear
static R run(bool rescue, double secs, std::function<double(double)> flow, double ground_mm,
             bool blocked, double vfull, double stroke, uint32_t t0, double noise=0)
{
    R r; SlipAssist s; double pct=54, gear=0, fil=0, hard=0; bool latch=false, was=false; unsigned rnd=1;
    for (long i=0;i<secs*1000;i++) {
        const uint32_t now=t0+(uint32_t)i; const double dt=.001;
        rnd=rnd*1103515245u+12345u; double mp=pct+noise*(((rnd>>16)&1023)/511.5-1);
        double pwm=0; bool coast=false; const double lo=53.8;
        if (mp<lo) { double k=520/(lo-50); pwm=mp>=50?380+(lo-mp)*k:900; if(pwm>900)pwm=900; if(pwm<420)pwm=420; }
        else if (mp>65) pwm=-600;
        const uint32_t fed=(uint32_t)(int32_t)(gear/SlipAssist::MM_PER_COUNT)+4294960000u;
        if (rescue) {
            SlipAssist::Action a=SlipAssist::NORMAL;
            if (s.active()) a=s.assist(now,(float)dt,(float)mp,53.f,fed);
            if (a==SlipAssist::NORMAL && !s.active()) a=s.watch(now,(float)mp,pwm>800,fed);
            if (a==SlipAssist::COAST){pwm=0;coast=true;} if(a==SlipAssist::PUSH)pwm=s.pwm();
            if (a==SlipAssist::JAM){r.jam=true;r.jam_t=i*dt;break;}
            if (s.active()&&!was) r.assists++;
            was=s.active();
        } else {
            if (latch) pwm=0;
            else if (mp<40){r.jam=true;r.jam_t=i*dt;break;}
            else { hard=pwm>800?hard+dt:0; if(hard>=20){latch=true;r.silent=true;pwm=0;} }
        }
        double vg=blocked?0:pwm/1000*vfull; if(pwm>0&&pwm<350)vg=0;
        const bool grip=fil<100||fil>=100+ground_mm;
        double vf=blocked?0:(grip?vg:0);
        // extruder drags filament through a released gear once the buffer is pulled down
        const double e=flow(i*dt);
        const double free_pct = (worm||coast||pwm>0) ? 44 : 20;   // brake needs far more force
        if(!blocked && vf<e && pct<free_pct && !(worm&&grip)){ vf=e; if(grip&&vg<e) vg=e; }
        gear+=vg*dt; fil+=vf*dt; r.gear=gear;
        double eff=e; if(pct<=5&&vf<e){eff=vf; r.starved+=dt;}
        pct+=(vf-eff)*dt/stroke*100; if(pct>100)pct=100; if(pct<0)pct=0; if(pct<r.minpct)r.minpct=pct;
    }
    return r;
}
static int bad=0;
static void row(const char*n,const R&r,bool ok){ if(!ok)bad++; printf("%-44s %-4s jam=%d@%.1fs assists=%d minpct=%.0f starved=%.1fs gear=%.0fmm%s%s\n",n,ok?"ok":"FAIL",r.jam,r.jam_t,r.assists,r.minpct,r.starved,r.gear,r.silent?" SILENT":"",worm?" worm":""); }
int main(){
    char n[96];
    for(bool w:{false,true}) for(double vf:{40.,90.,150.}) for(double st:{6.,12.}) for(uint32_t t0:{1000u,4294960000u}) {
        worm=w;
        for(double q:{1.,4.,12.}) { R r=run(true,120,[=](double){return q;},0,false,vf,st,t0,.3);
            snprintf(n,96,"good grip %.0fmm/s motor%.0f stroke%.0f",q,vf,st); row(n,r,!r.jam&&r.assists==0); }
        R p=run(true,120,[](double t){return ((long)t%20)<8?12.:2.;},0,false,vf,st,t0,.3);
        snprintf(n,96,"flush bursts motor%.0f stroke%.0f",vf,st); row(n,p,!p.jam&&p.assists==0);
        for(double q:{.3,1.,3.,8.,12.}) for(double gm:{4.,8.}) { R g=run(true,600,[=](double){return q;},gm,false,vf,st,t0,.3);
            snprintf(n,96,"ground %.0fmm at %.1fmm/s motor%.0f stroke%.0f",gm,q,vf,st); row(n,g,!g.jam&&g.starved==0&&(g.assists>0||vf<90)); }
        R b=run(true,300,[](double){return 3.;},0,true,vf,st,t0,.3);
        snprintf(n,96,"spool blocked motor%.0f stroke%.0f",vf,st); row(n,b,b.jam&&b.jam_t<30&&b.starved<3);
        R l=run(true,300,[](double){return 3.;},1e9,false,vf,st,t0,.3);
        snprintf(n,96,"never grips again motor%.0f stroke%.0f",vf,st); row(n,l,l.jam);
    }
    puts("-- old logic, for comparison --"); worm=true;
    row("ground 8mm",run(false,300,[](double){return 3.;},8,false,90,12,0),true);
    row("ground 60mm",run(false,300,[](double){return 1.;},60,false,90,12,0),true);
    row("ground 8mm, slow flow",run(false,300,[](double){return .02;},8,false,90,12,0),true);
    printf("failures: %d\n",bad); return bad!=0; }
