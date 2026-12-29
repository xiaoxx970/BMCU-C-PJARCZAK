// Host simulation: g++ -std=c++11 -O2 -Isrc test/feed_guard_sim.cpp -o /tmp/feed && /tmp/feed
// Simplified model of loading with the soft profile; checks logic, not real forces.
#include "feed_guard.h"
#include <cstdio>
#include <initializer_list>
struct R { double arrive=-1, latch=-1, slipped=0, minhold=100, end=0; bool guard=false; };
// The tip runs `free_mm` at buffer level `fric`, then hits the extruder. The gear
// slips while the buffer is at/above `slip`. The extruder draws `draw` mm/s in hold.
static R run(bool on,double free_mm,double fric,double slip,double stroke,double draw,uint32_t base,double secs=12,double holdslip=0){
    R r; FeedGuard g; double pct=50,gear=0,fil=0,v=0; bool latch=false; unsigned rnd=1;
    for(long i=0;i<secs*1000;i++){ const double dt=.001,t=i*dt;
        rnd=rnd*1103515245u+12345u; const double mp=pct+.3*(((rnd>>16)&1023)/511.5-1);
        const uint32_t fed=base+(uint32_t)(int32_t)(gear/FeedGuard::MM_PER_COUNT);
        double want;
        if(!latch&&mp>=75){latch=true;r.latch=t;if(holdslip>0){pct=slip=holdslip;}}
        if(!latch){ want=t<.3?10+50*t/.3:60; if(on&&g.feed(mp,fed)&&want>20)want=20; }
        else { double p=mp>=74.7?0:mp<=55?1000:480+(74.7-mp)*520/19.7;
            if(on){ if(p<=0)g.hold_idle(); else if(g.hold(mp,fed))p=0; }
            want=p*.09; if(pct<r.minhold)r.minhold=pct; }
        v+=(want-v)*dt/.03; if(want==0)v=0;
        gear+=v*dt; const bool arrived=fil>=free_mm;
        const bool slips=pct>=slip; const double vf=slips?0:v; if(slips)r.slipped+=v*dt;
        if(!arrived){ // compress up to the friction level, then travel
            if(pct<fric)pct+=vf*dt/stroke*100; else fil+=vf*dt; if(fil>=free_mm)r.arrive=t; }
        else { const double e=latch?draw:0; pct+=(vf-e)*dt/stroke*100; }
        if(slips)pct-=.3*dt/stroke*100; // relaxes a little
        if(pct>100)pct=100;
        if(pct<0)pct=0;
        r.guard|=g.active(); }
    r.end=pct; return r; }
static int bad=0;
static void row(const char*n,const R&r,bool ok){ if(!ok)bad++; printf("%-46s %-4s arrive=%.1fs latch=%.1fs slipped=%.0fmm guard=%d minhold=%.0f end=%.0f\n",n,ok?"ok":"FAIL",r.arrive,r.latch,r.slipped,r.guard,r.minhold,r.end); }
int main(){ char n[96];
  for(double st:{6.,12.}) for(uint32_t b:{0u,4294966000u}) {
    for(double L:{95.,500.}) for(double f:{50.,57.}) { R r=run(true,L,f,101,st,0,b);
        snprintf(n,96,"no slip, tube %.0fmm level %.0f stroke %.0f",L,f,st); row(n,r,r.latch>0&&!r.guard&&r.slipped==0); }
    for(double s:{60.,64.,68.,73.}) { R o=run(false,95,50,s,st,0,b),r=run(true,95,50,s,st,0,b);
        snprintf(n,96,"slips at %.0f, stroke %.0f, old",s,st); row(n,o,true);
        snprintf(n,96,"slips at %.0f, stroke %.0f, new",s,st); row(n,r,r.arrive>0&&r.guard&&r.slipped<o.slipped*.45); }
    { R o=run(false,500,65,101,st,0,b,60),r=run(true,500,65,101,st,0,b,60);
      snprintf(n,96,"friction level 65, 500mm, stroke %.0f, old",st); row(n,o,true);
      snprintf(n,96,"friction level 65, 500mm, stroke %.0f, new",st); row(n,r,r.arrive>0&&r.latch>0); }
    for(double h:{64.,70.}) { R o=run(false,95,50,101,st,0,b,12,h),r=run(true,95,50,101,st,0,b,12,h);
        snprintf(n,96,"slips in hold at %.0f, stroke %.0f, old",h,st); row(n,o,true);
        snprintf(n,96,"slips in hold at %.0f, stroke %.0f, new",h,st); row(n,r,r.guard&&r.slipped<o.slipped*.1&&r.end>58); }
    for(double d:{2.,8.,20.}) { R r=run(true,95,50,101,st,d,b,60);
        snprintf(n,96,"extruder draws %.0fmm/s in hold, stroke %.0f",d,st); row(n,r,r.minhold>54); }
  }
  printf("failures: %d\n",bad); return bad!=0; }
