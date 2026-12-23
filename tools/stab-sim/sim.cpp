// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0
// Copyright (c) 2026 OK2MTW
// Closed-loop flight scenarios: a simplified airplane (lift with stall, gravity,
// motor, moments; 0.8 kg, 1.2 m span) flown by the REAL firmware/attitude.c and
// firmware/stab.c. Shows how the stabilizer reacts; the numbers are not those of
// any particular model. Build and run: sh tools/stab-sim/run.sh [scenario] [options]
extern "C" {
#include "../../firmware/attitude.h"
#include "../../firmware/stab.h"
#include "../../firmware/settings.h"
#include "../../firmware/crsf.h"
}
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <random>
#include <functional>

extern "C" { settings_t cfg; volatile uint16_t crsf_ch_us[16]; }
static const double D2R = 0.017453292519943, R2D = 57.29577951308;
static double clampd(double v, double a, double b) { return v < a ? a : v > b ? b : v; }

struct Plane { // FRD body, NED world
    double q[4] = {1,0,0,0}, v[3] = {13,0,0}, w[3] = {0,0,0}, h = 50; // v in body axes
    double f[3] = {0,0,-1}; // specific force [g]
    void euler(double r, double p, double y) {
        double cr=cos(r/2),sr=sin(r/2),cp=cos(p/2),sp=sin(p/2),cy=cos(y/2),sy=sin(y/2);
        q[0]=cr*cp*cy+sr*sp*sy; q[1]=sr*cp*cy-cr*sp*sy; q[2]=cr*sp*cy+sr*cp*sy; q[3]=cr*cp*sy-sr*sp*cy; }
    double roll() const { return atan2(2*(q[0]*q[1]+q[2]*q[3]),1-2*(q[1]*q[1]+q[2]*q[2]))*R2D; }
    double pitch() const { return asin(clampd(2*(q[0]*q[2]-q[3]*q[1]),-1,1))*R2D; }
    void down(double d[3]) const { d[0]=2*(q[1]*q[3]-q[0]*q[2]); d[1]=2*(q[0]*q[1]+q[2]*q[3]); d[2]=q[0]*q[0]-q[1]*q[1]-q[2]*q[2]+q[3]*q[3]; }
    double speed() const { return sqrt(v[0]*v[0]+v[1]*v[1]+v[2]*v[2]); }
    double alpha() const { return atan2(v[2], v[0]); }
    void step(double ail, double ele, double rud, double thr, double dt, bool held, double spinMom, double rollMom) {
        const double m=0.8,S=0.25,b=1.2,c=0.21,Ix=0.02,Iy=0.025,Iz=0.04;
        double V=speed()+1e-3, a=alpha(), be=asin(clampd(v[1]/V,-1,1)), qb=0.5*1.225*V*V;
        double as=14*D2R, CL;
        double lin=0.2+5*a;
        if (a>as) { double x=clampd((a-as)/(8*D2R),0,1); CL=(0.2+5*as)*(1-x)+x*0.9*sin(2*a); }
        else if (a<-as) { double x=clampd((-a-as)/(8*D2R),0,1); CL=(0.2-5*as)*(1-x)+x*0.9*sin(2*a); }
        else CL=lin;
        double sa=sin(a); double CD=0.04+0.06*CL*CL+(fabs(a)>as?1.2*sa*sa:0);
        double L=qb*S*CL, D=qb*S*CD, Y=-0.4*qb*S*be, T=6*thr*clampd(1-V/30,0,1);
        double F[3]={T-D*cos(a)+L*sin(a), Y, -D*sin(a)-L*cos(a)};
        double d[3]; down(d);
        bool st=fabs(a)>as;
        double eff=st?0.35:1; // stalled wing: ailerons weak
        double ph=w[0]*b/(2*V), qh=w[1]*c/(2*V), rh=w[2]*b/(2*V);
        ph=clampd(ph,-1,1); qh=clampd(qh,-1,1); rh=clampd(rh,-1,1);
        double Cl=0.12*eff*ail-(st?-0.10:0.45)*ph-0.05*be+0.10*rh;
        double Cm=-0.8*(a-1.1*D2R)+0.30*ele-12*qh;
        double Cn=0.08*be-0.12*rh+0.04*rud-(st?0.06*ail:0.004*ail);
        double M[3]={qb*S*b*Cl+rollMom, qb*S*c*Cm, qb*S*b*Cn+spinMom};
        double dw[3]={(M[0]-(Iz-Iy)*w[1]*w[2])/Ix,(M[1]-(Ix-Iz)*w[0]*w[2])/Iy,(M[2]-(Iy-Ix)*w[0]*w[1])/Iz};
        if (held) return;
        for(int i=0;i<3;i++) f[i]=F[i]/m/9.81;
        double dv[3]={F[0]/m+9.81*d[0]-(w[1]*v[2]-w[2]*v[1]),F[1]/m+9.81*d[1]-(w[2]*v[0]-w[0]*v[2]),F[2]/m+9.81*d[2]-(w[0]*v[1]-w[1]*v[0])};
        for(int i=0;i<3;i++){v[i]+=dv[i]*dt; w[i]+=dw[i]*dt;}
        rot(dt); h-=(v[0]*d[0]+v[1]*d[1]+v[2]*d[2])*dt;
    }
    void rot(double dt){ double h2=dt/2,a=q[0],b=q[1],c=q[2],d=q[3];
        q[0]+=h2*(-b*w[0]-c*w[1]-d*w[2]);q[1]+=h2*(a*w[0]+c*w[2]-d*w[1]);q[2]+=h2*(a*w[1]-b*w[2]+d*w[0]);q[3]+=h2*(a*w[2]+b*w[1]-c*w[0]);
        double n=sqrt(q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3]);for(int i=0;i<4;i++)q[i]/=n; }
};
enum { OFF=0, LVL=2, STB=1, RESC=3, NOLINK=4 };
struct In { double ail=0,ele=0,rud=0,thr=-100; int mode=LVL; bool armed=true, held=false, imu=true; double spin=0, rollMom=0, ha=0; };
static double g_scale=1.015; static int g_gain=40;
typedef std::function<void(double,const Plane&,In&)> Sc;

static void run(const char*name,double T,double tick,const Plane&p0,Sc sc){
    static uint32_t base=1000; base+=30000; Plane p=p0; std::mt19937 rng(1); std::normal_distribution<double> n(0,1);
    memset(&cfg,0,sizeof cfg); cfg.acc_valid=1; cfg.ch_mode=7; cfg.ch_rescue=8; cfg.ch_arm=5; cfg.lim[0]=45; cfg.lim[1]=30; cfg.resc_pitch=-3; cfg.resc_thr=40;
    for(int i=0;i<3;i++){cfg.stick[i][0]=988;cfg.stick[i][1]=1500;cfg.stick[i][2]=2012;cfg.g_stab[i]=g_gain;cfg.prio[i]=50;} cfg.g_lvl[0]=cfg.g_lvl[1]=g_gain;
    att_reset(); double out[4]={0,0,0,-100}, maxE=0,minH=1e9,maxN=0,rel=0; uint32_t good=base; bool ground=false;
    printf("\n### %s\n    t mode |   roll  pitch | est. r     p | V    height alpha n[g] |  ail  ele(up)  rud  thr | unc launch spin\n",name);
    for(int k=-4000;k*0.002<T;k++){ double t=k*0.002; In in; uint32_t ms=base+8000+k*2; bool pre=k<0;
        if(pre){in.armed=false;in.held=true;in.mode=OFF;} else sc(t,p,in);
        for(int j=0;j<2;j++){ if(in.held){double d[3];p.down(d);for(int i=0;i<3;i++){p.w[i]=0;p.f[i]=-d[i];}p.f[0]+=in.ha;p.v[0]=clampd(p.v[0]+in.ha*9.81*0.001,0,40);}
            else p.step(out[0]/100,out[1]/100,out[2]/100,(out[3]+100)/200,0.001,false,in.spin,in.rollMom); }
        double vib=out[3]>-95?0.08:0, W[3]={p.w[0],-p.w[1],-p.w[2]}, A[3]={p.f[0],-p.f[1],-p.f[2]};
        auto s16=[](double v){return (int16_t)clampd(floor(v+0.5),-32768,32767);};
        mpu_raw_t r; int16_t *ra[3]={&r.ax,&r.ay,&r.az},*rg[3]={&r.gx,&r.gy,&r.gz};
        for(int i=0;i<3;i++){*ra[i]=s16((A[i]+0.02*n(rng)+vib*sin(t*230+i))*4096);*rg[i]=s16((W[i]*R2D*g_scale+(k>-3000?0.1:0)+0.15*n(rng))*16.4);}
        if(in.imu){ if(ms-good>20)att_gap(ms-good); good=ms; att_update(&r,2000); }
        auto us=[](double v){return (uint16_t)(1500+v*5.12);};
        for(int i=0;i<16;i++)crsf_ch_us[i]=1500;
        crsf_ch_us[0]=us(in.ail);crsf_ch_us[1]=us(-in.ele);crsf_ch_us[2]=us(in.thr);crsf_ch_us[3]=us(in.rud);   // CH2 + = nose down
        crsf_ch_us[6]=in.mode==OFF?1000:in.mode==STB?2000:1500; crsf_ch_us[7]=in.mode==RESC?2000:1000;
        bool link=in.mode!=NOLINK;
        for(int j=0;j<2;j++){ stab_run(link,ms-good<100&&att.cal_done,in.armed&&link,ms+j); att_set_ctrl(in.armed||st.thr_us>988,st.thr_us); }
        double cmd[4]={st.d[0]/5.12,-st.d[1]/5.12,st.d[2]/5.12,(st.thr_us-1500)/5.12};
        for(int i=0;i<4;i++)out[i]+=clampd(cmd[i]-out[i],-0.9,0.9);
        if(pre)continue;
        double d[3];p.down(d); double gn=sqrt((double)att.g[0]*att.g[0]+(double)att.g[1]*att.g[1]+(double)att.g[2]*att.g[2]);
        double er=acos(clampd((-d[0]*att.g[0]+d[1]*att.g[1]+d[2]*att.g[2])/gn,-1,1))*R2D;
        if(er>maxE)maxE=er; if(p.h<minH)minH=p.h; if(!in.held&&fabs(p.f[2])>maxN)maxN=fabs(p.f[2]);
        if(t>=rel){rel+=tick;const char*mn[]={"OFF","STAB","LEVEL","RESC","NOLNK"};printf("%5.1f %5s | %6.0f %6.0f | %6.0f %6.0f | %4.1f %6.1f %5.0f %5.1f | %4.0f %6.0f %6.0f %5.0f | %3.0f %4d %d\n",t,mn[in.mode],p.roll(),p.pitch(),att.roll/1e5,att.pitch/1e5,p.speed(),p.h,p.alpha()*R2D,-p.f[2],out[0],out[1],out[2],out[3],att.unc[1]/1e6,st.launch,st.spin);}
        if(p.h<0&&!in.held){printf("%5.1f GROUND roll %.0f pitch %.0f V %.1f sink %.1f\n",t,p.roll(),p.pitch(),p.speed(),p.v[0]*d[0]+p.v[1]*d[1]+p.v[2]*d[2]);ground=true;break;}
    }
    printf("   => %smax attitude error %.1f deg, min height %.1f m, max |n| %.1f g\n",ground?"GROUND, ":"",maxE,minH,maxN);
}
int main(int argc,char**argv){
    const char*only=0;for(int i=1;i<argc;i++){if(!strcmp(argv[i],"--scale"))g_scale=atof(argv[++i]);else if(!strcmp(argv[i],"--gain"))g_gain=atoi(argv[++i]);else only=argv[i];}
    auto want=[&](const char*id){return !only||!strcmp(only,id);};
    Plane fly,hand;hand.v[0]=0;hand.h=1.8;
    auto thr=[](int mode,double acc,double tq,double ele){return [=](double t,const Plane&,In&i){i.mode=mode;i.armed=t>1;i.thr=t>2?90:-100;if(t<3.3){i.held=true;if(t>3)i.ha=acc;}else{i.rollMom=tq;i.ele=ele;}};};
    if(want("1"))run("1 hand launch, Leveling, hands off",12,0.5,hand,thr(LVL,3.0,0,0));
    if(want("1b"))run("1b weak launch 6 m/s, Leveling",12,0.5,hand,thr(LVL,2.0,0,0));
    if(want("1c"))run("1c launch with motor torque, Leveling",12,0.5,hand,thr(LVL,3.0,-0.12,0));
    if(want("1d"))run("1d launch, Stabilization",12,0.5,hand,thr(STB,3.0,0,0));
    if(want("1e"))run("1e launch with motor torque, Stabilization",6,0.5,hand,thr(STB,3.0,-0.12,0));
    Plane dn=hand;dn.euler(0,-10*D2R,0); if(want("1f"))run("1f launch 10 deg nose down, Leveling",12,0.5,dn,thr(LVL,3.0,0,0));
    if(want("3"))run("3 slow launch, 50 % up elevator, Leveling",8,0.5,hand,thr(LVL,2.0,0,50));
    Plane fast=fly;fast.v[0]=20;
    if(want("4"))run("4 loop in Off, then Leveling",9,0.25,fast,[](double t,const Plane&,In&i){i.thr=100;i.mode=t<5.3?OFF:LVL;if(t>1&&t<4.6)i.ele=45;});
    if(want("5"))run("5 full up elevator in Leveling",8,0.25,fast,[](double t,const Plane&,In&i){i.thr=100;if(t>1&&t<5)i.ele=100;});
    if(want("7"))run("7 three rolls in Off, then Leveling",16,1,fast,[](double t,const Plane&p,In&i){static double s=0;if(t<0.01)s=0;s+=p.w[0]*R2D*0.002;i.thr=50;i.mode=t<4.5?OFF:LVL;if(t>1&&s<1040)i.ail=100;});
    Plane inv=fly;inv.euler(178*D2R,-35*D2R,0);inv.h=80;inv.v[0]=16; if(want("9"))run("9 inverted, nose 35 down -> Rescue",8,0.25,inv,[](double,const Plane&,In&i){i.mode=RESC;i.thr=40;});
    Plane dive=fly;dive.euler(0,-75*D2R,0);dive.h=120;dive.v[0]=28; if(want("10"))run("10 dive 75 deg 28 m/s -> Rescue",7,0.25,dive,[](double,const Plane&,In&i){i.mode=RESC;});
    Plane sp=fly;sp.h=150;sp.v[0]=6;
    auto spin=[](int m,double end){return [=](double t,const Plane&,In&i){i.spin=t<end?0.25:0;if(t<4){i.mode=OFF;i.ele=100;i.rud=100;}else i.mode=m;};};
    if(want("11"))run("11 spin -> Rescue",12,0.5,sp,spin(RESC,3)); if(want("11c"))run("11c spin -> link loss",12,0.5,sp,spin(NOLINK,3)); if(want("11d"))run("11d driven spin -> Rescue",12,0.5,sp,spin(RESC,6));
    if(want("13"))run("13 sensor outage 1 s at 30 deg bank, Leveling",8,0.25,fly,[](double t,const Plane&,In&i){i.thr=20;i.ail=t>0.5&&t<1.0?25:0;i.imu=!(t>1.0&&t<2.0);});
    if(want("14"))run("14 60 deg turn, then release, Leveling",16,1,fast,[](double t,const Plane&p,In&i){i.thr=60;if(t>1&&t<9){i.ail=clampd((60-p.roll())*1.2,-80,80);i.ele=25;}});
    if(want("15"))run("15 link loss in a 45 deg turn",10,0.5,fly,[](double t,const Plane&p,In&i){i.thr=60;i.mode=t<3?LVL:NOLINK;if(t>0.5&&t<3){i.ail=clampd((45-p.roll()),-60,60);i.ele=15;}});
    Plane app=fly;app.v[0]=11;app.h=8;app.euler(8*D2R,-4*D2R,0);
    auto land=[](int m){return [m](double t,const Plane&p,In&i){i.mode=m;i.ele=p.h<1.5?clampd((1.5-p.h)*30,0,45):0;i.rollMom=(t>2&&t<2.3)?0.3:0;};};
    if(want("18"))run("18 landing with flare and a gust, Leveling",30,1,app,land(LVL)); if(want("18b"))run("18b the same, Stabilization",30,1,app,land(STB)); if(want("18c"))run("18c the same, Off",30,1,app,land(OFF));
    return 0;
}
