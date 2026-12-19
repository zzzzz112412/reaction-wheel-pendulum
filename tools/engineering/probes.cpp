// Review reproducer for c87a7cc. Link against the unchanged MomentumCore.cpp.
// Host observations only. Mark hazardous states in the engineering report.
#include "MomentumCore.h"
#include <cstdio>
#include <initializer_list>
#include <cmath>
using namespace mc;
static Measurement ok(){
    Measurement z;
    z.theta = 3.14159265f;
    z.pivotOk = z.zeroValid = z.focReady = z.wheelOk = true;
    return z;
}
int main(){
    const char* why="";
    {
        Controller c; AutoStart a; Measurement z=ok();
        c.confirmUnwound(z,&why);
        c.request(Request::SWING,z,&why);
        z.theta=0; c.step(z); z.theta=1; c.step(z);
        a.loop=true; a.arm(); a.update(c,z,.002f);
        z.theta=3.14159265f;
        for(int i=0;i<1100;i++){
            z.plusOk = i>=100;
            c.step(z);
            if(i==99) std::printf("while open: fault=%s permitLost=%d armed=%d\n",c.fault(),c.permitLost(),a.armed());
            a.update(c,z,.002f);
        }
        std::printf("restored without a new GO: %s\n",stateName(c.state()));
    }
    {
        Controller c; Measurement z=ok();
        z.zeroValid=false;z.theta=0;z.thetaDot=2;
        std::printf("UNWOUND without ZERO, 2 rad/s: %d\n",c.confirmUnwound(z,&why));
        z=ok();c.step(z);z.dt=.5f;c.step(z);
        std::printf("known after 500ms interval, both samples valid: %d\n",c.turnsKnown());
    }
    {
        Controller c; Measurement z=ok();
        c.request(Request::HOME_START,z,&why); c.request(Request::HOME_DONE,z,&why);
        c.request(Request::JOG,z,&why);z.dt=.012f;c.step(z);
        std::printf("A jog late: %s homed=%d\n",c.fault(),c.homed());
    }
    {
        Controller c; Measurement z=ok(); c.setMode(Mode::B_CART,z,&why);
        c.setPulseVolt(2);c.confirmUnwound(z,&why);
        c.request(Request::PULSE,z,&why); z.wheelOk=false;
        Command u=c.step(z);
        std::printf("B pulse with wheel sensor lost: %s wheelEnable=%d\n",stateName(c.state()),u.wheelEnable);
    }
    {
        Controller c; Measurement z=ok(); Homing h;
        c.request(Request::HOME_START,z,&why);
        h.start(z,c.limits.hangRate,&why);
        for(int i=0;i<10000;i++){c.step(z);h.update(z,true,false,.002f);}
        std::printf("DIR_TEST running continuously after 20s: busy=%d\n",h.busy());
    }
    for(int init: {0,3,4}){
        Homing h;Measurement z=ok();
        constexpr double pi=3.14159265359,Q=pi/2048,dt=.00001;
        double d=init*pi/180,w=0;
        z.theta=pi+std::round(d/Q)*Q;
        if (!h.start(z,.35,&why)) { std::printf("actual +X, initial %+d deg: start refused\n",init); continue; }
        h.update(z,false,false,z.dt);
        Homing::Op op=Homing::Op::NONE;
        for(int i=0;i<21000 && op==Homing::Op::NONE;i++){
            double t=i*dt;
            double a=t<.1/3?3:t<.04?0:t<.04+.1/3?-3:0;
            w+=dt*(-.119476*std::sin(d)+.012179*a*std::cos(d)-.0015*std::tanh(w/.01))/.00143089;
            d+=dt*w;
            if((i+1)%200==0){
                z.theta=pi+std::round(d/Q)*Q;
                op=h.update(z,t<.074,false,z.dt);
            }
        }
        std::printf("actual +X, initial %+d deg: %s\n",init,op==Homing::Op::SEEK?"SEEK":op==Homing::Op::FAIL?"refused":"inconclusive");
    }
}
