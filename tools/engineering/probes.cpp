// R3 observations and a reverse-direction regression for the R4 stillness gate.
// Host observations only. Mark hazardous states in the engineering report.
#include "MomentumCore.h"
#include <cstdio>
#include <initializer_list>
#include <cmath>
#include <cstring>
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
        auto sample = [&](){ z.theta=wrapPi(float(pi+std::round(d/Q)*Q)); };
        auto integrate = [&](double a){
            w+=dt*(-.119476*std::sin(d)+.012179*a*std::cos(d)-.0015*std::tanh(w/.01))/.00143089;
            d+=dt*w;
        };
        sample();
        if (!h.start(z,.35,&why)) {
            std::fprintf(stderr,"HOME start refused: %s\n",why);
            return 1;
        }
        // Round 4 waits for stillness. Let the residual swing decay before initiating motion.
        Homing::Op op=Homing::Op::NONE;
        for(int frame=0;frame<8000 && op==Homing::Op::NONE;frame++){
            for(int i=0;i<200;i++) integrate(0);
            sample();
            op=h.update(z,false,false,.002f);
        }
        if(op!=Homing::Op::DIR_TEST){
            std::fprintf(stderr,"initial %+d deg: direction test never started\n",init);
            return 1;
        }
        op=Homing::Op::NONE;
        for(int i=0;i<30000 && op==Homing::Op::NONE;i++){
            double t=i*dt;
            integrate(t<.1/3?3:t<.04?0:t<.04+.1/3?-3:0);
            if((i+1)%200==0){
                sample();
                op=h.update(z,t<.074,false,.002f);
            }
        }
        const bool refused=op==Homing::Op::FAIL &&
                           std::strstr(h.failReason(),"towards +X")!=nullptr;
        std::printf("actual +X, initial %+d deg: %s\n",init,refused?"refused":op==Homing::Op::SEEK?"SEEK":"inconclusive");
        if(!refused) return 1;
    }
}
