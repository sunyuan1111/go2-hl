#pragma once
#include <cmath>
#include <algorithm>
using std::clamp;
struct Params {
    double hz=2.3, duty=.56, height=.285, lift=.068, reach=.083, trim=-.018,
           kp=65,kd=2.2, spread=.04, turn=.13, rollgain=.07, phaseShift=0, catchGain=0, widen=0, crouch=0;
};
struct Command { double q[12]; };
struct Policy {
    Params p;
    double yaw0=0, alert=0;
    Command step(double t,const double *quat,const double *gyro,
                 double drive=-1,double heading=0) {
        double w=quat[0], x=quat[1], y=quat[2], z=quat[3];
        double yaw=atan2(2*(w*z+x*y),1-2*(y*y+z*z));
        if(t==0) yaw0=yaw;
        double yawError=remainder(yaw-yaw0-heading,2*M_PI);
        double roll=atan2(2*(w*x+y*z),1-2*(x*x+y*y));
        // Five seconds at full amplitude, with a quarter-second ramp at both ends.
        double amp=drive>=0?clamp(drive,0.,1.):clamp(std::min((t-1)*4,(6.5-t)*4),0.,1.);
        // Predict lateral loss of balance. Decay slowly so the following
        // support pair is still braced after the impulse has ended.
        double lean=roll+.085*gyro[0];
        alert=std::max(.993*alert,clamp((std::abs(lean)-.06)*4.,0.,1.));
        Command out{};
        for(int leg=0; leg<4; ++leg){
            int side=leg%2 ? -1:1;
            double u=(t-1)*p.hz+(leg==0 || leg==3?0:.5);
            u-=floor(u);
            bool stance=u<p.duty;
            double s=stance ? u/p.duty : (u-p.duty)/(1-p.duty);
            double v=u+p.phaseShift; v-=floor(v);
            double arc=v<p.duty?0:pow(sin(M_PI*(v-p.duty)/(1-p.duty)),2);
            double step=p.reach+side*clamp(p.turn*(yawError+.065*gyro[2]),-.048,.048);
            double dx=p.trim+amp*step*(stance?1-2*s:-cos(M_PI*s));
            double h=p.height-p.crouch*alert-amp*p.lift*arc-side*p.rollgain*clamp(roll+.04*gyro[0],-.3,.3);
            double knee=-2*acos(clamp(hypot(h,dx)/.426,.2,.995));
            // Reach into the fall mainly with the unloaded leg.
            out.q[3*leg]=side*(p.spread+alert*p.widen)
                -clamp(lean*p.catchGain,-.38,.38)*(.15+.85*arc);
            out.q[3*leg+1]=-atan2(dx,h)-.5*knee;
            out.q[3*leg+2]=knee;
        }
        double a=clamp(t/.55,0.,1.);
        for(int j=0;j<12;j++)out.q[j]=a*out.q[j]+(1-a)*(j%3==0?0:j%3==1?.9:-1.8);
        return out;
    }
};
