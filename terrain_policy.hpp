#pragma once
#include "policy.hpp"
#include "reflexes.hpp"
#include "selected.hpp"

// The controller never receives a course index, a world pose or contact truth.
struct TerrainPolicy : Policy {
    double filteredPitch=0, previous[12]={};
    Reflexes reflexes;
    static double smooth(double s) {
        s=clamp(s,0.,1.);
        return s*s*(3-2*s);
    }
    Command control(int version,double t,const double *quat,const double *gyro,
                    const double *q,const double *dq) {
        Command out=step(t,quat,gyro);
        if(version==0)return out;
        double pitch=asin(clamp(2*(quat[0]*quat[2]-quat[3]*quat[1]),-1.,1.));
        filteredPitch+=.045*(pitch-filteredPitch);
        double ahead=filteredPitch+.07*gyro[1];
        double amp=clamp(std::min((t-1)*4,(6.5-t)*4),0.,1.);
        // v4 keeps the old lift pattern for a matched clearance ablation.
        // v5 compiles the selected code paths with a constant mask.
        if(version==4 || version==5)
            return reflexes.act(selectedVersion-100,p,t,amp,out,filteredPitch,gyro,q,previous,version==4);
        if(version>=100)return reflexes.act(version-100,p,t,amp,out,filteredPitch,gyro,q,previous);
        for(int leg=0;leg<4;leg++){
            int j=3*leg;
            double a=out.q[j+1],b=out.q[j+2];
            double dx=-.213*(sin(a)+sin(a+b));
            double h=.213*(cos(a)+cos(a+b));
            double phase=(t-1)*p.hz+((leg==0||leg==3)?0:.5);
            phase-=floor(phase);
            // v1: shift the support point under the projected falling mass.
            dx+=amp*clamp(.30*ahead,-.055,.105);
            if(version>=2){
                // v2: retract, clear the edge before forward swing, then plant.
                double s=(phase-p.duty)/(1-p.duty);
                double lift=smooth((s+.16)/.38)*smooth((1.08-s)/.33);
                double old=phase+p.phaseShift; old-=floor(old);
                if(old>=p.duty)h+=amp*p.lift*pow(sin(M_PI*(old-p.duty)/(1-p.duty)),2);
                h-=amp*.111*lift;
            }
            double knee=-2*acos(clamp(hypot(h,dx)/.426,.235,.99));
            out.q[j+1]=-atan2(dx,h)-knee*.5;
            out.q[j+2]=knee;
            if(version>=3){
                // v3: bounded target lead compensates for PD lag on fast swings.
                for(int k=j+1;k<=j+2;k++){
                    double target=out.q[k];
                    if(t>0)out.q[k]+=amp*clamp(.022*(target-previous[k])/.002,-.29,.29);
                    previous[k]=target;
                }
            }
        }
        return out;
    }
};
