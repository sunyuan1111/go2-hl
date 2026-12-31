#pragma once
// The search selects whole feedback paths, not numeric gains.
// Each bit switches one observation, state update, trajectory or gating rule.
enum Rule {
    Accelerate=1, SmoothPitch=2, ShortenRear=4, Damper=8,
    Uphill=16, WideArc=32, LateSet=64, ForwardPlant=128,
    InhibitRoll=256, DampedYaw=512, SplitLegs=1024, Downhill=2048,
    ToeMemory=4096, InertialLead=8192, Retract=16384, Boost=32768
};
struct Reflexes {
    double snag=0;
    Command act(int mask, const Params& p,double t,double amp,Command cmd,double pitch,
                const double* gyro,const double* q,double *prev,bool oldLift=false){
        double descent=clamp(pitch*6.,0.,1.);
        double climb=clamp(-pitch*6.,0.,1.);
        double block=0;
        for(int leg=0; leg<4; ++leg){
            int j=leg*3;
            bool front=leg<2;
            double u=(t-1)*p.hz+((leg==0||leg==3)?0:.5);
            u-=floor(u);
            double a=cmd.q[j+1],b=cmd.q[j+2];
            double dx=-.213*(sin(a)+sin(a+b));
            double h=.213*(cos(a)+cos(a+b));
            double v=u+p.phaseShift;v-=floor(v);
            double arc=v>=p.duty?pow(sin(M_PI*(v-p.duty)/(1-p.duty)),2):0;
            double stride=u<p.duty ? 1-2*u/p.duty : -cos(M_PI*(u-p.duty)/(1-p.duty));
            double s=(u-p.duty)/(1-p.duty);
            // Compare the planned and measured foot reach late in swing.
            double actual=-.213*(sin(q[j+1])+sin(q[j+1]+q[j+2]));
            if(s>.68 && s<.98)block=std::max(block,dx-actual);
            double reach=dx-p.trim-amp*p.reach*stride;
            if(mask&DampedYaw)dx-=.55*reach;
            if(mask&InhibitRoll)cmd.q[j]=.3*cmd.q[j]+.7*(leg%2?-1:1)*p.spread;
            if(mask&Accelerate)dx+=amp*.027*stride;
            if(mask&Boost)dx+=amp*.019*stride*(1-descent);
            if(mask&SmoothPitch)dx+=amp*clamp(.26*pitch,-.045,.086);
            if(mask&Damper)dx+=amp*clamp(.019*gyro[1],-.045,.045);
            if(mask&Uphill)dx+=amp*climb*(.022*stride-.018);
            if(mask&Downhill)dx+=amp*descent*(.036-.025*stride);
            if(mask&ForwardPlant)dx+=amp*.038;
            if(mask&ShortenRear)h+=amp*.024*descent*(front?1:-1);
            double active=oldLift?0:1;
            if(mask&SplitLegs)active*=1-.85*descent;
            if(mask&ToeMemory)active*=clamp(snag+climb,0.,1.);
            double rise=(mask&LateSet)?.51:.42;
            double end=(mask&LateSet)?.99:.84;
            auto shape=[](double f){ f=clamp(f,0.,1.);return f*f*(3-2*f); };
            double clearance=shape((s+.10)/rise)*shape((end-s)/.32);
            if(mask&Retract)dx-=active*amp*.04*clearance*(1-2*s);
            h+=amp*active*(p.lift*arc-((mask&WideArc)?.129:.085)*clearance);
            double knee=-2*acos(clamp(hypot(h,dx)/.426,.24,.99));
            cmd.q[j+1]=-atan2(dx,h)-knee*.5;
            cmd.q[j+2]=knee;
            if(mask&InertialLead)for(int k=j+1;k<=j+2;k++){
                double target=cmd.q[k];
                if(t>0)cmd.q[k]+=amp*clamp(.014*(target-prev[k])/.002,-.22,.22);
                prev[k]=target;
            }
            cmd.q[j+1]=clamp(cmd.q[j+1],-.48,2.5);
            cmd.q[j+2]=clamp(cmd.q[j+2],-2.70,-.85);
        }
        snag=std::max(.998*snag,clamp((block-.060)*22.,0.,1.));
        return cmd;
    }
};
