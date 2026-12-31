#pragma once
#include "policy.hpp"
#include <vector>

struct Hit { double x,y; }; // metres relative to body, axes aligned to initial heading
enum class Status { Ready, Walk, Left, Right, Blocked, Stale, Manual, Done };
struct Avoid {
    Status state=Status::Ready;
    int side=0,clearFrames=0;
    double desired=0, heading=0, drive=0, lastScan=-10, nearest=6;
    bool latched=false;
    void stop(Status reason){
        if(!latched){latched=true;state=reason;}
    }
    void scan(double t,const std::vector<Hit>& points,bool steering){
        lastScan=t;
        if(latched)return;
        nearest=6;
        double lo=10,hi=-10;
        for(auto [x,y]:points){
            if(x>.12 && std::abs(y)<.40)nearest=std::min(x,nearest);
            if(x>.12 && x<2.65 && std::abs(y)<1.5){
                lo=std::min(lo,y);
                hi=std::max(hi,y);
            }
        }
        if(nearest<.80){stop(Status::Blocked);return;}
        if(nearest<2.25){
            if(!steering || (lo<-.82 && hi>.82)){stop(Status::Blocked);return;}
            if(!side){
                // Score both future corridors so a second row affects the first turn.
                auto clearance=[&](int dir){
                    double margin=1.;
                    for(auto [x,y]:points)if(x>.4 && x<3.95)
                        margin=std::min(margin,std::abs(y-dir*std::min(.92,.52*x)));
                    return margin;
                };
                side=clearance(1)>clearance(-1)?1:-1;
            }
            clearFrames=0;
        }else if(++clearFrames>=3)side=0;
        desired=.66*side;
        if(t>=1)state=side>0?Status::Left:side<0?Status::Right:Status::Walk;
    }
    void update(double t,double manual){
        if(t>=manual)stop(Status::Manual);
        if(t>=10)stop(Status::Done);
        if(t-lastScan>.25)stop(Status::Stale);
        heading+=clamp(desired-heading,-.003,.003);
        drive=clamp(drive+((t>=1 && !latched)?.008:-.014),0.,1.);
    }
};
