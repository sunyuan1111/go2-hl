// Simulation only. There is no device or ROS transport here.
#include "avoid.hpp"
#include <mujoco/mujoco.h>
#include <iostream>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>
#include <array>
#include <random>
using namespace std;

// Idealized 10 Hz attitude-stabilized multi-layer range sensor at the nose.
// Only returns are passed to the controller, never box centres or sizes.
vector<Hit> sense(mjModel *m,mjData *d,double yaw,mt19937 &rng,double dropout){
    const mjtByte groups[6]={0,0,0,0,1,1};
    double ox=.30*cos(yaw),oy=.30*sin(yaw);
    double origin[3]={d->qpos[0]+ox,d->qpos[1]+oy,d->qpos[2]};
    vector<Hit> hits;
    normal_distribution<double> noise(0,.009);
    uniform_real_distribution<double> lost(0,1);
    double down[3]={0,0,-1};
    int ref;
    double ground=mj_ray(m,d,origin,down,groups,1,1,&ref,nullptr)+.16*noise(rng);
    for(int deg=-106;deg<=106;deg+=2){
        double a=yaw+deg*M_PI/180,c=cos(a),s=sin(a);
        double best=5;
        for(double dz:{-.43,-.28,-.20,-.17,-.15,-.14,-.13,-.12,-.11,-.10,-.09,-.08,-.04,0.,.09,.20}){
            double v[3]={c,s,dz};
            int id=-1;
            double length=sqrt(1+dz*dz);
            for(double &component:v)component/=length;
            double r=mj_ray(m,d,origin,v,groups,1,1,&id,nullptr)/length;
            if(r<=0)continue;
            r+=noise(rng);
            if(ground+r*dz<max(.015,.003+.052*abs(dz)))continue;
            if(id>=0 && r>0 && r<best && lost(rng)>dropout)
                best=r;
        }
        if(best<5){

            hits.push_back({ox+best*c,oy+best*s});
        }
    }
    return hits;
}
int main(int argc,char **argv){
    if(argc<2)return 1;
    char err[1000];
    auto m=mj_loadXML(argv[1],nullptr,err,sizeof(err));
    if(!m){cerr<<err;return 2;}
    auto d=mj_makeData(m);
    int iq=m->sensor_adr[mj_name2id(m,mjOBJ_SENSOR,"imu_quat")];
    int ig=m->sensor_adr[mj_name2id(m,mjOBJ_SENSOR,"imu_gyro")];
    if(m->nu!=12||m->opt.timestep!=.002)return 3;
    for(int j=0;j<12;j++)if(m->actuator_trnid[2*j]!=j+1)return 4;
    string row;
    while(getline(cin,row)){
        Policy gait{};
        Avoid nav;
        auto &p=gait.p;
        int seed,steering,delay;
        double loss,stopAt,blindAt,friction;
        istringstream in(row);
        in>>p.hz>>p.duty>>p.height>>p.lift>>p.reach>>p.trim>>p.kp>>p.kd>>p.spread>>p.turn>>p.rollgain>>p.phaseShift>>p.catchGain>>p.widen>>p.crouch;
        if(!(in>>seed>>steering>>delay>>loss>>stopAt>>blindAt>>friction)||delay<0||delay>10)return 5;
        mt19937 rng(seed);
        mj_resetDataKeyframe(m,d,mj_name2id(m,mjOBJ_KEY,"home"));
        for(int j=0;j<m->ngeom;j++)m->geom_friction[3*j]=m->geom_bodyid[j]?min(.6,friction):friction;
        mj_forward(m,d);
        bool contact=false;
        double peak=0,lateral=0,halt=-1,haltX=0,haltY=0,overshoot=0;
        Command history[16];
        ofstream log,scans;
        if(argc==3){log.open(argv[2]);scans.open(string(argv[2])+".scan");}
        vector<Hit> hits;
        for(int i=0;i<5500;i++){
            double t=i*.002;
            const auto q=d->sensordata+iq;
            double yaw=atan2(2*(q[0]*q[3]+q[1]*q[2]),1-2*(q[2]*q[2]+q[3]*q[3]));
            if(i%50==0 && t<blindAt){
                hits=sense(m,d,yaw,rng,loss);
                if(scans.is_open()){
                    scans<<i/50;
                    for(auto pt:hits)scans<<" "<<pt.x+d->qpos[0]<<" "<<pt.y+d->qpos[1];
                    scans<<"\n";
                }
                nav.scan(t,hits,steering);
            }
            nav.update(t,stopAt);
            if(nav.latched && halt<0){halt=t;haltX=d->qpos[0];haltY=d->qpos[1];}
            if(halt>=0)overshoot=max(overshoot,hypot(d->qpos[0]-haltX,d->qpos[1]-haltY));
            history[i%16]=gait.step(t,q,d->sensordata+ig,nav.drive,nav.heading);
            for(int j=0;j<12;j++){
                auto goal=history[max(0,i-delay)%16].q[j];
                d->ctrl[j]=clamp(p.kp*(goal-d->qpos[7+j])-p.kd*d->qvel[6+j],m->actuator_ctrlrange[2*j],m->actuator_ctrlrange[2*j+1]);
            }
            for(int j=0;j<d->ncon;j++)for(int id:d->contact[j].geom)
                if(id>=0 && m->geom_group[id]==4)contact=true;
            double angle=acos(clamp(1-2*(q[1]*q[1]+q[2]*q[2]),-1.,1.))*180/M_PI;
            peak=max(peak,angle);lateral=max(lateral,abs(d->qpos[1]));
            if(log.is_open() && i%10==0){
                log<<setprecision(9)<<t<<" "<<angle<<" "<<int(nav.state)<<" "<<nav.nearest;
                for(int j=0;j<19;j++)log<<" "<<d->qpos[j];
                log<<"\n";
            }
            mj_step(m,d);
        }
        cout<<setprecision(9)<<d->qpos[0]<<" "<<d->qpos[1]<<" "<<peak<<" "<<lateral<<" "<<contact<<" "<<int(nav.state)<<" "<<halt<<" "<<overshoot<<" "<<hypot(d->qvel[0],d->qvel[1])<<endl;
    }
    mj_deleteData(d);mj_deleteModel(m);
}
