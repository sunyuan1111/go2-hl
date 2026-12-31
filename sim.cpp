#include <mujoco/mujoco.h>
#include <iostream>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <array>
#include <string>
#include <cmath>
#include "terrain_policy.hpp"
#include <vector>
using namespace std;
int main(int argc,char**argv){
 char err[1024];
 bool terrain=argc==3;
 auto m=mj_loadXML(terrain?argv[2]:"model/scene_flat.xml",nullptr,err,sizeof(err));
 if(!m){cerr<<err;return 1;}
 auto d=mj_makeData(m);
 int key=mj_name2id(m,mjOBJ_KEY,"home"),body=mj_name2id(m,mjOBJ_BODY,"base");
 int iq=m->sensor_adr[mj_name2id(m,mjOBJ_SENSOR,"imu_quat")], ig=m->sensor_adr[mj_name2id(m,mjOBJ_SENSOR,"imu_gyro")];
 if(m->nu!=12 || m->nq!=19 || m->opt.timestep!=.002 || key<0 || body!=1)return 2;
 for(int j=0;j<12;j++){
  string expected=string(array{"FL","FR","RL","RR"}[j/3])+"_"+array{"hip","thigh","calf"}[j%3];
  if(m->actuator_trnid[2*j]!=j+1 || mj_name2id(m,mjOBJ_ACTUATOR,expected.c_str())!=j)return 3;
 }
 string line;
 while(getline(cin,line)){
  istringstream in(line);
  TerrainPolicy policy{};auto &p=policy.p;
  double friction=1, fx=0,fy=0,pushT=3,r=0,pitch=0;
  int delay=0;
  in>>p.hz>>p.duty>>p.height>>p.lift>>p.reach>>p.trim>>p.kp>>p.kd>>p.spread>>p.turn>>p.rollgain>>p.phaseShift>>p.catchGain>>p.widen>>p.crouch;
  in>>friction>>fx>>fy>>pushT>>delay>>r>>pitch;
  int version=0;
  vector<array<double,4>> profile;
  if(terrain){
   int n;
   if(!(in>>version>>n) || n<1 || n>32)return 5;
   profile.resize(n);
   for(auto &seg:profile) for(auto &v:seg) if(!(in>>v))return 6;
  }
  auto height=[&](double x){
   for(auto [a,b,h,k]:profile)if(x<b)return h+(k-h)*clamp((x-a)/(b-a),0.,1.);
   return profile.empty()?0.:profile.back()[3];
  };
  if(delay<0 || delay>49)return 4;
  for(int i=0;i<m->ngeom;i++)m->geom_friction[3*i]=m->geom_bodyid[i]==0?friction:std::min(.6,friction);
  mj_resetDataKeyframe(m,d,key);
  double angles[3]={r,pitch,0};
  mju_euler2Quat(d->qpos+3,angles,"xyz");
  mj_forward(m,d);
  double x0=0,y0=0,tilt=0,minZ=1,lat=0,yaw=0,after=0,work=0,delta=0;
  Command history[50];
  ofstream log;
  if(argc>=2 && string(argv[1])!="-") log.open(argv[1]);
  for(int i=0;i<3750;i++){
   double t=.002*i;
   history[i%50]=policy.control(version,t,d->sensordata+iq,d->sensordata+ig,d->qpos+7,d->qvel+6);
   auto &u=history[max(i-delay,0)%50];
   for(int j=0;j<12;j++){
    d->ctrl[j]=clamp(p.kp*(u.q[j]-d->qpos[7+j])-p.kd*d->qvel[6+j],m->actuator_ctrlrange[2*j],m->actuator_ctrlrange[2*j+1]);
    work+=.002*abs(d->ctrl[j]*d->qvel[j+6]);
   }
   bool push=i>=lround(500*pushT) && i<lround(500*pushT)+50;
   d->xfrc_applied[6*body]=push?fx:0;
   d->xfrc_applied[6*body+1]=push?fy:0;
   auto q=d->qpos;
   double angle=acos(clamp(1-2*(q[4]*q[4]+q[5]*q[5]),-1.,1.))*180/M_PI;
   if(log.is_open() && i%10==0){
    log<<setprecision(8)<<t<<" "<<angle<<" "<<(push?fx:0)<<" "<<(push?fy:0);
    for(int j=0;j<19;j++)log<<" "<<q[j];
    log<<"\n";
   }
   if(i==500){x0=q[0];y0=q[1];}
   if(i==3250)after=q[0];
   tilt=max(tilt,angle);minZ=min(minZ,q[2]-height(q[0]));
   if(i>=500){
    lat=max(lat,abs(q[1]-y0));
    yaw=max(yaw,abs(atan2(2*(q[3]*q[6]+q[4]*q[5]),1-2*(q[5]*q[5]+q[6]*q[6])))*180/M_PI);
   }
   if(i%25==0 && i>=750 && i<3250)delta+=abs(d->qvel[0]-.5)*.05;
   if(!log.is_open() && (minZ<.145 || tilt>60))break;
   mj_step(m,d);
  }
  cout<<setprecision(8)<<d->qpos[0]-x0<<" "<<lat<<" "<<tilt<<" "<<yaw<<" "<<minZ<<" "<<work<<" "<<abs(d->qpos[0]-after)<<" "<<delta<<" "<<d->qpos[2]-height(d->qpos[0])<<" "<<d->qvel[0];
  if(terrain){
   mj_forward(m,d);
   double tail=10;
   for(auto name:{"FL","FR","RL","RR"}){
    int id=mj_name2id(m,mjOBJ_GEOM,name);
    tail=min(tail,d->geom_xpos[3*id]);
   }
   cout<<" "<<tail<<" "<<d->time;
  }
  cout<<endl;
 }
 mj_deleteData(d);mj_deleteModel(m);
}
