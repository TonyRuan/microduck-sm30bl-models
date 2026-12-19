#include <mujoco/mujoco.h>
#include <cmath>
#include <cstring>
#include <algorithm>
#include <cstdint>
using namespace std;
constexpr double RAD=M_PI/180.,MOM=.980665,WMAX=73.*2.*M_PI/60.;
extern "C" void sim(uintptr_t mo, uintptr_t da, int frames, double *targets, double *out, double *trace, double neck_t, double hip_t, double n_start, double h_start){
 mjModel*m=(mjModel*)mo;mjData*d=(mjData*)da;
 int step=0;
 double over=0,speed=0,drive=0,peak=0,sat=0,hard=-1;
 int axis=-1;
 double e=0, rmax=0,r2=0,r1=0,hs=0, ns=0;
 for(int k=0;k<frames;k++){
  memcpy(d->ctrl,targets+15*k,sizeof(double)*15);
  for(int j=0;j<20;j++,step++){
   double vel[15];for(int i=0;i<15;i++){
    vel[i]=d->qvel[6+i];double r=vel[i]/WMAX;
    double plus=MOM,minus=MOM;
    if(i==5)plus+=max(0.,(neck_t-MOM)*clamp((-d->qpos[7+i]/RAD-n_start)/3.,0.,1.));
    if(i==2)plus+=max(0.,(hip_t-MOM)*clamp((-d->qpos[7+i]/RAD-h_start)/3.,0.,1.));
    if(i==12)minus+=max(0.,(hip_t-MOM)*clamp((d->qpos[7+i]/RAD-h_start)/3.,0.,1.));
    m->actuator_forcerange[2*i]=-MOM*clamp((1+r)*3.,.0001,minus/MOM);
    m->actuator_forcerange[2*i+1]=MOM*clamp((1-r)*3.,.0001,plus/MOM);
   }
   mj_step(m,d);
   for(int j=0;j<d->nefc;j++)if(d->efc_type[j]==mjCNSTR_LIMIT_JOINT){
    const int id=d->efc_id[j];
    const double f=abs(d->efc_force[j]);
    rmax=max(rmax,f);r2+=f*f;r1+=f;
    if(id==3||id==13)hs=max(hs,f);
    if(id==6)ns=max(ns,f);
   }
   bool capped=false;
   for(int i=0;i<15;i++){
    double a=d->qpos[7+i],lo=m->jnt_range[2*i+2],hi=m->jnt_range[2*i+3];
    double excess=max(a-hi,lo-a);
    if(excess>over)over=excess,axis=i;
    if(i==2&&a>63*RAD || i==12&&a<-63*RAD)hard=max(hard,abs(a)-63*RAD);
    if(i==5)hard=max(hard,max(a-15.4*RAD,-53.4*RAD-a));
    speed=max(speed,abs(vel[i]));
    double tau=d->actuator_force[i];
    if(tau*vel[i]>.001){drive=max(drive,abs(vel[i]));e+=tau*vel[i]*.001;}
    if(tau>m->actuator_forcerange[2*i+1]-1e-6||tau<m->actuator_forcerange[2*i]+1e-6)capped=true;
   }
   if(capped)sat++;
   peak=max(peak,d->qfrc_constraint[2]);
   if(trace){
    double *row=trace+step*65;
    memcpy(row,d->qpos,22*8);memcpy(row+22,d->qvel,21*8);memcpy(row+43,d->actuator_force,15*8);
    memcpy(row+58,d->subtree_com+3,3*8);
    row[61]=d->qfrc_constraint[2];row[62]=over/RAD;row[63]=drive;row[64]=hard/RAD;
   }
  }
 }
 out[0]=over/RAD;out[1]=axis;out[2]=speed;out[3]=drive;out[4]=peak;out[5]=sat;out[6]=hard/RAD;out[7]=e;out[8]=rmax;out[9]=r2;out[10]=r1;out[11]=hs;out[12]=ns;
}
