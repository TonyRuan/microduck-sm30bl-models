#include <mujoco/mujoco.h>
#include <cmath>
#include <cstring>
#include <algorithm>
#include <cstdint>
using namespace std;
constexpr double RAD=M_PI/180.,MOM=.980665,WMAX=73.*2.*M_PI/60.;
extern "C" void sim(uintptr_t mo, uintptr_t da, int frames, double *targets, double *out, double *trace,double *p,double *qout){
 mjModel*m=(mjModel*)mo;mjData*d=(mjData*)da;
 int step=0;
 double over=0,speed=0,drive=0,peak=0,sat=0,hard=-1;
 int axis=-1;
 double e=0, rmax=0,r2=0,r1=0,hs=0, ns=0;
 for(int k=0;k<frames;k++){

  for(int j=0;j<20;j++,step++){
   if(j==int(p[5])) memcpy(d->ctrl,targets+15*k,sizeof(double)*15);double vel[15];for(int i=0;i<15;i++){
    vel[i]=d->qvel[6+i];double r=vel[i]/WMAX;
    m->actuator_forcerange[2*i]=-min(p[6],MOM*clamp((1+r)*3.,.0001,1.));
    m->actuator_forcerange[2*i+1]=min(p[6],MOM*clamp((1-r)*3.,.0001,1.));
   }
   for(int j=0;j<3;j++){
     int id=j==0?5:j==1?2:12;double a=j==2?-1.:1.;
     double x=-a*d->qpos[7+id]-(j==0?p[0]:p[1])*RAD;
     double v=-a*vel[id],stiff=j==0?p[2]:p[3];
     double f=x>0?max(0.,stiff*x+p[4]*v):0.;
     d->qfrc_applied[6+id]=a*f;
     trace[step*6+j]=x/RAD;
     trace[step*6+j+3]=f;
   }
   mj_step(m,d);
   double hx=0;
   for(int ci=0;ci<d->ncon;ci++) {
    int a=d->contact[ci].geom1,b=d->contact[ci].geom2;
    if(a*b==0&&m->geom_bodyid[a+b]>=7&&m->geom_bodyid[a+b]<=11){double f[6];mj_contactForce(m,d,ci,f);hx+=f[0];}
   }
   memcpy(qout+step*23,d->qpos,22*sizeof(double));qout[step*23+22]=hx;
 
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
  }
 }
 out[0]=over/RAD;out[1]=axis;out[2]=speed;out[3]=drive;out[4]=peak;out[5]=sat;out[6]=hard/RAD;out[7]=e;out[8]=rmax;out[9]=r2;out[10]=r1;out[11]=hs;out[12]=ns;
}
