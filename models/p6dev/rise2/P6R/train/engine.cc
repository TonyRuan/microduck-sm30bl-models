#include <mujoco/mujoco.h>
#include <cmath>
#include <algorithm>
#include <cstring>
using namespace std;
constexpr double RAD=M_PI/180.,MOM=.980665,WMAX=73.*2.*M_PI/60.;
extern "C" void sim(mjModel*m,mjData*d,int n,double*U,double*p,double*out,double*states,double*log){
 int lag=int(p[0]);double cap=p[1]*MOM;
 for(int k=0;k<n;k++){
  for(int j=0;j<20;j++){
   if(j==lag)memcpy(d->ctrl,U+15*k,sizeof(double)*15);
   double vel[15];for(int i=0;i<15;i++){
    vel[i]=d->qvel[6+i];double w=vel[i]/WMAX;
    m->actuator_forcerange[2*i]=-min(cap,MOM*clamp((1+w)*3.,.0001,1.));
    m->actuator_forcerange[2*i+1]=min(cap,MOM*clamp((1-w)*3.,.0001,1.));
   }
   double*o=out+(20*k+j)*12;
   for(int l=0;l<3;l++){
    int i=l==0?5:l==1?2:12;double a=l==2?-1.:1.;
    double x=-a*d->qpos[7+i]-((l==0?55.:54.)+p[4])*RAD;
    double f=x>0?max(0.,p[2]*x-p[3]*a*vel[i]):0.;
    d->qfrc_applied[6+i]=a*f;
    o[l]=f;
   }
   mj_step(m,d);
   for(int t=0;t<d->nefc;t++)if(d->efc_type[t]==mjCNSTR_LIMIT_JOINT)o[3]=max(o[3],abs(d->efc_force[t]));
   for(int e=0;e<d->ncon;e++){
    int a=d->contact[e].geom1,b=d->contact[e].geom2;
    if(a*b==0){int id=m->geom_bodyid[a+b];double f[6];mj_contactForce(m,d,e,f);o[id==6?4:id==16?5:id>=7&&id<=11?6:7]+=f[0];}
   }
   for(int i=0;i<15;i++){
    double v=abs(vel[i]),tau=d->actuator_force[i];o[8]=max(o[8],v);
    if(abs(tau-m->actuator_forcerange[2*i+(tau>0)])<1e-6)o[9]=1.;
    o[10]+=max(0.,tau*vel[i])*.001;
   }
   o[11]=max(-d->qpos[12]/RAD-56.948,max(d->qpos[19]/RAD,-d->qpos[9]/RAD)-54.578);
   if(log)memcpy(log+(k*20+j)*22,d->qpos,sizeof(double)*22);
  }
  memcpy(states+k*43,d->qpos,22*sizeof(double));memcpy(states+k*43+22,d->qvel,21*sizeof(double));
 }
}
