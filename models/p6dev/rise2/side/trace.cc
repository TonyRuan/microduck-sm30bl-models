#include <mujoco/mujoco.h>
#include <cmath>
#include <cstring>
#include <algorithm>
#include <cstdint>
using namespace std;
constexpr double RAD=M_PI/180.,MOM=.980665,WMAX=73.*2.*M_PI/60.;
extern "C" void sim(uintptr_t mo,uintptr_t da,int n,double*u,double ratio,int lag,double*out,double*q){
 mjModel*m=(mjModel*)mo;mjData*d=(mjData*)da;
 double ah[5]={},af[5]={},th=0,tf=0;
 for(int k=0;k<n*20;k++){
   if(k%20==lag)memcpy(d->ctrl,u+15*(k/20),120);
   double vel[15];for(int i=0;i<15;i++){
    vel[i]=d->qvel[6+i];double r=vel[i]/WMAX;
    m->actuator_forcerange[2*i]=-MOM*clamp((1+r)*3.,.0001,ratio);
    m->actuator_forcerange[2*i+1]=MOM*clamp((1-r)*3.,.0001,ratio);
   }
   for(int j=0;j<3;j++){
     int id=j==0?5:j==1?2:12;double a=j==2?-1.:1.;
     double x=-a*d->qpos[7+id]-(j==0?55.025:54.025)*RAD;
     double v=-a*vel[id];
     double f=x>0?max(0.,355.*x+.43*v):0.;
     d->qfrc_applied[6+id]=a*f;
     out[0]=max(out[0],f);
   }
   mj_step(m,d);memcpy(q+k*22,d->qpos,sizeof(double)*22);
   for(int j=0;j<d->nefc;j++)if(d->efc_type[j]==mjCNSTR_LIMIT_JOINT)out[1]=max(out[1],abs(d->efc_force[j]));
   bool sat=false;
   for(int i=0;i<15;i++){
    double tau=d->actuator_force[i];
    if(tau*vel[i]>.001){out[2]=max(out[2],abs(vel[i]));out[3]+=tau*vel[i]*.001;}
    if(tau>m->actuator_forcerange[2*i+1]-1e-6||tau<m->actuator_forcerange[2*i]+1e-6)sat=true;
   }
   if(sat)out[4]++;
   double head=0,all=0;
   for(int c=0;c<d->ncon;c++){
      const mjContact&z=d->contact[c];if(z.geom[0]*z.geom[1])continue;
      int id=m->geom_bodyid[z.geom[0]+z.geom[1]];
      double f[6];mj_contactForce(m,d,c,f);all+=f[0];
      if(id>=7&&id<=11)head+=f[0];
   }
   th+=head-ah[k%5];tf+=all-af[k%5];ah[k%5]=head;af[k%5]=all;
   out[5]=max(out[5],th/5);out[6]=max(out[6],tf/5);out[7]=max(out[7],head);
   out[8]=max(out[8],(d->qpos[12]/RAD));
 }
}
