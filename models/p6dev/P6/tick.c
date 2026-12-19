#include <mujoco/mujoco.h>
#include <string.h>
#include <math.h>
void tick(mjModel*m,mjData*d,double *cmd,double *res,double cap,int lag){
 const double W=73.*2*M_PI/60,T=.980665;
 for(int i=0;i<20;i++){
  if(i==lag)memcpy(d->ctrl,cmd,15*sizeof(double));
  for(int j=0;j<15;j++){
   double w=d->qvel[6+j]/W;
   m->actuator_forcerange[2*j]=-fmin(cap,T*fmax(.0001,fmin(1.,3*(1+w))));
   m->actuator_forcerange[2*j+1]=fmin(cap,T*fmax(.0001,fmin(1.,3*(1-w))));
  }
  mj_step(m,d);
  double *r=res+i*8;
  r[0]=d->qfrc_constraint[2];r[1]=r[2]=r[3]=r[4]=r[5]=r[6]=r[7]=0;
  for(int j=0;j<15;j++){
   double t=d->actuator_force[j],q=d->qpos[7+j],v=d->actuator_velocity[j];
   double lim=m->actuator_forcerange[2*j+(t>0?1:0)];
   r[1]=fmax(r[1],fmax(m->jnt_range[2+2*j]-q,q-m->jnt_range[3+2*j]));
   if(fabs(t-lim)<1e-6){r[2]=1;if(j==5)r[3]=1;}
   r[4]+=fmax(0,t*v);
   r[6]=fmax(r[6],fabs(v));
   if(t*v>.001)r[7]=fmax(r[7],fabs(v));
  }
  for(int e=0;e<d->ncon;e++){
   int a=d->contact[e].geom1,b=d->contact[e].geom2;
   if(a*b==0 && m->geom_bodyid[a+b]>=7 && m->geom_bodyid[a+b]<=11){double f[6];mj_contactForce(m,d,e,f);r[5]+=f[0];}
  }
 }
}
