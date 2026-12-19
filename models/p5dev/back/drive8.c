#include <math.h>
#include <string.h>
#include <mujoco/mujoco.h>
#define MAX(x,y) ((x)>(y)?(x):(y))
#define MIN(x,y) ((x)<(y)?(x):(y))
#define CLAP(v) MAX(0.0001,MIN(1.,v))
#define SAT(v,l,u) MAX(l,MIN(u,v))
int sim(mjModel*m,mjData*d,int n,double*targets,double*roll,double limit){
 const double w=73*2*M_PI/60,T=.980665,R=M_PI/180;
 for(int i=0;i<n;i++){
  memcpy(d->ctrl,targets+i*15,15*sizeof(double));
  double *buf=roll+i*26;
  for(int k=0;k<20;k++){
   double pre[15];
   for(int j=0;j<15;j++){
    double v=pre[j]=d->qvel[6+j];
    m->actuator_forcerange[2*j]=-T*CLAP((1+v/w)*3);
    m->actuator_forcerange[2*j+1]=T*CLAP((1-v/w)*3);
   }
   mj_step(m,d);
   for(int j=0;j<15;j++){
    double v=pre[j],a=d->qpos[7+j]/R;
    if(fabs(v)>buf[0])buf[0]=fabs(v);
    if(v*d->actuator_force[j]>.001 && fabs(v)>buf[1])buf[1]=fabs(v);
    
    double ov=MAX(m->jnt_range[2*j+2]/R-a,a-m->jnt_range[2*j+3]/R);
    buf[3]=MAX(buf[3],ov);
   }
   double *q=d->qpos;
   double P=MAX(q[9]/R,-q[19]/R); double gap=P-86.02;buf[25]=MAX(buf[25],P);
   if(P>72 && MAX(q[8]/R,-q[18]/R)>-1.)gap=MAX(gap,.3);
   gap=MAX(gap,1.22*q[12]/R-q[13]/R-60.);
   gap=MAX(gap,q[12]/R-17.18);
   buf[4]=MAX(buf[4],gap);if(gap>0)buf[2]+=gap;
   buf[5]=MAX(buf[5],d->qfrc_constraint[2]);
   double feet=0;
   for(int e=0;e<d->ncon;e++){
    int a=d->contact[e].geom1,b=d->contact[e].geom2;
    if(a*b!=0)continue;
    int body=m->geom_bodyid[a+b];
    if(body>=7 && body<=11){
     double f[6];mj_contactForce(m,d,e,f);
     buf[6]=MAX(buf[6],f[0]);
    }
    if(body==6||body==16)feet=1.;
   }
   buf[7]+=feet;
  }
  const double w0=d->qpos[3],x=d->qpos[4],y=d->qpos[5],z=d->qpos[6];
  buf[8]=atan2(2*(w0*y-x*z),1-2*(x*x+y*y))/R;
  buf[9]=asin(SAT(2*(w0*x+y*z),-1.,1.))/R;
  buf[10]=d->qpos[2]*1000;buf[11]=d->subtree_com[5]*1000;
  for(int j=0;j<6;j++)buf[12+j]=d->qvel[j];
  for(int j=0;j<5;j++)buf[18+j]=d->qpos[9+j]/R;
  buf[23]=d->subtree_com[3]*1000;
  buf[24]=d->qvel[11];
  if(buf[0]>limit||fabs(buf[9])>38.)return i+1;
 }
 return n;
}
