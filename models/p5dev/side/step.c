#include <mujoco/mujoco.h>
#include <math.h>
#include <stdint.h>
#include <string.h>
void roll(mjModel* m,mjData*d,int n,double *ctrl,double cap,double*out) {
 double max=0.980665, wmax=73.*2*M_PI/60.;
 for(int i=0;i<n;i++){
  for(int j=0;j<15;j++){
   d->ctrl[j]=ctrl[(i/20)*15+j];
   double w=d->qvel[j+6]/wmax;
   m->actuator_forcerange[j*2]=-fmin(cap,max*fmin(1.,fmax(.0001,(1.+w)*3)));
   m->actuator_forcerange[j*2+1]=fmin(cap,max*fmin(1.,fmax(.0001,(1.-w)*3)));
  }
  mj_step(m,d);
  if (out) {
    memcpy(out,d->qpos,22*sizeof(double));
    memcpy(out+22,d->qvel,21*sizeof(double));
    memcpy(out+43,d->actuator_force,15*sizeof(double));
    out[58]=d->qfrc_constraint[2];
    out[59]=d->subtree_com[5];
    out+=60;
  }
 }
}
