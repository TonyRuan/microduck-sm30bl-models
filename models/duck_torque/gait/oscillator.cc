#include <mujoco/mujoco.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <vector>

// Units are radians, metres, N and s. Position actuators retain MJCF force and range limits.
constexpr double rad = 3.141592653589793 / 180.;
constexpr double twopi = 2*3.141592653589793;
struct Simulation {
  mjModel* m;
  mjData* d;
  int soles[2], visual_foot[2], ground, torso;
  std::vector<int> side_by_geom;
  std::vector<double> frictions, pair_frictions;
  double torque_factor=1.;
  bool speed_curve=false;
  explicit Simulation(const char* file) {
    char err[1024];
    m=mj_loadXML(file,nullptr,err,1024);
    if(!m) throw std::runtime_error(err);
    d=mj_makeData(m);
    frictions.assign(m->geom_friction,m->geom_friction+3*m->ngeom);
    pair_frictions.assign(m->pair_friction,m->pair_friction+5*m->npair);
    torso=mj_name2id(m,mjOBJ_BODY,"torso");
    ground=mj_name2id(m,mjOBJ_GEOM,"ground");
    side_by_geom.assign(m->ngeom,-1);
    for(int id=0;id<m->ngeom;id++){
      const char* name=mj_id2name(m,mjOBJ_GEOM,id);
      if(!name) continue;
      if(std::strncmp(name,"left_sole_",10)==0 || std::strcmp(name,"left_foot_shell")==0) side_by_geom[id]=0;
      if(std::strncmp(name,"right_sole_",11)==0 || std::strcmp(name,"right_foot_shell")==0) side_by_geom[id]=1;
    }
    for(int side=0;side<2;side++){
      std::string label=side==0?"left":"right";
      soles[side]=mj_name2id(m,mjOBJ_SITE,(label+"_sole").c_str());
      visual_foot[side]=mj_name2id(m,mjOBJ_GEOM,("vis_"+label+"_foot").c_str());
      if(visual_foot[side]<0) throw std::runtime_error("Missing physical foot mesh");
    }
  }
  ~Simulation(){mj_deleteData(d);mj_deleteModel(m);}
};
extern "C" void* create_sim(const char* p){try{return new Simulation(p);}catch(...){return nullptr;}}
extern "C" void destroy_sim(void* s){delete static_cast<Simulation*>(s);}
extern "C" void set_domain(void* ptr,double torque_factor,double floor_mu,int speed_curve) {
  auto* s=static_cast<Simulation*>(ptr);auto* m=s->m;
  s->torque_factor=torque_factor;
  s->speed_curve=speed_curve!=0;
  for(int i=0;i<m->nu;++i){m->actuator_forcerange[2*i]=-.980665*torque_factor;m->actuator_forcerange[2*i+1]=.980665*torque_factor;}
  std::copy(s->frictions.begin(),s->frictions.end(),m->geom_friction);
  std::copy(s->pair_frictions.begin(),s->pair_frictions.end(),m->pair_friction);
  if(floor_mu>0){
    for(int i=0;i<m->ngeom;++i)if(m->geom_contype[i] || m->geom_conaffinity[i])m->geom_friction[3*i]=floor_mu;
    for(int i=0;i<m->npair;++i)if(m->pair_geom1[i]==s->ground || m->pair_geom2[i]==s->ground)m->pair_friction[5*i]=m->pair_friction[5*i+1]=floor_mu;
  }
}
extern "C" int rollout(void* ptr,const double* p,int steps,double* output,double dvx,double dvy) {
  auto* s=static_cast<Simulation*>(ptr); auto* m=s->m; auto* d=s->d;
  const int steps_per_control=static_cast<int>(std::lround(.02/m->opt.timestep));
  const int key=mj_name2id(m,mjOBJ_KEY,"stand"); mj_resetDataKeyframe(m,d,key);
  d->qvel[0]=dvx;d->qvel[1]=dvy;mj_forward(m,d);
  std::array<double,15> ref;std::copy(d->ctrl,d->ctrl+15,ref.begin());
  double lastx=d->subtree_com[3*s->torso];
  double t=0; double filteredvx=0;
  for(int n=0;n<steps;n++){
    double* sample=output+131*n;
    const double cycle=std::clamp(p[0],.32,1.30);
    double phi=twopi*t/cycle;
    double ramp=std::min(t/std::max(p[1],.12),1.);
    ramp=ramp*ramp*(3-2*ramp);
    const double *R=d->xmat+s->torso*9;
    double pitch=std::asin(std::clamp(-R[6],-1.,1.))+14*rad;
    double roll=std::atan2(R[7],R[8]);
    double yaw=std::atan2(R[3],R[0]);
    double co=std::cos(phi),si=std::sin(phi);
    double target[15];std::copy(ref.begin(),ref.end(),target);
    for(int side=0;side<2;side++){
       int i=10*side, sign=1-2*side;
       const double u=sign*si,v=sign*co,up=std::max(u,0.);
       const double common_roll=p[2]*si+p[3]*co+p[4]*roll/rad+p[5]*d->qvel[3]/rad;
       target[i]   +=rad*ramp*(sign*p[20]+p[21]*(-yaw/rad)+sign*(p[22]*si+p[23]*co));
       target[i+1] +=rad*ramp*(sign*p[6]+common_roll);
       target[i+2] +=sign*rad*ramp*(p[7]+p[8]*u+p[9]*v+p[10]*up+p[24]*pitch/rad);
       target[i+3] +=sign*rad*ramp*(p[11]+p[12]*u+p[13]*v+p[14]*up);
       target[i+4] +=sign*rad*ramp*(p[15]+p[16]*u+p[17]*v+p[18]*pitch/rad+p[19]*d->qvel[4]/rad+p[25]*filteredvx);
    }
    for(int base: {0,10}){
        target[base+1]+=rad*ramp*p[26];
        target[base]+=rad*ramp*p[27];
        target[base+3]+=rad*ramp*p[28];
        target[base+2]+=rad*ramp*p[29];
    }
    for(int i=0;i<15;i++){
      int j=m->actuator_trnid[2*i];
      double physical=m->key_qpos[key*m->nq+m->jnt_qposadr[j]];
      double preload=ref[i]-physical;
      double limited=std::clamp(target[i]-preload,m->jnt_range[2*j],m->jnt_range[2*j+1])+preload;
      limited=std::clamp(limited,m->actuator_ctrlrange[2*i],m->actuator_ctrlrange[2*i+1]);
      double command=d->ctrl[i]+std::clamp(limited-d->ctrl[i],-2.4*rad,2.4*rad);
      command=std::clamp(command-preload,m->jnt_range[2*j],m->jnt_range[2*j+1])+preload;
      command=std::clamp(command,m->actuator_ctrlrange[2*i],m->actuator_ctrlrange[2*i+1]);
      d->ctrl[i]+=std::clamp(command-d->ctrl[i],-2.4*rad,2.4*rad);
    }
    for(int k=0;k<steps_per_control;k++){
      if(s->speed_curve){
         constexpr double no_load=1.0471975511965976/.137;
         const double rated=.980665*s->torque_factor;
         for(int i=0;i<m->nu;i++){
            double speed=d->qvel[m->jnt_dofadr[m->actuator_trnid[2*i]]];
            double motor=std::clamp(3.*rated*(1.-std::abs(speed)/no_load),0.,rated);
            m->actuator_forcerange[2*i]=(speed<0 ? -motor : -rated);
            m->actuator_forcerange[2*i+1]=(speed>0 ? motor : rated);
         }
      }
      mj_step(m,d);
      for (int a=0;a<15;a++){
        double tau=std::abs(d->actuator_force[a]);
        sample[68+a]+=tau*tau/steps_per_control;
        sample[83+a]+=double(tau>=.980665*s->torque_factor-1e-6)/steps_per_control;
        double q=d->qpos[m->jnt_qposadr[m->actuator_trnid[2*a]]]/rad;
        sample[98+a]=k==0?q:std::min(sample[98+a],q);
        sample[113+a]=k==0?q:std::max(sample[113+a],q);
        sample[128]=std::max(sample[128],tau);
        sample[129]+=std::pow(std::max(0.,tau-.78),2)/steps_per_control;
        sample[130]+=std::pow(std::max(0.,tau-.85),2)/steps_per_control;
      }
    }
    double loads[2]={},bad=0, slip[2]={},weight[2]={};
    for(int c=0;c<d->ncon;c++){
        const mjContact& contact=d->contact[c];
        if(contact.geom1!=s->ground && contact.geom2!=s->ground)continue;
        int other=contact.geom1==s->ground?contact.geom2:contact.geom1;
        double impulse[6];mj_contactForce(m,d,c,impulse);
        int side=s->side_by_geom[other];
        if(side>=0){
            loads[side]+=impulse[0];
            if(impulse[0]>.02 && contact.efc_address>=0){
                auto* vel=d->efc_vel+contact.efc_address;
                // Elliptical cone has normal/tangents first.
                if(m->opt.cone==mjCONE_ELLIPTIC && contact.dim>=3){slip[side]+=impulse[0]*std::hypot(vel[1],vel[2]);weight[side]+=impulse[0];}
            }
        } else bad+=impulse[0];
    }
    for(int j=0;j<3;j++){sample[j]=d->subtree_com[3*s->torso+j];sample[14+j]=d->qvel[3+j];}
    sample[3]=roll;sample[4]=pitch;sample[5]=yaw;
    for(int side=0;side<2;side++){
      for(int j=0;j<2;j++)sample[6+3*side+j]=d->site_xpos[3*s->soles[side]+j];
      double minz=1.;
      const int foot=s->visual_foot[side], mesh=m->geom_dataid[foot];
      const auto* pts=m->mesh_vert+3*m->mesh_vertadr[mesh];
      const double* rz=d->geom_xmat+9*foot+6;
      for(int k=0;k<m->mesh_vertnum[mesh];++k,pts+=3)
          minz=std::min(minz,rz[0]*pts[0]+rz[1]*pts[1]+rz[2]*pts[2]);
      minz+=d->geom_xpos[3*foot+2];
      sample[8+3*side]=minz;sample[12+side]=loads[side];
      sample[18+side]=slip[side]/std::max(weight[side],.01);
    }
    sample[17]=bad;
    for(int i=0;i<15;++i){sample[20+i]=d->qpos[7+i]; sample[35+i]=d->ctrl[i];sample[50+i]=d->actuator_force[i];}
    sample[65]=d->time; sample[66]=phi; sample[67]=ramp;
    filteredvx=.7*filteredvx+.3*(sample[0]-lastx)/.02;
    lastx=sample[0];
    if(sample[2]<.135 || std::abs(roll)>.68 || std::abs(pitch)>.65 || bad>1.)return n+1;
    t+=.02;
  }
  return steps;
}
