"""Instrument the project's own native WavePolicy search for every 1 ms substep."""
import json,sys,os,threading,ctypes as c
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import numpy as np
D=Path(__file__).resolve().parent
ROOT=D.parents[1]
T=ROOT/'fit_42/training'
SRC=T/'learning'
SCENE=ROOT/'weight_review/evaluation/one_face_keep_hips.xml'
read=lambda p:json.loads(Path(p).read_text())
limits=np.array(list(read(T/'model/walk_limits_deg.json').values()))
names=list(read(T/'model/walk_limits_deg.json'))
def generate():
    sys.path.insert(0,str(SRC))
    import build_optimizer
    build_optimizer.HERE=D
    base=(SRC/'oscillator.cc').read_text()
    assert base.count('mj_step(m,d);')==1
    base=base.replace('output+68*n','output+131*n').replace('mj_step(m,d);','''mj_step(m,d);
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
      }''')
    # Match the second clip made by the residual environment with a zero action.
    base=base.replace('d->ctrl[i]+=std::clamp(limited-d->ctrl[i],-2.4*rad,2.4*rad);','''double command=d->ctrl[i]+std::clamp(limited-d->ctrl[i],-2.4*rad,2.4*rad);
      command=std::clamp(command-preload,m->jnt_range[2*j],m->jnt_range[2*j+1])+preload;
      command=std::clamp(command,m->actuator_ctrlrange[2*i],m->actuator_ctrlrange[2*i+1]);
      d->ctrl[i]+=std::clamp(command-d->ctrl[i],-2.4*rad,2.4*rad);''')
    # Optional physical trim at the common roll, yaw, knee and hip target.
    base=base.replace("    for(int i=0;i<15;i++){","""    for(int base: {0,10}){
        target[base+1]+=rad*ramp*p[26];
        target[base]+=rad*ramp*p[27];
        target[base+3]+=rad*ramp*p[28];
        target[base+2]+=rad*ramp*p[29];
    }
    for(int i=0;i<15;i++){""")
    f=D/'oscillator.cc' 
    if not f.exists() or f.read_text()!=base:f.write_text(base)
    if not build_optimizer.target_file().exists():build_optimizer.build()
    return build_optimizer.target_file()
api=c.CDLL(str(generate()))
mat=np.ctypeslib.ndpointer(dtype=np.float64,flags='C_CONTIGUOUS')
api.create_sim.argtypes=[c.c_char_p];api.create_sim.restype=c.c_void_p
api.rollout.argtypes=[c.c_void_p,mat,c.c_int,mat,c.c_double,c.c_double];api.rollout.restype=c.c_int
api.set_domain.argtypes=[c.c_void_p,c.c_double,c.c_double,c.c_int]
state=threading.local()
def sim(p,dur=4,ratio=1,mu=-1,dv=(0,0),scene=SCENE):
    if not hasattr(state,'data'):state.data={}
    if scene not in state.data:
        ptr=api.create_sim(str(scene).encode())
        if not ptr:raise ValueError(scene)
        state.data[scene]=ptr
    ptr=state.data[scene]
    api.set_domain(ptr,ratio,mu,0)
    if len(p)==26:p=np.r_[p,np.zeros(4)]
    assert len(p)==30
    n=round(dur*50);x=np.zeros((n,131))
    end=api.rollout(ptr,np.ascontiguousarray(p,dtype=float),n,x,*dv)
    return x[:end]
orig=np.array(read(SRC/'parameters.json')['parameters'])
if __name__=='__main__':
    import time
    for p in [orig,np.array(read(SRC/'derating_parameters.json')['parameters'])]:
        for r in (1.,.95,.9):
            start=time.perf_counter()
            x=sim(p,6,r)
            print(r,round(time.perf_counter()-start,3),len(x),np.round(x[-1,:3]-x[0,:3],3),x[:,83:98].mean(0).round(3),np.minimum(x[:,98:113].min(0)-limits[:,0],limits[:,1]-x[:,113:128].max(0)).round(2),flush=True)
