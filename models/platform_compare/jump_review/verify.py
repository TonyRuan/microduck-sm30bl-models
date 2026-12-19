"""Replay commands on free bodies. Capture the state, loads and actually applied torque at each substep."""
from pathlib import Path
from functools import lru_cache
import numpy as np
import mujoco as mj
import sys,json
D=Path(__file__).resolve().parent;ROOT=D.parent
sys.path.insert(0,str(ROOT))
from mass import variant
V0=73*np.pi/30;CAP=.980665
read=lambda p:json.loads(p.read_text())
def save(p,data):
    p.write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
def model(kind,name):
    if name=='original':return mj.MjModel.from_xml_path(str(ROOT/kind/'scene.xml'))
    if kind=='biped':return mj.MjModel.from_xml_path(str(D/'slice'/(name+'.xml')))
    k,parts=name.split('_')
    return variant.make(k,joint_g=read(D/'slice/joint_g.json')[parts],recalibrate=True)
def geometry(m,kind):
    if kind=='quad':
        feet=[m.geom(k+'_sole_pad').id for k in ['FL','FR','RL','RR']]
        return (lambda d:d.geom_xpos[feet,2]-m.geom_size[feet,0])
    meshes=[]
    for foot in ['left','right']:
        id=m.geom('vis_'+foot+'_foot').id
        i=m.geom_dataid[id];a=m.mesh_vertadr[i]
        v=m.mesh_vert[a:a+m.mesh_vertnum[i]].astype(float)
        meshes.append((id,v))
    return (lambda d:np.array([d.geom_xpos[id,2]+(v@d.geom_xmat[id,6:9]).min() for id,v in meshes]))
def stance(m):
    return m.key_ctrl[m.key('stand').id]
def replay(kind,ctrl,profile='bounded',name='original',strength=1.,dt=.001,soft=.002,delay=0,cap=CAP):
    m=model(kind,name);m.opt.timestep=dt
    n=round(.02/dt);total=len(ctrl)*n
    assert abs(n*dt-.02)<1e-8
    d=mj.MjData(m);mj.mj_resetDataKeyframe(m,d,m.key('stand').id);mj.mj_forward(m,d)
    ctrl=ctrl+(stance(m)-stance(model(kind,'original')))
    goal=m.actuator_ctrlrange.copy()
    ctrl=np.clip(ctrl,goal[:,0],goal[:,1])
    previous=stance(m).copy();rate=np.degrees(np.max(abs(np.diff(np.vstack([previous,ctrl]),axis=0))))/.02
    robot=m.body('torso').id
    plane=m.geom('ground').id
    Zref=d.xmat[robot].reshape(3,3)[:,2].copy()
    getz=geometry(m,kind)
    size=len(getz(d))
    feet=np.array([m.geom(i).name.startswith(('FL_sole','FR_sole','RL_sole','RR_sole','left_sole','right_sole')) or m.geom(i).name in ('left_foot_shell','right_foot_shell') for i in range(m.ngeom)])
    if soft!=.002:
        m.geom_solref[feet,0]=soft
    vel=m.jnt_dofadr[m.actuator_trnid[:,0]];qa=m.jnt_qposadr[m.actuator_trnid[:,0]]
    mass=m.body_mass.sum();torque_limit=cap*strength
    m.actuator_forcerange[:]=[-torque_limit,torque_limit]
    t=np.arange(total)*dt
    buf=np.empty(6)
    h={k:np.zeros((total,sz)) if sz>0 else np.zeros(total) for k,sz in dict(qpos=m.nq,clear=size,force=0,body=0,internal=0,com=3,tilt=0,tau=m.nu,speed=m.nu,ctrl=m.nu).items()}
    h['t']=t
    bounded=profile!='ideal'
    ramp=profile=='smooth'
    for i in range(total):
        dv=d.qvel[vel]
        h['speed'][i]=dv
        if bounded:
            available=np.clip((1-abs(dv)/V0)*(3*CAP*strength),0,torque_limit)
            m.actuator_forcerange[:,0]=np.where(dv<0,-available,-torque_limit)
            m.actuator_forcerange[:,1]=np.where(dv>0,available,torque_limit)
        index=i//n;r=i%n;prev=ctrl[index-1] if index else previous
        if ramp:d.ctrl[:]=prev+(ctrl[index]-prev)*((r+1)/n)
        elif r*dt<delay:d.ctrl[:]=prev
        else:d.ctrl[:]=ctrl[index]
        h['ctrl'][i]=d.ctrl
        h['qpos'][i]=d.qpos
        mj.mj_step(m,d)
        # Contacts, transforms and force are from the same pre-integration state.
        h['tau'][i]=d.actuator_force
        h['tilt'][i]=np.degrees(np.arccos(np.clip(d.xmat[robot].reshape(3,3)[:,2]@Zref,-1,1)))
        h['clear'][i]=getz(d)*1000
        h['com'][i]=d.subtree_com[robot]
        for ci,c in enumerate(d.contact):
            g1,g2=c.geom
            if not c.efc_address>=0:continue
            mj.mj_contactForce(m,d,ci,buf)
            if plane not in (g1,g2):
                h['internal'][i]+=buf[0];continue
            h['force'][i]+=buf[0]
            if not feet[g2 if g1==plane else g1]:h['body'][i]+=buf[0]
    assert not d.warning.number.any()
    q=h['qpos'][:,qa]
    overshoot=np.maximum(0,np.maximum(m.jnt_range[1:,0]-q,q-m.jnt_range[1:,1]))
    box=read(ROOT/kind/'walk_limits_deg.json')
    bounds=np.radians([box[m.joint(j).name] for j in m.actuator_trnid[:,0]])
    flight=(h['force']<1e-6)&(t>.12)&(h['clear'].min(1)>0.)
    delta=np.diff(np.r_[False,flight,False].astype(int))
    events=[];z=h['com'][:,2];hz=round(.05/dt);rest=round(.25/dt)
    for a,b in zip(np.where(delta==1)[0],np.where(delta==-1)[0]):
        if b-a<2 or b>=len(t):continue
        peak=a+np.argmax(z[a:b]);gz=h['clear'][a:b].min(1)
        vz=(z[a+1]-z[a])/dt+9.80665*dt
        hit=h['force'][b:b+hz]
        events.append(dict(start_ms=float(t[a]*1e3),air_ms=float((b-a)*dt*1e3),clear_mm=float(gz.max()),rise_mm=float((z[peak]-z[a])*1e3),
            v0_m_s=vz,com_above_initial_mm=float((z[peak]-z[0])*1e3),land_peak_N=float(hit.max()),at_peak_ms=float(t[peak]*1e3),
            relative_z_at_takeoff_mm=float((z[a]-z[0])*1e3)))
    ev=max(events,key=lambda e:e['clear_mm'],default=None)
    result=dict(kind=kind,mass_profile=name,model=profile,kg=mass,cap_Nm=torque_limit,dt_s=dt,slew_deg_s=rate,soft_s=soft,
        init_COM_mm=z[0]*1e3,min_COM_mm=z.min()*1e3,max_COM_mm=z.max()*1e3,
        max_tilt_deg=h['tilt'].max(),max_speed_rad_s=abs(h['speed']).max(),max_speed_positive_work_rad_s=np.max(np.where(h['tau']*h['speed']>0,abs(h['speed']),0)),
        limit_excess_deg=np.degrees(overshoot.max()),n_outside_walk=int(np.any((q<bounds[:,0])|(q>bounds[:,1]),1).sum()),
        max_axis_cap_pct=100.*np.max((abs(h['tau'])>torque_limit-1e-6).mean(0)),max_actual_Nm=abs(h['tau']).max(),
        max_nonfoot_ground_N=h['body'].max(),max_internal_N=h['internal'].max(),peak_load_N=h['force'].max(),roll_pitch_end_deg=h['tilt'][-rest:].max(),
        final_com_dz_mm=(z[-rest:].mean()-z[0])*1e3,
        final_drift_mm=np.linalg.norm(h['com'][-1,:2]-h['com'][0,:2])*1e3,final_peak_qspeed=abs(h['speed'][-rest:]).max(),
        settled=bool(h['tilt'][-rest:].max()<3 and abs(z[-rest:].mean()-z[0])<.003 and abs(h['speed'][-rest:]).max()<.2 and h['body'].max()<1.),
        event=ev,num_episodes=len(events))
    return result,h
def digest(r):
    e=r['event'] or {}
    return [r['kind'],r['mass_profile'],r['model'],round(r['slew_deg_s']),*(round(e.get(k,0),3) for k in ('air_ms','clear_mm','rise_mm','v0_m_s','land_peak_N')),*(round(r[k],3) for k in ('max_speed_rad_s','limit_excess_deg','max_tilt_deg','final_drift_mm','peak_load_N')),r['settled']]
if __name__=='__main__':
    for arg in sys.argv[1:] or ['quad_jump/120','quad_jump/240','quad_jump/360','biped_jump/low']:
        k='biped' if 'biped' in arg else 'quad'
        a=np.load(D/(arg+'.npz'))['ctrl']
        for p in ['ideal','bounded','smooth']:
            r,h=replay(k,a,p)
            print(*digest(r),flush=True)
            save(D/'data'/f"{k}_{Path(arg).name}_{p}.json",r)
