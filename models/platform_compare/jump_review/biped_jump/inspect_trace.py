"""Exact reproduction: commanded targets from stand, actuator and ground forces, CAD clearance, COM."""
from pathlib import Path
import sys, json
D=Path(__file__).resolve().parent
sys.path.insert(0,str(D.parents[1]))
from bench import World,DT,N,SLEW,CAP,mj,np,sha
def evaluate(ctrl,identifier,model=None,taper=False,scenario=None,write=False,cad=False):
    world=World('biped')
    m,d=world.model,world.data
    if scenario is not None:scenario(m,d)
    if model is not None:
        m=model;d=mj.MjData(m);mj.mj_resetDataKeyframe(m,d,m.key('stand').id);mj.mj_forward(m,d)
        world.model=m;world.data=d
    speed0=73*2*np.pi/60
    mesh=[]
    for side in world.feet:
        i=m.geom('vis_'+side+'_foot').id;idx=m.geom_dataid[i]
        a=m.mesh_vertadr[idx]
        verts=m.mesh_vert[a:a+m.mesh_vertnum[idx]].astype(float)
        mesh.append((i,verts))
    u0=m.key_ctrl[world.key]
    slew=np.max(abs(np.diff(np.vstack((u0,ctrl)),axis=0)))/.02
    assert slew<=np.radians(360)+1.e-6
    assert np.all(ctrl>=world.lo) and np.all(ctrl<=world.hi)
    n=N*len(ctrl)
    X={k:np.empty((n,l)) for k,l in dict(ground=2,clearance=2,com=3,vel=3,u=10,tau=10,q=17,qd=16,tilt=1,other=1,coll=1).items()}
    for i in range(n):
        d.ctrl[:]=ctrl[i//N]
        X['q'][i]=d.qpos;X['qd'][i]=d.qvel
        if taper:
            vel=d.qvel[6:]
            eff=np.clip(3*CAP*(1-abs(vel)/speed0),0,CAP)
            m.actuator_forcerange[:,0]=np.where(vel<0,-eff,-CAP)
            m.actuator_forcerange[:,1]=np.where(vel>0,eff,CAP)
        mj.mj_step(m,d);mj.mj_subtreeVel(m,d)
        X['ground'][i],X['other'][i]=world.loads()
        X['coll'][i]=sum(int(world.ground not in c.geom) for c in d.contact)
        X['com'][i]=d.subtree_com[world.body]
        X['vel'][i]=d.subtree_linvel[world.body]
        X['u'][i]=d.ctrl;X['tau'][i]=d.actuator_force
        X['tilt'][i]=np.degrees(np.arccos(np.clip(np.dot(d.xmat[world.body].reshape(3,3)[:,2],world.initial_R[:,2]),-1.,1.)))
        for j,(index,vertices) in enumerate(mesh):
            X['clearance'][i,j]=d.geom_xpos[index,2]+(vertices@d.geom_xmat[index,6:9]).min()
    # Derive COM velocity from coordinates (subtree velocity following mj_step mixes post-step velocities with pre-step transforms).
    t=np.arange(n)*DT;z=X['com'][:,2];vz=np.gradient(z,DT)
    ground=X['ground'].sum(1)
    h=X['clearance'].min(1)
    free=(ground<1e-7)&(X['other'][:,0]<1e-7)&(t>=.3)
    edge=np.diff(np.r_[False,free,False].astype(int))
    hops=[]
    for a,b in zip(np.flatnonzero(edge==1),np.flatnonzero(edge==-1)):
        if b>=n:continue
        v0=vz[a]
        if b-a>=5:v0=np.polyfit(t[a:b]-t[a],z[a:b],2)[1]
        hops.append(dict(start_ms=int(a),duration_ms=int(b-a),peak_clear_mm=float(1000*h[a:b].max()),peak_rise_mm=float(1000*(z[a:b].max()-z[a])),takeoff_velocity_m_s=float(v0),touchdown_N=float(ground[b:min(n,b+60)].max())))
    com0=X['com'][300];ref=X['q'][300]
    q=X['q'][:,7:]
    lo,hi=m.jnt_range[world.j].T
    dev=np.max(np.maximum(lo-q,q-hi),axis=1)
    walk=np.max(np.maximum(world.limits[:,0]-q,q-world.limits[:,1]),axis=1)
    r=dict(scene_sha256=sha(world.dir/'scene.xml'),kind=identifier,taper=taper,n_step=n,total_mass_kg=float(m.body_mass.sum()),slew_deg_s=float(np.degrees(slew)),
       all_flights=hops,max_clearance_mm=float(1000*h.max()),min_clearance_mm=float(X['clearance'].min()*1000),max_com_up_m_s=float(vz.max()),
       com_start_mm=float(com0[2]*1e3),com_min_mm=float(z.min()*1000),com_max_mm=float(z.max()*1000),com_end_mm=float(z[-1]*1000),
       max_horizontal_shift_mm=float(np.max(np.linalg.norm(X['com'][:,:2]-com0[:2],axis=1))*1000),
       max_tilt_deg=float(X['tilt'].max()),end_tilt_deg=float(X['tilt'][-1,0]),peak_ground_N=float(ground[300:].max()),min_ground_N=float(ground[300:].min()),
       max_other_N=float(X['other'].max()),self_contacts=int(np.count_nonzero(X['coll'])),
       limits_excess_deg=float(np.degrees(max(0,dev.max()))),walk_excess_deg=float(np.degrees(max(0,walk.max()))),
       q_min_deg=np.degrees(q.min(0)).round(4).tolist(),q_max_deg=np.degrees(q.max(0)).round(4).tolist(),peak_qd=float(abs(X['qd'][:,6:]).max()),
       peak_motoring_speed_rad_s=float(np.max(abs(X['qd'][:,6:])*(X['qd'][:,6:]*X['tau']>0))),
       max_torque_Nm=float(abs(X['tau']).max()),saturated_ms=np.sum(abs(X['tau'])>=CAP-1e-7,axis=0).tolist(), end_std_mm=float(z[-400:].std()*1000),
       settled_end_loads_N=X['ground'][-300:].mean(0).tolist())
    if cad:
        from biped import audit
        audit.initguard();moving=np.flatnonzero((t>=.38)&(t<=1.95)); k,nn,hits=audit.audit((identifier,q[moving],moving))
        r.update(cad_samples=nn,cad_hit_samples=len(hits),cad_hit_examples=hits[:6])
    if write:
        np.savez_compressed(D/(identifier+'_trace.npz'),t=t,ctrl=ctrl,**X)
        (D/(identifier+'.json')).write_text(json.dumps(r,indent=2)+'\n')
    return r,dict(X,t=t,vz=vz)
if __name__=='__main__':
    for case in sys.argv[1:]:
        raw=case.removesuffix('_taper')
        r,h=evaluate(np.load(D/f'{raw}.npz')['ctrl'],case,taper=raw!=case,write=True)
        print(json.dumps(r,indent=1))
