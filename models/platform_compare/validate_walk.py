"""Replay the command streams at 1 kHz. Validate whole-foot clearance, contacts and joint loads."""
from bench import World,ROOT,write,np,mj,N,DT,CAP,sha
from geometry import Geometry
from collections import Counter
import sys
def check(kind):
    world=World(kind)
    m,d=world.model,world.data
    source=ROOT/'results'/kind
    with np.load(source/'walk.npz') as h:
        u=h['ctrl'][1:];q=h['qpos'];torque=h['applied_ms']
    assert len(u)==1000
    geo=Geometry(kind) if kind=='quad' else None
    samples=len(u)*N
    forces=np.empty((samples,len(world.sites)))
    xyz=np.empty((samples,len(world.sites),3));lowest=np.empty_like(forces)
    outside=0;slips=[];penetrations=Counter()
    if kind=='biped':
        mesh=[]
        for side in world.feet:
            i=m.geom('vis_'+side+'_foot').id;idx=m.geom_dataid[i]
            a=m.mesh_vertadr[idx]
            verts=m.mesh_vert[a:a+m.mesh_vertnum[idx]].astype(float)
            mesh.append((i,verts))
    tau=np.empty((samples,m.nu));vel=np.empty_like(tau);speed=np.empty_like(tau)
    max_error=0.;buf=np.zeros(6);spatial=np.zeros(6);all_slip=0.;all_load=0.
    for i in range(samples):
        d.ctrl[:]=u[i//N]
        vel[i]=d.qvel[world.va]
        mj.mj_step(m,d)
        tau[i]=d.actuator_force
        if i%N==N-1:max_error=max(max_error,float(abs(q[(i+1)//N]-d.qpos).max()))
        # Contact frame and kinematic transforms describe the start of this substep.
        forces[i],_=world.loads()
        xyz[i]=d.site_xpos[world.sites]
        if kind=='quad':
            lowest[i]=xyz[i,:,2]-.014
            if i==0:penetrations.update([' / '.join(pair) for pair in geo.check(q[0])])
            penetrations.update([' / '.join(pair) for pair in geo.check(d.qpos)])
        else:
            for j,(index,vertices) in enumerate(mesh):
                lowest[i,j]=d.geom_xpos[index,2]+(vertices@d.geom_xmat[index,6:9]).min()
        for idx,contact in enumerate(d.contact):
            a,b=contact.geom
            if a==world.ground and b in world.map:g=b
            elif b==world.ground and a in world.map:g=a
            else:continue
            mj.mj_contactForce(m,d,idx,buf)
            if buf[0]<=0:continue
            mj.mj_objectVelocity(m,d,mj.mjtObj.mjOBJ_GEOM,g,spatial,0)
            v=spatial[3:]+np.cross(spatial[:3],contact.pos-d.geom_xpos[g])
            all_slip+=np.linalg.norm(v[:2])*buf[0];all_load+=buf[0]
        state=d.qpos[world.qa]
        outside+=int(np.any((state<world.limits[:,0]-1e-8)|(state>world.limits[:,1]+1e-8)))
    assert max_error<1e-8 and abs(tau-torque.reshape(samples,m.nu)).max()<1e-6
    swings=[]
    for j in range(len(world.sites)):
        off=forces[:,j]<1.
        edges=np.diff(np.r_[False,off,False].astype(int))
        for a,b in zip(np.flatnonzero(edges==1),np.flatnonzero(edges==-1)):
            if a==0 or b>=samples or b-a<25:continue
            peak=lowest[a:b,j].max()*1000.
            gain=(xyz[b,j,0]-xyz[a,j,0])*1000.
            if gain<4. or peak<1.5:continue
            swings.append({'foot':world.feet[j],'rise_mm':peak,'dx_mm':gain,'at_s':a*.001,'land_s':b*.001})
    swings.sort(key=lambda e:e['at_s'])
    nstep=[sum(s['foot']==k for s in swings) for k in world.feet]
    med=[float(np.median([s['rise_mm'] for s in swings if s['foot']==k])) if n else None for k,n in zip(world.feet,nstep)]
    k=int(1/DT)
    x=np.cumsum(np.vstack([np.zeros(m.nu),tau**2]),axis=0)
    rms=np.sqrt((x[k:]-x[:-k])/k)
    result=dict(trajectory_sha256=sha(source/'walk.npz'),max_sampled_qpos_error=max_error,
                ms_samples=samples,order=world.order,foot_order=world.feet,forward_counts=nstep,
                median_whole_foot_clearance_mm=med,contact_weighted_slip_mm_s=all_slip/all_load*1000.,
                joint_samples_outside_walk_box=outside,mean_positive_joint_power_W=np.maximum(tau*vel,0.).sum(1).mean(),
                one_second_max_rms_Nm=rms.max(0).tolist(),speed_abs_rad_s=abs(vel).max(0).tolist(),
                peak_torque_Nm=abs(tau).max(0).tolist(),max_ms_force_N=forces.max(0).tolist(),
                quad_cad_samples=0 if geo is None else samples+1,quad_collisions=dict(penetrations))
    write(source/'verified_walk.json',result);write(source/'verified_swings.json',swings)
    print(kind,nstep,med,all_slip/all_load*1000.,outside,rms.max(),abs(tau).max(),penetrations,flush=True)
if __name__=='__main__':
    for kind in sys.argv[1:] or ['quad','biped']:check(kind)
