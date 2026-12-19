"""Free-base tests with smooth 50 Hz targets and gravity compensation. No agent or external support."""
import tempfile,sys
from poses import pose,m,addr,names,T,D,walk,cap,np,Path,json
from verify_walk import replay

def test(name,bend,nod,pan=0,period=4):
    dt=.02
    curve=np.arange(0,period+2,dt)
    u=np.clip((curve-1)/period,0.,1.)
    smooth=.5-.5*np.cos(u*2*np.pi)
    turn=np.sin(2*np.pi*u)**3
    trajectory=[pose(bend*s/2,bend*s,nod*t,pan*t) for s,t in zip(smooth,turn)]
    assert all(row['support_polygon'] and row['within_torque'] and row['within_joint_boxes'] and row['ctrl_in_range'] and not row['cad_hit'] for row in trajectory)
    ctrl=np.array([row['control_rad'] for row in trajectory])
    with tempfile.TemporaryDirectory() as tmp:
        path=Path(tmp)
        np.savez_compressed(path/'ctrl.npz',ctrl=ctrl,dt=dt)
        report=replay(T/'model/scene.xml',path/'ctrl.npz',path/'motion',cad_every=1)
        with np.load(path/'motion.npz') as a:
            q=a['qpos'][:,addr]
            within=(q>=walk[:,0]-1.e-9)&(q<=walk[:,1]+1.e-9)
            tau=np.abs(a['torque_Nm'])
            delta=a['sole'][:,:,:2]-a['sole'][0,:,:2]
            target=np.array([x['target_deg'] for x in trajectory])
            report.update(desired_deg=dict(bend=bend,nod=nod,pan=pan),period_s=period,order=names,
                min_load_N_after_0p5s=a['loads'][500:].min(axis=0).tolist(),
                min_q_deg=np.degrees(q.min(axis=0)).tolist(),max_q_deg=np.degrees(q.max(axis=0)).tolist(),
                error_deg_at_end_of_each_command=np.max(abs(np.degrees(q[20::20])-target),axis=0).tolist(),
                max_foot_xy_drift_mm=float(np.linalg.norm(delta,axis=-1).max()*1e3),
                root_z_dip_mm=float((a['qpos'][0,2]-a['qpos'][:,2].min())*1e3),
                peak_Nm=tau.max(axis=0).tolist(),saturated_frames=(tau>=cap-1.e-6).sum(axis=0).tolist(),
                outside_walk_axes=[k for k,ok in zip(names,within.all(axis=0)) if not ok])
        (D/'motions').mkdir(exist_ok=True)
        (D/'motions'/(name+'.json')).write_text(json.dumps(report,indent=2)+'\n')
        print(name,report['first_fall_s'],round(report['max_tilt_from_reference_deg'],3),round(report['max_abs_torque_Nm'],4),np.round(np.array(report['max_q_deg'])[[3,6,7]],3),np.round(report['min_load_N_after_0p5s'],3),report['outside_walk_axes'],report['CAD']['with_overlap'],flush=True)
if __name__=='__main__':
    cases={'nod':(0,4),'bend':(10,0),'combo':(10,4,2),'deeper':(30,0),'quick':(30,0,0,.9)}
    for k in sys.argv[1:] or cases:
        test(k,*cases[k])
