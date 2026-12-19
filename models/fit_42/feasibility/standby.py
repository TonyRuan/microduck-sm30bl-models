"""Test a reversible low idle on the unmodified robot. No change to the training task."""
from poses import pose,d,T,D,mj,addr,cap,np,json,Path,m,walk
from stance import extent
from verify_walk import replay
import tempfile
def trial(hip,knee,head,folder):
    times=np.arange(0.,6.,.02)
    u=np.minimum(np.clip((times-1.)/1.5,0.,1.),np.clip((5.-times)/1.5,0.,1.))
    s=.5-.5*np.cos(np.pi*u)
    targets=[pose(hip*a,knee*a,head*a) for a in s]
    assert all(r['within_torque'] and r['within_joint_boxes'] and r['within_walk_box'] and r['ctrl_in_range'] and r['support_polygon'] and not r['cad_hit'] for r in targets)
    path=Path(folder)
    np.savez_compressed(path/'ctrl.npz',ctrl=[r['control_rad'] for r in targets],dt=.02)
    report=replay(T/'model/scene.xml',path/'ctrl.npz',path/'probe',cad_every=20)
    with np.load(path/'probe.npz') as data:
        q=data['qpos'][:,addr]
        flat=(data['t']>=2.8)&(data['t']<3.5)
        outlines=[]
        for qp in data['qpos'][flat][::10]:
            d.qpos[:]=qp;mj.mj_forward(m,d);outlines.append(extent(d))
        tau=np.abs(data['torque_Nm'])
        report.update(desired=targets[150],settled_mean_height_width_depth_mm=np.mean(outlines,0).tolist(),settled_knee_mean_abs_Nm=tau[flat].mean(axis=0)[[3,13]].tolist(),settled_q_deg=np.degrees(q[flat].mean(axis=0)).tolist(),
        outside_walk_frames=int(np.sum(np.any((q<walk[:,0])|(q>walk[:,1]),axis=1))),peak_after_1s_Nm=tau[1000:].max(axis=0).tolist(),min_foot_load_after_1s_N=float(data['loads'][1000:].min()),max_foot_drift_mm=float(np.linalg.norm(data['sole'][:,:,:2]-data['sole'][0,:,:2],axis=-1).max()*1000))
    return report
with tempfile.TemporaryDirectory() as tmp:
    results={'original':trial(0,0,0,tmp),'low':trial(-2,7,4,tmp)}
    for key,r in results.items():
        print(key,r['settled_mean_height_width_depth_mm'],r['settled_knee_mean_abs_Nm'],r['outside_walk_frames'],max(r['peak_after_1s_Nm']),r['CAD'],r['min_foot_load_after_1s_N'],r['max_foot_drift_mm'])
    (D/'standby.json').write_text(json.dumps(results,indent=2)+'\n')
