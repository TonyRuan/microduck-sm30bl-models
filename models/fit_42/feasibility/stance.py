"""Full CAD mesh bounding sizes at CAD zero, standing, and sampled walking positions."""
from pathlib import Path
import json
import numpy as np
import mujoco as mj
D=Path(__file__).resolve().parent
T=D.parent/'training'
m=mj.MjModel.from_xml_path(str(T/'model/scene.xml'))
d=mj.MjData(m)
g=json.loads((T/'cad_guard/geometry.json').read_text())
cfg=json.loads((T/'model/parameters.json').read_text())
cloud={}
with np.load(T/'cad_guard/triangles.npz') as f:
    for i,c in enumerate(g['components']):
        name=c['motion']
        origin=g['joints'][name]['center'] if name else cfg['neutral_root_cad_mm']
        body=m.body(name+'_link' if name else 'torso').id
        cloud.setdefault(body,[]).append(f[f'v{i}']-origin)
cloud={b:np.vstack(v) for b,v in cloud.items()}
def extent(d=d):
    mj.mj_forward(m,d)
    R=d.xmat[m.body('torso').id].reshape(3,3)
    yaw=np.arctan2(R[1,0],R[0,0]);c,s=np.cos(yaw),np.sin(yaw)
    undo=np.array([[c,s,0],[-s,c,0],[0,0,1]])
    low=np.full(3,np.inf);high=-low
    for b,v in cloud.items():
        points=(undo@d.xmat[b].reshape(3,3))@v.T+(undo@d.xpos[b])[:,None]*1000
        low=np.minimum(low,points.min(axis=1));high=np.maximum(high,points.max(axis=1))
    return (high-low)[[2,1,0]]
if __name__=="__main__":
    zero=extent()
    assert np.max(abs(zero-[422.91,257.2,230.32]))<.015
    mj.mj_resetDataKeyframe(m,d,m.key('stand').id)
    stand=extent()
    with np.load(T/'results/verified.npz') as f:
        q=f["qpos"]
    samples=[]
    for row in q:
        d.qpos[:]=row;samples.append(extent())
    report=dict(unit='mm',order=['height','width','depth'],torso_yaw_removed=True,zero=zero.tolist(),stand=stand.tolist(),walk_dt_s=.001,walk_min=np.min(samples,0).tolist(),walk_max=np.max(samples,0).tolist(),walk_median=np.median(samples,0).tolist())
    print(report)
    report["pose_count"]=len(samples)
    report["max_height_s"]=float(np.argmax(np.array(samples)[:,0])*.001)
    report["sample_dt_s"]=.2
    report["walk_samples"]=np.array(samples[::200]).round(4).tolist()
    (D/'stance.json').write_text(json.dumps(report,indent=2)+'\n')
