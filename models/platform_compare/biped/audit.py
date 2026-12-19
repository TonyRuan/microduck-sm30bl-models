"""Replay paired tasks without changing the controller and check full-resolution CAD."""
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor
import hashlib,json,sys
import numpy as np
import mujoco as mj
D=Path(__file__).resolve().parent
T=D.parent
sys.path.insert(0,str(T))
from cad_guard import CadGuard
from bench import World,TESTS
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
def trace(world,name):
    case=TESTS[name];world.reset(case)
    q=[world.data.qpos[7:].copy()];ctrl=[]
    dt=20
    step=mj.mj_step
    def step_and_record(model,data):
        step(model,data)
        q.append(data.qpos[7:].copy())
    mj.mj_step=step_and_record
    try:
        for _ in range(round(case.seconds/.02)):
            _,_,u,_=world.advance();ctrl.append(u.copy())
            centre,yaw,tilt,loads,other,feet=world.sample()
            if tilt>np.pi/4 or centre[2]<.7*world.initial_com[2] or other>1:break
    finally:
        mj.mj_step=step
    return np.array(q),np.array(ctrl)

def initguard():
    global guard
    guard=CadGuard()
    blocks=json.loads((T/'cad_guard/geometry.json').read_text())['components']
    omit=set(list(guard.joint_names)[5:10])
    keep=np.array([b['motion'] not in omit and b['module'] not in omit for b in blocks])
    guard.pairs=guard.pairs[keep[guard.pairs].all(axis=1)]
def audit(item):
    name,poses,idx=item
    hits=[]
    for q,k in zip(poses,idx):
        h=guard.contacts(np.r_[q[:5],np.zeros(5),q[5:]])
        if h:hits.append((int(k),h))
    return name,len(idx),hits
def main():
    w=World('biped')
    limits=json.loads((D/'walk_limits_deg.json').read_text())
    b=np.array([limits[k] for k in w.order])
    hashes={k:sha(D/k) for k in ['scene.xml','pilot.py','gait.json','walk_limits_deg.json']}
    report=dict(files=hashes,cad_sha=sha(T/'cad_guard/triangles.npz'),order=w.order,results={})
    tasks=[]
    with ProcessPoolExecutor(3,initializer=initguard) as pool:
        for name in sys.argv[1:] or ['walk','fast','slow','turn','turn_r','stop','push','push_r','weak90','weak80','floor','combined','lag10','lag20']:
            q,u=trace(w,name)
            deg=np.degrees(q)
            excursion=np.maximum(np.maximum(deg-b[:,1],b[:,0]-deg),0.)
            step=1 if name=='walk' else 20
            idx=np.unique(np.r_[np.arange(0,len(q),step),np.flatnonzero(excursion.max(1)>0)])
            print(name,'outside',np.count_nonzero(excursion.max(1)>0),'CAD samples',len(idx),flush=True)
            report['results'][name]=dict(steps_ms=len(q)-1,ctrl_sha256=hashlib.sha256(u.tobytes()).hexdigest(),
               min_deg=deg.min(0).tolist(),max_deg=deg.max(0).tolist(),outside_walk_max_deg=excursion.max(0).tolist(),
               outside_walk_samples=int(np.count_nonzero(excursion.max(1)>0)),cad_stride_ms=step,cad_add_all_outside_walk=True,
               cad_checked=0,cad_intersections=0,first_hits=[])
            for i in range(0,len(idx),300):
                z=idx[i:i+300]
                tasks.append(pool.submit(audit,(name,q[z],z)))
        prev=None
        for task in tasks:
            name,n,h=task.result();r=report['results'][name]
            if prev is not None and prev!=name:print(prev,'done',report['results'][prev]['cad_intersections'],flush=True)
            prev=name
            r['cad_checked']+=n;r['cad_intersections']+=len(h)
            r['first_hits']=(r['first_hits']+h)[:6]
        print(name,'done',r['cad_intersections'])
    (D/'cad_audit.json').write_text(json.dumps(report,indent=2)+'\n')
if __name__=='__main__':main()
