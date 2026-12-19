from pathlib import Path
import sys,json,trimesh as tm,numpy as np,fcl
R=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(R/'training'))
from cad_guard import CadGuard
g=CadGuard(); selected=[]
for name in g.names:
    if '/' in name:continue
    src=R/'revisions'/(name+'.stl')
    if name in ('left_yaw_roll','right_yaw_roll'):
        src=R/'paths/yaw'/(name+'.stl')
        selected.append(g.names.index(name))
    if not src.is_file():continue
    t=tm.load_mesh(src);i=g.names.index(name);obj=fcl.BVHModel()
    obj.beginModel(len(t.vertices),len(t.faces));obj.addSubModel(np.ascontiguousarray(t.vertices),np.ascontiguousarray(t.faces,dtype=np.int32));obj.endModel()
    g.objects[i]=fcl.CollisionObject(obj)
    g.mid[i]=t.bounds.mean(0);g.half[i]=t.extents/2
g.pairs=g.pairs[np.isin(g.pairs,selected).any(1)]
records=[]
def sweep(q):
    h=g.contacts(np.radians(q))
    if h:records.append((q.tolist(),h))
for i in (0,1,2,10,11,12):
    limits=json.loads((R/'training/model/parameters.json').read_text())['joints'][g.joint_names[i]]['joint_range_deg']
    for a in np.arange(limits[0],limits[1]+.01,.5):sweep(np.eye(15)[i]*a)
    print(i,'single',len(records),records[:1],flush=True);records.clear()
lim=json.loads((R/'training/model/walk_limits_deg.json').read_text())
L=np.array([lim[k] for k in g.joint_names]);rng=np.random.default_rng(714)
for q in np.where(rng.integers(2,size=(512,15)),L[:,0],L[:,1]):sweep(q)
print('Walking corners',len(records),records[:1],flush=True)
