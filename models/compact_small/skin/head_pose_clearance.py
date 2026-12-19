from pathlib import Path
import sys,json,numpy as np
root=Path(__file__).resolve().parents[2];sys.path.insert(0,str(root/'compact_small/frame'))
from verify import *
from replay import pose_list
s=read(OUT/'placement.json');j=s['joints'];parts=items_for(j);c=Checker(j,parts)
names={'head_carrier','head_yaw_roll','head_pitch_yaw'}
c.indices=np.array([(a,b) for a,b in c.indices if parts[a]['name'] in names or parts[b]['name'] in names])
poses=[('zero',{})]
baseline=read(root/'compact/outputs/frame/motion-check.json')['isolated']
for k in j:
 lo,hi=[baseline[k][ss]['last_clear_test_deg'] for ss in ['-1','1']]
 for d in sorted(set(range(lo,hi+1,2))|{lo,hi}):
  if d:poses.append((k,{k:d}))
old=read(OUT/'replay-baseline.json')
for a,group in pose_list(j).items():
 for i,p in enumerate(group):
  if not old[a][i]:poses.append((a,p))
hits=[]
for tag,p in poses:
 h=c.collisions(p)
 if h:hits.append(dict(tag=tag,pose=p,pairs=h))
from collections import Counter
import hashlib
report=dict(method='Actual triangle pair proximity using the released scene and all three strengthened head links. Isolated joints sampled every two degrees across the previously clear limits with endpoints included, plus all previously clear random coupled poses. A repeatable supplemental head test alongside the full model sweep.',checked_poses=len(poses),tested_by_group=dict(Counter(key for key,q in poses)),contacts=hits,
    mesh_sha256={name:hashlib.sha256((OUT/s['links'][name]['mesh']).read_bytes()).hexdigest() for name in sorted(names)})
(OUT.parent/'validation/head_joint_replay.json').write_text(json.dumps(report,indent=2)+'\n')
print(len(poses),'poses,',len(hits),'with contact',flush=True)
