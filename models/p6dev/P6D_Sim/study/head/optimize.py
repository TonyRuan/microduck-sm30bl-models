"""Discrete window shape selection against baseline voxel strain energy maps."""
from strain import *
from scipy.optimize import milp,Bounds,LinearConstraint
from collections import defaultdict
def solve(s,meshes=(1.25,),limits=(3.,6.)):
 data=[]
 for dx in meshes:
  npz=np.load(D.parent/'struct'/f'strain_{s}_{dx}.npz')
  data.append((npz['v'],npz['e']))
 a,X=layout(s);A=solid(a.copy().apply_transform(X))
 keys=list(windows(s))
 records=[]
 for ki,k in enumerate(keys):
  w=windows(s)[k]
  axis=2 if k in ('fore_cheek','aft_cheek','lower_aft','mid_cheek','rear_dorsal')else 1
  v=np.asarray(mesh(w).vertices[:,[0,axis]])*[1,-1 if axis==1 and s=='R'else 1]
  low=v.min(0);high=v.max(0);dim=high-low
  candidates=[None]
  if k in ('fore_cheek','aft_cheek','brow','far_crown','rear_crown','central_crown','mid_cheek'):
   for wx,wy in [(1,.75),(.75,1),(.58,1),(1,.58),(.72,.7),(.53,.6),(1,.4),(.4,1),(.44,.43)]:
    d=dim*[wx,wy]
    if d.min()<6.5 or d.max()<10:continue
    for f in [[0,0],[1,1],[0,1],[1,0],[.5,.5]]:
     lo=low+(dim-d)*f
     trim=[*map(float,lo),*map(float,lo+d),min(d.min()*.4,4.2)]
     if trim not in candidates:candidates.append(trim)
  for trim in candidates:
   choice={k:trim}
   try:c=windows(s,selection=choice)[k]
   except AssertionError:continue
   sections=[]
   for pts,energy in data:sections.extend(energy[inclusions(c,pts)].sum(0)*100)
   # Rank candidate removal volume by the mean of grid approximations. Exact metrics checked after selection.
   vol=np.mean([dx**3*np.sum(inclusions(c,pts)) for dx,(pts,energy) in zip(meshes,data)])
   if trim is None:vol=(A^c).volume()
   if vol<115:continue
   records.append(dict(k=k,i=ki,trim=trim,vol=float(vol),energies=sections))
 print('variants',s,len(records),flush=True)
 for lim in limits:
  bad=set()
  for _ in range(15):
   # Small cut penalty avoids degenerate vents with many FDM retractions.
   cost=np.array([-r['vol']+60 if i not in bad else 1e5 for i,r in enumerate(records)])
   e=np.array([r['energies'] for r in records]).T
   group=np.eye(len(keys))[[r['i'] for r in records]].T
   res=milp(cost,integrality=1,bounds=Bounds(0,1),constraints=[LinearConstraint(group,0,1),LinearConstraint(e,-np.inf,lim)],options=dict(time_limit=2))
   chosen=np.flatnonzero(res.x>.5)
   opt={records[i]['k']:records[i]['trim']for i in chosen}
   W=windows(s,selection=opt)
   nbad=len(bad)
   for i in chosen:
    k=records[i]['k'];C=W[k];v=A^C
    if len(v.decompose())!=1 or v.volume()<110:bad.add(i)
    inflated=windows(s,-2.6,opt)[k]
    if (A-inflated).genus()!=A.genus()+1:bad.add(i)
   if len(bad)>nbad:continue
   # Direct from original print mesh, same rotation fit as nominal.
   u=solid(a)
   Y=np.linalg.inv(X)
   cut=md.Manifold.batch_boolean(list(W.values()),md.OpType.Add).transform(Y[:3])
   c=u-cut
   raw=mesh(c).export(file_type='stl')
   b=tr.load_mesh(BytesIO(raw),file_type='stl')
   if not b.is_volume or b.euler_number!=a.euler_number-2*len(W):
    for i in chosen:
     k=records[i]['k'];z=mesh(u-W[k].transform(Y[:3])).export(file_type='stl')
     if not tr.load_mesh(BytesIO(z),file_type='stl').is_volume:bad.add(i)
    if nbad!=len(bad):continue
    raise ValueError('invalid')
   assert b.body_count==1
   folder=D/('energy_'+'_'.join(str(dx)for dx in meshes)+'_'+str(lim))
   folder.mkdir(exist_ok=True)
   (folder/f'head_{s}.stl').write_bytes(raw)
   rec=dict(windows=opt,baseline_energy_pct=e[:,chosen].sum(1).tolist(),n_options=len(records),removed_mm3=a.volume-b.volume)
   (folder/f'head_{s}.json').write_text(json.dumps(rec,indent=2))
   print(s,lim,round(a.volume-b.volume),list(opt.keys()),e[:,chosen].sum(1).round(2),flush=True)
   break
if __name__=='__main__':
 import sys
 for s in 'LR':solve(s,tuple(map(float,sys.argv[1:])) or (1.25,))
