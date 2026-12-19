"""Minimum vertex clearance in supplied P6C trajectories (1 ms), excluding no phases."""
from pathlib import Path
import sys,json
D=Path(__file__).resolve().parent
P=D.parents[1]/'P6C'
sys.path.insert(0,str(P/'P6/geom'))
from cadcheck import Guard, load, np, Rotation
g=Guard(P/'P6/simulation/seat.xml')
k='lower_bill';i=g.names.index(k); _,j,v,f=g.raw[i]; v=np.unique(v,axis=0); sup=g.surf[i]
def run():
 stats={}; gap=np.full((2,len(v)),np.inf); root=[]
 for path in sorted((P/'out/nominal_new').glob('*.npz')):
  a=load(path);R,t=g.fk(a);up=Rotation.from_quat(np.roll(a[:,3:7],-1,axis=1)).as_matrix()[:,2]
  local=np.einsum('bi,bij->bj',up,R[:,j]);z=1000*a[:,2]+np.einsum('bi,bi->b',up,t[:,j]-g.origin)
  cad=json.loads(path.with_name(path.stem+'_cad.json').read_text())
  lowest=np.concatenate([(local[s:s+256]@sup.T).min(axis=1)for s in range(0,len(z),256)])+z
  if k in cad['ground_near']:assert abs(min(lowest)-cad['ground_near'][k]['min_z_mm'])<1e-5
  for n,ids in enumerate((np.arange(2000),np.arange(2000,len(z)))):
   for q in np.array_split(ids,max(1,len(ids)//96)):
    gap[n]=np.minimum(gap[n],(local[q]@v.T+z[q,None]).min(axis=0))
  print(path.stem,j,round(float(lowest.min()),2),sum(lowest[2000:]<=0),flush=True)
  stats[path.stem]={'n':len(a),'ground_mm':lowest.min(),'fall_on_ground_ms':int(sum(lowest[:2000]<=0)),'rise_on_ground_ms':int(sum(lowest[2000:]<=0))}
  root.append(np.c_[local,z])
 np.savez(D/'ground.npz',gap=gap,v=v,root=np.vstack(root))
 for threshold in (.5,1.,2.,3.,5.):
  q=v[gap.min(0)<=threshold]
  if len(q):print(threshold,len(q),q.min(0),q.max(0))
 (D/'ground.json').write_text(json.dumps(stats,indent=2))
if __name__=='__main__': run()
