"""P6C nominal kinematic ground envelopes, coordinates in the original assembly frame."""
from pathlib import Path
import sys
H=Path(__file__).resolve().parent
P=H.parent/'P6C'
sys.path.insert(0,str(P/'P6/geom'))
from cadcheck import *
g=Guard(P/'P6/simulation/seat.xml')
stats={}
for part in ('head_L','head_R','face'):
 name,j,v,f=g.raw[g.names.index(part)]
 u,inv=np.unique(v,axis=0,return_inverse=True)
 stats[part]=dict(v=u,f=inv.reshape(-1,3),gap=np.ones((2,len(u)))*999.,sup=g.surf[g.names.index(part)])
for path in sorted((P/'out/nominal_new').glob('*.npz')):
 a=load(path);R,t=g.fk(a);up=Rotation.from_quat(np.roll(a[:,3:7],-1,axis=1)).as_matrix()[:,2]
 local=np.einsum('bi,bij->bj',up,R[:,9]);z=1000*a[:,2]+np.einsum('bi,bi->b',up,t[:,9]-g.origin)
 cad=json.loads(path.with_name(path.stem+'_cad.json').read_text())
 for k,row in stats.items():
  lowest=np.concatenate([(local[s:s+256]@row['sup'].T).min(axis=1)for s in range(0,len(z),256)])+z
  if k in cad['ground_near']:assert abs(min(lowest)-cad['ground_near'][k]['min_z_mm'])<1e-5
  for n,mask in enumerate((np.arange(len(z))<2000,np.arange(len(z))>=2000)):
   ids=np.where((lowest<=.5)&mask)[0]
   for ll in range(0,len(ids),128):
    q=ids[ll:ll+128];row['gap'][n]=np.minimum(row['gap'][n],(local[q]@row['v'].T+z[q,None]).min(axis=0))
  print(path.stem,k,round(float(lowest.min()),2),sum(lowest[2000:]<=0),flush=True)
for k,row in stats.items():
 np.savez(H/(k+'.npz'),v=row['v'],f=row['f'],gap=row['gap'])
 v=row['v'][row['gap'].min(0)<=.5]
 if len(v):print(k,len(v),v.min(0),v.max(0))
