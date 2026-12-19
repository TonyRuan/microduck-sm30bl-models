"""Fully independent 3D filtered fields for three bridges and two neck links."""
from pathlib import Path
import sys
U=Path(__file__).resolve().parent
N=U.parents[1]/'alltop/neck'
sys.path.insert(0,str(N))
import solver,extract as ex
from system_base import *
from scipy.linalg import eigvalsh
import gc
FDM=N.parent/'P6G_FDM'
OUT=U/'volume';OUT.mkdir(exist_ok=True)
def prior(k):
 if k.startswith('neck'):return loadpart(k)
 return tm.load(FDM/f'print/{k}.stl').apply_transform(np.array(read(N/'summary.json')[k]['print_to_assembly']))
def makeblank(k):
 if k.startswith('neck'):
  # Reopen the entire 1.05 mm groove inside the original U-channel.
  sign=1 if k=='neck_front' else -1
  lo=75.63942 if sign==1 else 28.53942
  sl=-6.34988/35.
  channel=md.Manifold.cube([1.27,9.84,34.8]).translate([-.232,-7.92,242.1])
  channel=channel.transform([[sign,0,sl,lo-sl*242],[0,1,0,0],[0,0,1,0]])
  return mesh(solid(loadpart(k))+channel)
 if k=='head_yaw_roll':
  v=solid(fromnpz(N/'extra/raw.npz'))
  d=np.load(N/'extra/small.npz')
  e=np.load(N/'arc.npz');h=float(e['h']);y=.99-e['delta'];y[[0,-1]]=-.6;y[:,[0,-1]]=-.6;y[:,:,[0,-1]]=-.6
  arc=isosurface(y,e['lo']+.5*h,h,.045)
  cut=isosurface(d['val'],d['lo']+.5*d['h'],float(d['h']),.031)
  return mesh(max((v-(arc+cut)).decompose(),key=lambda a:a.volume()))
 if k=='head_pitch_yaw':
  # Actual yaw envelope over the interference zone, not the old material layout.
  import ease
  tool=md.Manifold.cube([10,13,11]).translate([35.5,13.,339.])
  b=solid(makeblank('head_yaw_roll'));h=.13
  lo=np.array([34.,11.,337.]);hi=np.array([47.,27.,352.])
  edges=[np.arange(i,j,h)for i,j in zip(lo,hi)]
  occ=np.logical_or.reduce([grid(mesh(b.transform(ease.R(q))^tool),edges)for q in np.arange(-10.,8.1,1.)])
  delta=gaussian_filter((edt(~occ)-edt(occ))*h,.95)
  yy=.70-delta;yy[[0,-1]]=-1;yy[:,[0,-1]]=-1;yy[:,:,[0,-1]]=-1
  cutter=isosurface(yy,lo+.5*h,h,.025)
  assert (cutter^solid(gross(k))^ex.guards(k)).volume()<1e-4
  return mesh(max((solid(gross(k))-cutter).decompose(),key=lambda a:a.volume()))
 return fromnpz(N/'opened/gross.npz')
def stock(k):return fromnpz(OUT/f'stock_{k}.npz')
params0=[(1.28,.689,3.45),(1.04,.65,2.93),(1.34,.62,3.64),(.655,.727,1.8),(.655,.727,1.8)]
def compute(i):
 k=parts[i];m=makeblank(k);prev=prior(k)
 m=max(m.split(only_watertight=False,repair=False),key=lambda a:a.volume)
 print(k,'stock',m.volume,prev.volume,m.body_count,m.is_volume,flush=True)
 assert m.is_volume and m.body_count==1
 np.savez_compressed(OUT/f'stock_{k}.npz',v=m.vertices,f=m.faces)
 solver.params[k]=params0[i]
 solver.gross=stock;solver.loadpart=prior;solver.spectral=True;solver.out=OUT
 sol=solver.Opt(k,*params0[i][1:]);sol.solve()
if __name__=='__main__':
 for v in sys.argv[1:]:compute(int(v));gc.collect()
