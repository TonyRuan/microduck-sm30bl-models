from pathlib import Path
import json,numpy as np,trimesh as tm
D=Path(__file__).resolve().parent
G=D.parents[1]/'fit_42/training/cad_guard'
cfg=json.loads((G/'geometry.json').read_text()); cc=cfg['components'];jj=cfg['joints']; names=[c['name']for c in cc]
arr=np.load(G/'triangles.npz')
dx=52.85902;dz=218.247952
off=np.array([dx,0,dz])
def read(k):
 i=names.index(k);return tm.Trimesh(arr[f'v{i}']-off,arr[f'f{i}'])
if __name__=='__main__':
 for name in ['neck_pitch/F03_drive_cheek','neck_pitch/REF_SM30BL_horn','neck_pitch/moving_hardware','neck_pitch/F02_moving_fork','neck_front','neck_pitch/fixed_positive_port_heads']:
  m=read(name);print(name,m.bounds.round(2))
  if name in ['neck_front','neck_pitch/fixed_positive_port_heads']:
   for h in m.split():print(h.bounds.round(2))
   for z in [14,18,20,22,26,30,34,37,40,43,47,51,55,62]:
    path=m.section([0,0,1],[0,0,z]);print(z,path.bounds[:,:2].round(1).flatten() if path else None)
  if 'F0' in name or 'horn' in name:
   for y in [26,27,29.5,30.39]:
    p=m.section([0,1,0],[0,y,0])
    if p:print(y,[(np.round((a.min(0)+a.max(0))[[0,2]]*.5,2).tolist(),np.round(np.ptp(a,axis=0)[[0,2]],1).tolist()) for a in p.discrete][:9])
  if 'moving_hard' in name:
   for h in m.split():print(h.bounds.round(2).flatten())
