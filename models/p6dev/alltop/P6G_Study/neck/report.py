from validate import *
from extract import guards
from pathlib import Path
import shutil
pick=dict(head_carrier='o49',head_pitch_yaw='ease',head_yaw_roll='p1',neck_front='w04',neck_rear='w04')
def single(k,t):
 raw=path(k,t);target=D/'print'/raw.name
 f=path(k,'bed');f.parent.mkdir(exist_ok=True)
 q=tm.load(raw);z=float(q.bounds[0,2]);q.vertices[:,2]-=z;q.export(f)
 T=pose(k)@tm.transformations.translation_matrix([0,0,z])
 rr=read(D/'datum.json')if(D/'datum.json').exists()else{}
 rr[k]=dict(sha256=sha(f),print_to_assembly=T,source_sha256=sha(raw),offset_z_mm=-z)
 save(D/'datum.json',rr)
 assert tm.load(f).bounds[0,2]==0
 refstl=PR/f.name;T=located_pose(k,f);m=stl_world(k,f);old=stl_world(k,refstl)
 assert m.body_count==1 and m.is_volume
 print(k,'datum',tm.load(f).bounds[0],flush=True)
 c=solid(m);o=solid(old);g=guards(k)
 if k.startswith('neck_'):
  g+=md.Manifold.cube([300.,300.,242.]).translate([-150,-150,0])
  g+=md.Manifold.cube([300.,300.,300.]).translate([-150,-150,277.])
 added=(c-o);removed=(o-c)
 gain=added.volume();loss=removed.volume()
 # Compare the symmetric difference at both physical interfaces, the screw axes,
 # the complete end bosses and the stop. Tiny residuals are transformations of float32.
 protection_change=(added^g).volume()+(removed^g).volume()
 print(k,'restored',gain,'cut',loss,'guards',protection_change,flush=True)
 source='extra'if t=='p1'else 'opened'if t=='o49'else 'spectral'if k.startswith('head_')else 'field'
 tr=read(D/f'{source}/trace{k}.json')
 refs=run(k,['bed'],grids[k])['bed']
 min_ratio=min(min(q['combined_eigenvalues'])for q in refs)
 min_axis=min(min(q['axis_ratio'])for q in refs)
 mask=D/f'{source}/field{k}.npz'
 stats=dict(name=k,candidate=t,print_z_correction_mm=-z,method=('3D multiaxial generalized-compliance SIMP'if source in ('spectral','opened','extra')else '3D six-load SIMP, through-web projection + wider channel-edge ribs'),
  print_source_sha256=sha(refstl),print_sha256=sha(f),print_to_assembly=T,print_min_mm=tm.load(f).bounds[0],restored=(gain if source in ('spectral','opened','extra')else 0.),restored_mm3=(gain if source in ('spectral','opened','extra')else 0.),added_mm3=gain,removed_mm3=loss,original_volume_mm3=old.volume,stock_mm3=(fromnpz(D/'extra/raw.npz').volume if t=='p1'else fromnpz(D/'opened/gross.npz').volume if t=='o49'else gross(k).volume),volume_mm3=m.volume,volume_reduction=1.-m.volume/old.volume,interfaces_symmetric_difference_mm3=protection_change,
  min_ratio=min_ratio,min_axis_ratio=min_axis,checks=refs,density_npz=str(mask.relative_to(D)),density_sha256=sha(mask),iterations=len(tr['trace']),fd_relative_error=tr['fd_rel_error'],design_variable_count=int(tr['n']),filter_radius_mm=tr['radius'],load_modes=tr['spec']['cases'])
 print('Selected',k,t,'min_ratio',min_ratio,'axis',min_axis,flush=True)
 assert protection_change<.5
 shutil.copyfile(f,target)
 return stats
if __name__=='__main__':
 if "--before-hardware"in sys.argv:pick["head_yaw_roll"]="s63"
 report={}
 for k,t in pick.items():
  report[k]=single(k,t)
  save(D/'summary.json',report)
