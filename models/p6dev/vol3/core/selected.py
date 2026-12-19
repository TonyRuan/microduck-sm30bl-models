"""Recompute the final iso-surface, independent voxel checks and both exported frames."""
from progress import choices,copy
from verify import run
from surface import make
from optimize import here
for k,t in choices.items():
 info=make(k,t)
 assert info['max_interface_err']<.001 and info['entry']<.001
 q=here/'trial'/(k+'_%.4f'%t)
 for i in range(3):
  r=run(k,q,i)
  assert r['same_patch_sizes']and r['min_ratio']>=.95
 copy(k,t)
