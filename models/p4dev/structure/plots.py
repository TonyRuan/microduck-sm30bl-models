import numpy as np,trimesh as tm
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import sys,json
D=Path(__file__).resolve().parent;R=D.parents[1];P=R/'p3dev/MicroDuck_SM30BL_P3'
sys.path.insert(0,str(R/'compact_small/frame'))
from voxel import inside_grid
layout=json.loads((R/'compact_small/outputs/frame/placement.json').read_text())['links']
keys=['trunk','left_yaw_roll','left_roll_pitch','right_yaw_roll','right_roll_pitch']
if __name__=='__main__':
 fig,ax=plt.subplots(3,3,figsize=(14,12),dpi=90)
 for i,k in enumerate(keys[:3]):
  m=tm.load(P/'simulation/assets'/(k+'.stl'))
  edges=[np.arange(l-1,h+1,.55)for l,h in m.bounds.T]
  grid=inside_grid(m,edges)
  for j,z in enumerate([2,1,0]):
   x,y=[t for t in range(3) if z!=t]
   extent=[edges[x][0],edges[x][-1],edges[y][0],edges[y][-1]]
   ax[i,j].imshow(grid.sum(z).T,extent=extent,origin='lower');ax[i,j].grid(alpha=.25);ax[i,j].set_title(k+' '+'xyz'[x]+'xyz'[y])
   for q in layout[k]['ports']:
    h=np.array(q['holes']);ax[i,j].plot(h[:,x],h[:,y],'.',c='red')
 fig.tight_layout();fig.savefig(D/'plots.png')
