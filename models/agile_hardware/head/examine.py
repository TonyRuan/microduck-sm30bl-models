import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from pathlib import Path
import sys,json,numpy as np,trimesh as tr
D=Path(__file__).resolve().parent
A=D.parents[1]
def view(path,fig,fn,spec):
 colors=['#a02736','#125cbd','#10795c']
 for ax,(i,q) in zip(fig.axes,spec):
    j,k=[a for a in range(3) if a!=i]
    for m,col in zip(path,colors):
        s=m.section(plane_origin=q*np.eye(3)[i],plane_normal=np.eye(3)[i]); 
        if s is None: continue
        for points in s.discrete:ax.plot(points[:,j],points[:,k],lw=.8,color=col)
    ax.set_aspect('equal')
    ax.set_title('XYZ'[i]+'='+str(q),fontsize=9)
    ax.grid(alpha=.2)
    ax.tick_params(labelsize=6)
 fig.tight_layout()
 fig.savefig(fn,dpi=110)
 plt.close(fig)
if __name__=='__main__':
 target=(D/'cad') if len(sys.argv)>1 else A/'fit_42/revisions'
 models=[tr.load_mesh(target/f'{k}.stl') for k in ('head_L','head_R','lower_bill')]
 for i,(rows,cols,sz,spec) in enumerate([(5,2,(14,15),[(1,y) for y in (2,-2,16,-16,32,-32,50,-50,65,-65)]),(4,3,(15,12),[(0,x) for x in (-40,-20,0,20,40,60,72,80,90,100,128,139)]),(4,3,(15,15),[(2,z) for z in (330,333,340,342,346,351,365,375,382,390,400,415)])]):
    fig,axes=plt.subplots(rows,cols,figsize=sz)
    view(models,fig,D/f'sec{i}.png',spec)
