from pathlib import Path
import sys,json
import numpy as np,trimesh as tm,manifold3d as md
D=Path(__file__).resolve().parent
ROOT=D.parents[1]
FIT=ROOT/'fit_42'
REV=FIT/'revisions'
COMPACT=ROOT/'compact_small'
sys.path.insert(0,str(COMPACT/'frame'))
from voxel import inside_grid
sys.path.insert(0,str(FIT/'print/audit'))
from open_heads import pin,solid,as_mesh,transform_for
read=lambda f:json.loads(f.read_text())
def save(f,d):f.write_text(json.dumps(d,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
layout=read(COMPACT/'outputs/frame/placement.json')['links']
keys=['trunk','head_carrier','head_yaw_roll','head_pitch_yaw']
def stock(k): return tm.load_mesh(REV/(k+'.stl'))
def grid(k,dx=1.0,mesh=None):
    source=stock(k)
    origin=np.array(layout[k]['ports'][0]['center'])+dx*np.array([.231,.426,.327])
    lo=np.floor((source.bounds[0]-origin)/dx).astype(int)-1
    hi=np.ceil((source.bounds[1]-origin)/dx).astype(int)+1
    edges=[origin[i]+np.arange(lo[i],hi[i]+1)*dx for i in range(3)]
    a=inside_grid(source if mesh is None else mesh,edges)
    return origin+lo*dx,a
def show(path,sub=None):
    import matplotlib.pyplot as plt
    fig,ax=plt.subplots(4,3,figsize=(15,14),dpi=110)
    for row,k in enumerate(keys):
        orig,a=grid(k,.75)
        vals=a.astype(float)
        if sub is not None:vals-=sub(k,orig,a).astype(float)*.5
        print(k,stock(k).bounds,transform_for('frame',k))
        for col,z in enumerate([2,1,0]):
            v=vals.sum(z)
            proj=[i for i in range(3) if i!=z];x,y=proj
            ax[row,col].imshow(v.T,extent=[orig[x],orig[x]+.75*a.shape[x],orig[y],orig[y]+.75*a.shape[y]],origin='lower')
            ax[row,col].set_title(k+' '+str(x)+str(y));ax[row,col].grid(alpha=.15)
            for p in layout[k]['ports']:
                h=np.array(p['holes'])
                ax[row,col].plot(h[:,x],h[:,y],'.',c='red')
    fig.tight_layout();fig.savefig(path)
if __name__=='__main__':show(D/'checks/stock.png')
