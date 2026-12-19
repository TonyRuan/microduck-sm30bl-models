from common import *
sys.path.insert(0,str(ROOT/'compact_small/frame'))
from voxel import inside_grid
from numba import njit
from scipy.ndimage import binary_erosion
from scipy.optimize import differential_evolution

def vox(st,seq,h=.4):
 A,B=membership(st,seq);assert len(A)==1
 a=A[0];m=st.mesh(a)
 center=np.array(next(p['center'] for name,p in ports() if name==st.names[a] and p['joint'].endswith('hip_roll')))
 edges=[np.arange(lo-1,hi+2,h) for lo,hi in zip(m.bounds[0],m.bounds[1])]
 aa=np.argwhere(inside_grid(m,edges))*h+m.bounds[0]-1+h*.5
 if seq==30:B=[i for i in B if st.high[i,2]>155]
 origin=st.low[B].min(axis=0)-1
 be=[np.arange(lo,hi+2,h) for lo,hi in zip(origin,st.high[B].max(axis=0))]
 bb=np.zeros([len(e)-1 for e in be],dtype=np.uint8)
 for i in B:
    low=((st.low[i]-origin)/h).astype(int);high=np.ceil((st.high[i]-origin)/h).astype(int)
    edges=[e[lo:hi+1] for e,lo,hi in zip(be,low,high)]
    sub=bb[tuple(slice(lo,hi) for lo,hi in zip(low,high))]
    sub[inside_grid(st.mesh(i),edges)]=1
 print('voxels',len(aa),bb.shape,flush=True)
 np.savez_compressed(D/f'vox{seq}.npz',aa=aa,bb=bb,center=center,h=h,origin=origin)

@njit
def swept(a,b,g,mask):
    count=0
    for i in range(len(a)):
        x,y,z=a[i]
        for j in range(g.shape[0]):
            iz=int(x*g[j,2,0]+y*g[j,2,1]+z*g[j,2,2]+g[j,2,3])
            if iz>=b.shape[2] or iz<0:continue
            iy=int(x*g[j,1,0]+y*g[j,1,1]+z*g[j,1,2]+g[j,1,3])
            if iy>=b.shape[1] or iy<0:continue
            ix=int(x*g[j,0,0]+y*g[j,0,1]+z*g[j,0,2]+g[j,0,3])
            if ix>=b.shape[0] or ix<0:continue
            if b[ix,iy,iz]:
                count+=1;mask[i]=1
                break
    return count

def transforms(center,d,rot,end=0.,steps=None):
 if steps is None:steps=np.r_[np.arange(.35,4,.5),np.arange(4.,20.,1.),np.arange(20.,80.,2.)]
 angles=np.minimum(steps,end)
 R=Rotation.from_rotvec(np.outer(np.deg2rad(angles),rot)).as_matrix()
 d=np.asarray(d)
 delta=np.outer(steps,d)-R@center+center
 return np.concatenate([R,delta[:,:,None]],axis=2)

def run(seq):
 f=D/f'vox{seq}.npz'
 if not f.is_file():vox(StockStation(),seq)
 raw=np.load(f);aa=raw['aa'];bb=raw['bb'];origin=raw['origin'];h=raw['h'];center=raw['center']
 rnd=np.random.default_rng(523)
 # use full near-obstacle sample for accurate comparison
 sub=aa[aa[:,2]<180.]
 aa0=sub[rnd.choice(len(sub),9000,replace=False)]
 n=np.array(ROUTES[seq]['direction']);s=1 if seq==17 else -1
 bases=np.array([[1.,0,0],[0.,.2027873*s,.97922281],n])
 def fit(p,full=False):
    a=aa0 if not full else sub
    d=np.array([np.cos(p[0])*np.cos(p[1]),np.sin(p[0])*np.cos(p[1]),np.sin(p[1])])@bases
    rot=np.zeros(3);end=0.
    if len(p)>2:rot=p[2:5];end=p[5]
    g=transforms(center,d,rot,end)
    g[:,:,3]-=origin;g/=h
    mask=np.zeros(len(a),np.uint8);cost=swept(a,bb,g,mask)*len(sub)/len(a)*h**3
    if full:
        xyz=a[mask>0];print('cost',round(cost,2),'d',d,'rot',rot,end,'bb',np.round([xyz.min(0),xyz.max(0)],1),flush=True)
    return cost
 for p in [[0,1.5708],[0,0],[np.pi,0],[np.pi/2,0],[np.pi*1.5,0]]:fit(p,True)
 for bounds in [[(0,np.pi*2),(0,np.pi/2)],[(0,np.pi*2),(.01,np.pi/2),(-4.,4.),(-2.,2.),(-2.,2.),(4.,22.)]]:
    opt=differential_evolution(fit,bounds,popsize=7,maxiter=16,polish=False,seed=86)
    print('opt',opt.x,flush=True);fit(opt.x,True)
if __name__=='__main__':run(17)
