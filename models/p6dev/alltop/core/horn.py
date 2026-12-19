from plugs import *
from functools import lru_cache
from scipy.spatial import ConvexHull
@lru_cache(None)
def data():
    dest=D/'horn_source.npz'
    if not dest.exists():
        sys.path.insert(0,str(K/'geom'))
        from cadcheck import Guard
        g=Guard(K/'simulation/seat.xml',exact=True)
        a={}
        for side,j in [('left',0),('right',10)]:
            a[side+'axes']=g.axes[j:j+2];a[side+'centers']=g.anchors[j:j+2];a[side+'lims']=g.lim[j:j+2]
            for name,key in [('REF_SM30BL_horn','horn'),('F03_drive_cheek','cheek'),('F02_moving_fork','fork'),('moving_hardware','screws'),('REF_SM30BL_case','case')]:
                _,_,v,f=g.raw[g.names.index(side+'_hip_roll/'+name)]
                a[side+key+'v']=v;a[side+key+'f']=f
        np.savez_compressed(dest,**a)
    return dict(np.load(dest))
def params(side):
    d=data();return d[side+'axes'],d[side+'centers'],np.degrees(d[side+'lims']).round(4)
def component(side,name='horn'):
    d=data();return tm.Trimesh(d[side+name+'v'],d[side+name+'f'])
def transform(side,pos):
    n,c,_=params(side)
    R,U=Rotation.from_rotvec(n*np.radians(np.array(pos)[:,None])).as_matrix()
    M=R@U;delta=c[0]-R@c[0]+R@c[1]-M@c[1]
    return M,delta
def xr(side):
    n,c,_=params(side)
    v=component(side).vertices
    a=np.c_[v[:,0],np.linalg.norm(v[:,1:]-c[1,1:],axis=1)]
    return a
def report():
    b=solid(tm.load('trials/trunk_100/cad.stl'));o=solid(orig('trunk'))
    for side,s in [('left',1),('right',-1)]:
        a=xr(side);print(side,'xr hull',a[ConvexHull(a).vertices].round(4));print('axes',params(side))
        for yaw in [12.7,15,17,20]:
            M,t=transform(side,[s*yaw,-1.2])
            p=solid(component(side)).transform(np.c_[M,t]);g=b^p
            print(side,yaw,g.volume(),g.bounding_box(),o.min_gap(p,3.),(o^p).volume(),flush=True)
if __name__=='__main__':report()
