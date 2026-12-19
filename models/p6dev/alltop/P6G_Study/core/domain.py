from geom import *
from scipy.ndimage import distance_transform_edt as edt
import shapely as shp
M=md.Manifold
def combine(parts):return M.batch_boolean(parts,md.OpType.Add)
def cutter(shape,a,low=-180,high=320):
    w=tm.creation.extrude_polygon(shape,height=high-low,engine='manifold');w.apply_translation([0,0,low])
    T=np.eye(4);T[:3,:3]=np.eye(3)[[[2,0,1],[0,2,1],[0,1,2]][a]]
    return solid(w.apply_transform(T))
def raw(k):
    o=solid(orig(k))
    if k=='trunk':
        import keel
        return keel.keel(o)
    if k=='rear_tray':
        q=o.transform(np.eye(3,4)[[2,0,1]]).slice(24).to_polygons()
        fills=[]
        for loop in q:
            p=Polygon(loop[:,::-1])
            if p.area>2000:continue
            w=cutter(p.buffer(.4),1,float(np.float32(22.9)),25.5)
            fills.extend([w,w.mirror([0,1,0])])
        o=o+combine(fills)
    return o
def stock(k):
    f=D/(k+'_blank.npz')
    if not f.exists():
        m=mesh(raw(k))
        np.savez_compressed(f,vertices=m.vertices,faces=m.faces)
    return tm.Trimesh(**np.load(f))
def options(k):
    if k=='trunk':return 1.72,.38,5.6
    if k=='rear_tray':return 1.34,.36,5.4
    if k.endswith('yaw_roll'):return 1.41,.63,4.3
    return 1.19,.58,3.6
def domains(p,k):
    d=p['dx'];inds=p['inds'];cells=p['cells'];x,y,z=cells.T
    types=np.full(len(x),-1);guard=np.zeros(len(x),bool)
    if k!='rear_tray':
        for port in ports(k):
            n=np.array(port['normal']);r=cells-port['center'];ax=r@n;rad=np.linalg.norm(r-ax[:,None]*n,axis=1)
            guard|=(abs(ax)<7)&(rad<13.)
            for h in port['holes']:
                r=cells-h;ax=r@n;rad=np.linalg.norm(r-ax[:,None]*n,axis=1)
                guard|=(abs(ax)<11)&(rad<5)
    if k=='rear_tray':
        types[abs(y)<25.6]=1
        guard|=(abs(y)>25.6)|(abs(y)<22.8)|(z<130)|(z>210)|(x>-45.2)
        guard|=(x<-110.5)&(abs(z-170)<14)
    elif k=='trunk':
        types[z>=199]=0;types[z<199]=1
        guard|=(abs(z-199)<1.)
    elif k.endswith('yaw_roll'):types[:]=1
    else:types[:]=0
    out=[]
    for a in np.unique(types[types>=0]):
        ij=[i for i in range(3) if i!=a]
        sh=tuple(np.array(p['dims'])[ij]);e=inds[:,ij]
        u,v=np.indices(sh)*d+(p['origin'][ij]+d/2)[:,None,None]
        def counts(q):return np.bincount(np.ravel_multi_index(e[q].T,sh),minlength=np.prod(sh)).reshape(sh)
        n=counts(types==a);blocked=counts(guard|(types!=a))>0
        if k=='trunk':
            blocked=counts(guard&(types==a))>0
            if a==0:blocked|=counts((types==0)&(x>-21))>0
        margin={'trunk':3.4,'rear_tray':2.6}.get(k,2.95)
        ok=(edt(n>0)*d>=margin+.45)&(edt(~blocked)*d>1.55)
        if k.endswith('roll_pitch'):ok=(edt(n>0)*d>=2.9)&(edt(~blocked)*d>1.2)
        out.append((a,e,ok,u,v,n))
    return out,types
if __name__=='__main__':
    for k in sys.argv[1:]:
        m=stock(k);dx,*_=options(k)
        print(k,m.volume,m.is_volume,m.euler_number,solid(m).status(),flush=True)
        p=prepare(m,dx,k);maps,_=domains(p,k)
        print(len(p['cells']),p['omitted'],p['load_counts'],[(a,ok.sum(),n[ok].sum()) for a,e,ok,u,v,n in maps])
