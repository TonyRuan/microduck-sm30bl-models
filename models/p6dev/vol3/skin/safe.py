from model import *
sys.path.insert(0,str(G.parents[1]/'geom'))
from cadcheck import Guard,make,fcl
def extra(k,tag=None):
    b,o,m,_=plan(k)
    if tag:m=solid(tm.load(D/'trials'/tag/'cad'/(k+'.stl')).apply_transform(layout(k)[1])) if k!='face' else solid(tm.load(D/'trials'/tag/'print/face.stl'))
    a=m-b
    fr=[p for p in a.decompose()if p.volume()>.2]
    t=mesh(M.batch_boolean(fr,md.OpType.Add)).apply_transform(layout(k)[1])
    return t
def test(g,k,t):
    O=make(t.vertices,t.faces);lo,hi=t.bounds;hits={};current={}
    ix=g.names.index(k);j=g.node[ix]
    nodes={0:[0.,1,2,3,6,11,12,13],9:[7,8,9,10],10:[7,8,9,10]}[j]
    for b in map(int,nodes):
        ids=[i for i,v in enumerate(g.node)if b==v and i!=ix]
        l=np.array([g.raw[i][2].min(0)for i in ids]);h=np.array([g.raw[i][2].max(0)for i in ids])
        ctr=(l+h)/2;size=(h-l)/2
        if b==j:qs=[np.zeros(15)]
        else:
            axes=({1:[0],2:[0,1],3:[0,1],6:[5],11:[10],12:[10,11],13:[10,11]}[b] if j==0 else list(range(min(b,j),max(b,j))))
            q0=[np.arange(*[float(v) for v in [round(a),round(hh)+.01]],1 if len(axes)<3 else 4)for a,hh in np.rad2deg(g.lim[axes])]
            mat=np.stack(np.meshgrid(*q0,indexing='ij'),axis=-1).reshape(-1,len(axes))
            qs=np.zeros((len(mat),15));qs[:,axes]=np.deg2rad(mat)
        r,t0=g.fk(qs)
        A=np.swapaxes(r[:,j],1,2)@r[:,b];T=np.einsum('nij,nj->ni',np.swapaxes(r[:,j],1,2),t0[:,b]-t0[:,j])
        x=np.einsum('nij,kj->nki',A,ctr)+T[:,None];y=np.einsum('nij,kj->nki',np.abs(A),size)
        gap=np.maximum(0,np.maximum(x-y-hi,lo-x-y))
        loc=np.argwhere((gap**2).sum(2)<.56**2)
        for ii,w in loc:
            i=ids[w];n=g.names[i];obj=g.objects[i]
            if n in hits:continue
            obj.setTransform(fcl.Transform(A[ii],T[ii]))
            if fcl.collide(O,obj,fcl.CollisionRequest(),fcl.CollisionResult()):
                hits[n]=np.round(np.rad2deg(qs[ii]),3).tolist()
        current[str(b)]=dict(poses=len(qs),objects=len(ids),after_prune=len(loc))
    return dict(hits=hits,cases=current)
if __name__=='__main__':
    g=Guard(G.parent/'seat.xml')
    for key in sys.argv[1:]:
        k,_,tag=key.partition(':')
        m=extra(k,tag)
        r=test(g,k,m)
        print(k,tag,m.volume,r['hits'],flush=True)
        save(D/(key.replace(':','_')+'_growth.json'),r)
