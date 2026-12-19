from smooth import *
from scipy.spatial.transform import Rotation
t=np.arange(500,931);phi=8.25*profile(t,500,650,666,825);psi=-3.25*profile(t,735,805,845,930)
def left_z(q):
    R,T=g.fk(q);up=Rotation.from_quat(np.roll(q[:,3:7],-1,axis=1)).as_matrix()[:,2]
    L=np.einsum("bi,bnij->bnj",up,R)
    O=1000*q[:,2,None]+np.einsum("bi,bni->bn",up,T-g.origin)
    z=np.full((len(q),g.n),np.inf)
    for j in range(1,6):
        ids=np.flatnonzero(g.node==j);pieces=[g.surf[i] for i in ids]
        v=np.vstack(pieces);ix=np.cumsum([0]+list(map(len,pieces)))[:-1]
        for start in range(0,len(q),256):
            u=slice(start,start+256)
            z[u,ids]=np.minimum.reduceat(L[u,j]@v.T,ix,axis=1)+O[u,j,None]
    return z
if __name__=='__main__':
    rows=[]
    for i in [75,0,10,58,54]+[i for i in range(80) if i not in (58,54,75,0,10)]:
        x=source(i)[t]
        y=x.copy();y[:,7]+=np.radians(phi)
        z=y.copy();z[:,8]+=np.radians(psi)
        b,a,c=left_z(np.vstack([x,y,z])).reshape(3,len(x),-1)
        def summarize(q):
            v=np.unravel_index(q.argmin(),q.shape)
            return dict(mm=q.min(),name=g.names[v[1]],t=int(t[v[0]]),new_hits={g.names[j]:int(((q[:,j]<0)&(b[:,j]>=0)).sum())for j in np.where(np.any((q<0)&(b>=0),axis=0))[0]})
        row=dict(i=i,b=summarize(b),a=summarize(a),c=summarize(c));rows.append(row)
        if i in [75,0,10,54,58]or row["a"]["new_hits"] or row["c"]["new_hits"]:print(row,flush=True)
    Path("floor.json").write_text(json.dumps(rows,indent=1))
    for k in "bac":
        print(k,'min',min((r[k]['mm'],r[k]['name'],r['i'])for r in rows),'new',sum(bool(r[k]['new_hits']) for r in rows))
    