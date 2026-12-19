from core import *
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import splu
from scipy.ndimage import label
from scipy.linalg import eigvalsh
import hashlib
def test(k,dx,source,base=False):
    import time
    start=time.time()
    mesh=tm.load_mesh(source)
    org,a=grid(k,dx,mesh)
    lab,n=label(a)
    cnt=np.bincount(lab.ravel())
    inds=np.argwhere(lab==1+cnt[1:].argmax())
    offsets=np.indices((2,2,2)).reshape(3,-1).T
    xyz,idx=np.unique((inds[:,None]+offsets).reshape(-1,3),axis=0,return_inverse=True)
    xyz=org+xyz*dx
    ids=(3*idx.reshape(-1,8,1)+np.arange(3)).reshape(-1,24)
    E=1500.;nu=.34;mu=E/(2*(1+nu));lam=mu*2*nu/(1-2*nu)
    C=np.diag([2*mu]*3+[mu]*3);C[:3,:3]+=lam
    signs=offsets*2-1
    ke=np.zeros((24,24))
    for pt in signs/np.sqrt(3):
        fac=1+signs*pt
        B=np.zeros((6,24))
        for i in range(3):
            j=(i+1)%3;l=(i+2)%3
            B[i,i::3]=signs[:,i]*fac[:,j]*fac[:,l]/(4*dx)
        for i in range(3):
            j=(i+1)%3
            B[i+3,j::3]=B[i,i::3]
            B[i+3,i::3]=B[j,j::3]
        ke+=B.T@C@B*dx**3/8
    K=coo_matrix((np.tile(ke.ravel(),len(ids)),(np.repeat(ids,24,axis=1).ravel(),np.tile(ids,(1,24)).ravel()))).tocsc()
    def patch(p):
        h=np.array(p['holes']);n=np.array(p['normal'])
        d=xyz[:,None]-h
        r=d@n
        rad=np.linalg.norm(d-r[:,:,None]*n,axis=2)
        sel=(abs(r)<.77*dx)&(rad>=1.6)&(rad<4.3)
        assert sel.sum(0).min()>=4,sel.sum(0)
        return np.nonzero(sel.any(1))[0]
    ports=layout[k]['ports']
    patches=list(map(patch,ports))
    fixed=np.unique(np.concatenate(patches[:-1]));load=patches[-1]
    tip=xyz[load]-np.array(ports[-1]['center'])
    rigid=np.zeros((len(load),3,6));rigid[:,:,:3]=np.eye(3)
    for i in range(3):rigid[:,:,3+i]=np.cross(np.eye(3)[i],tip)
    U=np.zeros((xyz.size,6))
    nd=lambda inode:(3*inode[:,None]+np.arange(3)).ravel()
    U[nd(load)]=rigid.reshape(-1,6)
    rest=np.setdiff1d(np.arange(len(U)),nd(np.r_[fixed,load]))
    U[rest]=-splu(K[rest,:][:,rest].tocsc(),permc_spec='MMD_AT_PLUS_A').solve((K@U)[rest])
    kp=U.T@(K@U)
    inv=np.linalg.inv(kp)
    w=(U@inv)[ids]
    energy=((ke@w)*w).sum(1)/np.diag(inv)
    assert np.allclose(energy.sum(0),1)
    if base:
        arr=np.zeros(a.shape)
        arr[tuple(inds.T)]=energy.max(1)*len(inds)
        np.savez(D/'trial'/f'{k}.npz',org=org,dx=dx,arr=arr,mask=a)
    result=dict(sha256=hashlib.sha256(source.read_bytes()).hexdigest(),pitch=dx,cells=len(inds),omitted=int(a.sum()-len(inds)),ports=[len(h) for h in patches],stiffness=kp.tolist(),compliance=np.diag(inv).tolist(),deflection_10N_vertical=(inv@[0,0,-10,0,0,0]).tolist())
    print(k,dx,base,len(inds),result['omitted'],np.diag(inv),round(time.time()-start,1),flush=True)
    return result
def run(k,dx,baseline_only=False):
    cache=D/'checks'/f'{k}_stock_{dx}.json'
    s=REV/f'{k}.stl'
    if cache.exists() and read(cache)['sha256']==hashlib.sha256(s.read_bytes()).hexdigest():o=read(cache)
    else:o=test(k,dx,s,True);save(cache,o)
    if baseline_only:return
    n=test(k,dx,D/'cad'/f'{k}.stl')
    ratios=np.asarray(o['compliance'])/np.asarray(n['compliance'])
    ev=eigvalsh(n['stiffness'],o['stiffness'])
    print(k,dx,ratios,ev.min(),flush=True)
    save(D/'checks'/f'{k}_compare_{dx}.json',dict(stock=o,candidate=n,retained_stiffness_axis=ratios.tolist(),retained_stiffness_all=ev.tolist()))
if __name__=='__main__':
    for k in sys.argv[3:]:run(k,float(sys.argv[2]),sys.argv[1]=='stock')
