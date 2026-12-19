from base import *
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
        eta=w@np.linalg.inv(np.linalg.cholesky(inv)).T;arr[tuple(inds.T)]=np.linalg.eigvalsh(eta.transpose(0,2,1)@ke@eta)[:,-1]*len(inds)
        np.savez(D/'trial'/f'{k}.npz',org=org,dx=dx,arr=arr,mask=a)
    result=dict(sha256=hashlib.sha256(source.read_bytes()).hexdigest(),pitch=dx,cells=len(inds),omitted=int(a.sum()-len(inds)),ports=[len(h) for h in patches],stiffness=kp.tolist(),compliance=np.diag(inv).tolist(),deflection_10N_vertical=(inv@[0,0,-10,0,0,0]).tolist())
    print(k,dx,base,len(inds),result['omitted'],np.diag(inv),round(time.time()-start,1),flush=True)
    return result
def run(k,dx,candidate=None):
 p=D/(candidate or 'stock'); p.mkdir(exist_ok=True)
 file=p/f'{k}_{dx}.json'
 src=source(k)if not candidate else p/'cad'/f'{k}.stl'
 if file.exists()and read(file)['sha256']==hashlib.sha256(src.read_bytes()).hexdigest():return read(file)
 out=test(k,dx,src,not candidate)
 if candidate:
  ref=run(k,dx)
  out['eigen']=eigvalsh(out['stiffness'],ref['stiffness'])
  out['modes']=np.array(ref['compliance'])/out['compliance']
  print('ratio',np.round(out['modes'],3),np.round(out['eigen'],3))
 save(file,out);return out
if __name__=='__main__':
 for k in sys.argv[3:]:run(k,float(sys.argv[1]),sys.argv[2]if sys.argv[2]!='stock'else None)
