"""Ideal rigid battery tray shared between left and right shells.
Compares combined rigid tray gravity deflections under 396.96 g rear assembly.
No preload, no contact beyond the two interfaces, no flexible tray, no wire ties.
"""
from extract import *
from scipy.linalg import eigvalsh
parts=np.array([[235,-65.5,0.,170.],[100,-97.5,0.,170.],[51.96,-65.52,0.,176.1],[10,-77.,0.,170.]])
cg=np.average(parts[:,1:],axis=0,weights=parts[:,0])
G=np.r_[0.,0.,-parts[:,0].sum()*.00980665,0.,0.,0.]
def condensed(K,free,ears,xyz,side):
    link=np.where(ears[0]|ears[1])[0]
    load=(3*link[:,None]+np.arange(3)).ravel()
    free=np.setdiff1d(free,load)
    Y=np.array([1.,1. if side=='L' else -1.,1.])
    tip=xyz[link]*Y-cg
    rigid=np.zeros((len(link),3,6));rigid[:,:,:3]=np.eye(3)
    for i in range(3):rigid[:,:,3+i]=np.cross(np.eye(3)[i],tip)
    rigid*=Y[None,:,None]
    U=np.zeros((xyz.size,6));U[load]=rigid.reshape(-1,6)
    M=K[free][:,free].tocsc()
    rhs=np.array(-(K@U)[free],order='F',copy=True)
    if (D/'spd.so').exists():
        from scipy.sparse import tril
        low=tril(M,format='csc');low.sort_indices()
        fn=c.CDLL(str(D/'spd.so')).solve
        fn.argtypes=[c.c_int,c.c_int]+4*[c.c_void_p];fn.restype=c.c_int
        arrays=[low.indptr.astype(np.int64),low.indices.astype(np.int32),low.data,rhs]
        assert fn(*rhs.shape,*(a.ctypes.data for a in arrays))==0
        U[free]=rhs
    else:U[free]=splu(M,permc_spec='MMD_AT_PLUS_A').solve(rhs)
    assert np.abs((K@U)[free]).max()<1e-6
    r=U.T@(K@U)
    return (r+r.T)*.5

def stiffness(key,s,dx):
    path=P/'P6D_FDM/print' if key=='P6D' else D/'t50'
    m=original(s) if key=='base' else tm.load(path/f'body_{s}.stl').apply_transform(layout(s)[1])
    p=prepare(m,dx,s);ids=p['ids'];ke=p['ke']
    K=coo_matrix((np.tile(ke.ravel(),len(ids)),(np.repeat(ids,24,axis=1).ravel(),np.tile(ids,(1,24)).ravel()))).tocsc()
    return condensed(K,p['free'],[p['f'].reshape(-1,3,len(p['cases']))[:,0,0]>0,np.zeros(len(p['nodes']),bool)],p['nodes'],s)

def compare(dx):
    mats={}
    for key in ['base','P6D','SIMP']:
        mats[key]=sum(stiffness(key,s,dx) for s in ['L','R'])
    q={k:np.linalg.solve(r,G)for k,r in mats.items()}
    eig=eigvalsh(mats['SIMP'],mats['base'])
    print('RIGID',dx,cg,q,eig,flush=True)
    out=dict(dx_mm=dx,kg=parts[:,0].sum()/1000,cg_mm=cg,stiffness=mats,deflection_mm_rad=q,relative_stiffness_eigenvalues=eig)
    (D/f'pair_{dx}.json').write_text(json.dumps(out,indent=2,default=lambda a:a.tolist())+'\n')
if __name__=='__main__':
    for arg in sys.argv[1:]:compare(float(arg))
