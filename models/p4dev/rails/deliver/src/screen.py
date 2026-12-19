from models import *
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import splu
from scipy.ndimage import label
def test(dst,dx,E=1500.,nu=.34):
    import time
    start=time.time()
    source=[dst/'cad'/f'rocker_L_{a}.stl'for a in ('yoke','front','back')]
    ms=[tm.load_mesh(f)for f in source]
    # thin webs merged to the yoke as a best-case interface
    lo=np.min([m.bounds[0] for m in ms],axis=0);hi=np.max([m.bounds[1] for m in ms],axis=0)
    org=lo-.213*dx
    edges=[np.arange(l,h+dx*1.1,dx)for l,h in zip(org,hi)]
    a=np.logical_or.reduce([inside_grid(m,edges) for m in ms])
    lab,n=label(a)
    cnt=np.bincount(lab.ravel())
    inds=np.argwhere(lab==1+cnt[1:].argmax())
    offsets=np.indices((2,2,2)).reshape(3,-1).T
    xyz,idx=np.unique((inds[:,None]+offsets).reshape(-1,3),axis=0,return_inverse=True)
    xyz=org+xyz*dx
    ids=(3*idx.reshape(-1,8,1)+np.arange(3)).reshape(-1,24)
    print('cells',len(ids),'omitted',int(a.sum()-len(inds)),'size',len(xyz)*3,flush=True)
    mu=E/(2*(1+nu));lam=mu*2*nu/(1-2*nu)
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
    def patch(h,n,d):
        a=xyz-h
        projection=a@n
        rad=np.linalg.norm(a-projection[:,None]*n,axis=1)
        return np.where((projection>=-dx*.65)&(projection<=d+dx*.65)&(rad<3.65))[0]
    patches=[patch([xf+10,yf,z],xdir,7)for z in (zc-6,zc+6)]+[patch([xb,yb+6,zb],ydir,5)]
    fixed=np.unique(np.concatenate(patches))
    F=np.zeros((xyz.size,12));cases=[]
    nd=lambda inode:(3*inode[:,None]+np.arange(3)).ravel()
    center=np.array(p['mid_xz']);loadlist=[]
    for k in ('front','back'):
      for ix in (0,4,9,13,-1):
        c=np.array(p['rails']['L_'+k][ix]);n=c-np.array([center[0],yc,center[1]])
        n=n/np.linalg.norm(n)
        target=c+5*n
        mask=(np.linalg.norm(xyz-target,axis=1)<5.7)&((xyz-target)@n>-2*dx/3)
        sel=np.where(mask)[0]
        assert len(sel)
        F[nd(sel),len(cases)]=np.tile(-n,len(sel))/len(sel)
        cases.append(k+'_'+str(ix));loadlist.append(sel)
    F=F[:,:len(cases)]
    rest=np.setdiff1d(np.arange(len(F)),nd(fixed))
    U=np.zeros(F.shape)
    U[rest]=splu(K[rest,:][:,rest].tocsc(),permc_spec='MMD_AT_PLUS_A').solve(F[rest])
    reaction=(K@U-F).reshape(-1,3,len(cases));forces=np.stack([reaction[pp].sum(0).T for pp in patches],1)
    c=(F*U).sum(0)
    displ=np.stack([U[nd(sel),i].reshape(-1,3).mean(0)for i,sel in enumerate(loadlist)])
    S=C@B*1.
    B[0,::3]=signs[:,0]/(4*dx)
    B[1,1::3]=signs[:,1]/(4*dx)
    B[2,2::3]=signs[:,2]/(4*dx)
    for i in range(3):
        j=(i+1)%3
        B[i+3,j::3]=B[i,i::3]
        B[i+3,i::3]=B[j,j::3]
    stress=C@B@U[ids]
    vm=np.sqrt(.5*((stress[:,0]-stress[:,1])**2+(stress[:,1]-stress[:,2])**2+(stress[:,2]-stress[:,0])**2)+3*(stress[:,3:]**2).sum(1))
    for i,a0 in enumerate(cases):print(a0,'20N displacement',np.round(displ[i]*20,2),'load',round(c[i]*20,2),'stress p99.5/max',round(np.quantile(vm[:,i],.995)*20,2),round(np.max(vm[:,i])*20,2),'mount_react_max N',round(np.linalg.norm(forces[i],axis=-1).max()*20,2),flush=True)
    result=dict(sha256={f.stem:sha(f)for f in source},pitch=dx,cells=len(inds),omitted=int(a.sum()-len(inds)),ports=[len(h) for h in patches],E_MPa=E,nu=nu,
    cases=cases,travel_mm_per_N=c,displ_xyz_mm_per_N=displ,reaction_N_per_N=forces,vm_p995_MPa_per_N=np.quantile(vm,.995,axis=0),vm_max_MPa_per_N=vm.max(0))
    save(dst/f'screen_{dx}.json',result)
    print(round(time.time()-start,1),flush=True)
if __name__=='__main__':test(D/sys.argv[1],float(sys.argv[2]))
