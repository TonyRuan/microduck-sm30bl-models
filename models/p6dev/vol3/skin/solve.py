from model import *
from scipy.sparse import diags
import time
opts=dict(body_L=(1.01,.365,3.15),body_R=(1.01,.365,3.15),face=(.90,.36,3.0),lower_bill=(1.10,.27,2.95))
def solve(k,h,fraction,radius,iters=35):
    t0=time.time()
    old,rest,stock,report=plan(k)
    m=mesh(stock)
    p=prepare(k,m,h)
    free=editable(k,p,mesh(old))
    x=np.full(int(free.sum()),fraction)
    coords=p['cells'][free]
    tree=cKDTree(coords)
    H=tree.sparse_distance_matrix(tree,radius,output_type='coo_matrix')
    H.data=radius-H.data;H=(diags(1/np.ravel(H.sum(1)))@H).tocsr()
    assert len(np.unique(p['inds'][free],axis=0))==len(x)
    dv=H.T@np.ones(len(x))
    print(k,'start',len(x),len(free),p['omitted'],report,flush=True)
    solver=F.FE(p)
    C0=solver.response(np.ones(len(free)))[0]
    report['reference']='full stock'
    if k=='face':
        from check import comp
        cG=comp(k,orig(k,G),h)
        assert cG['loads']==p['load_counts']
        report['full_stock']=C0.copy()
        C0=np.sqrt(C0*cG['compliance'])
        C0[0]*=.68
        C0[2]*=.87
        report['reference']='geometric mean P6G and full stock, emphasize horizontal ring and upper edge' 
    def ev(x,pen):
        rho=H@x
        v=np.ones(len(free));v[free]=.0002+.9998*rho**pen
        C,e=solver.response(v)
        q=10
        J=(np.mean((C/C0)**q))**(1./q)
        w=(C/C0/J)**(q-1)/len(C0)/C0
        grad=-H.T@(.9998*pen*rho**(pen-1)*(e[free]@w))
        return J,grad,C,rho
    series=[];fields=[];raw=[];steps=[]
    for it in range(iters):
        pen=min(3.,1.3+it*.115)
        J,d,C,rho=ev(x,pen)
        if it==0:
            r=np.random.default_rng(4753).uniform(-1,1,len(x));ep=.0004
            fd=(ev(x+r*ep,pen)[0]-ev(x-r*ep,pen)[0])/(2*ep)
            ad=d@r
            err=abs(fd-ad)/max(abs(fd),abs(ad),1e-9)
            print(k,'fd',fd,ad,err,flush=True)
            assert err<.01
            report['gradient']=dict(fd=fd,ad=ad,relative_error=err)
        lo=0.;hi=np.max(-d/dv)*1.e6
        move=.17 if it<15 else .10
        step=x*np.sqrt(np.maximum(-d/dv,1e-30))
        for _ in range(55):
            lm=(hi+lo)/2
            y=np.clip(step/np.sqrt(lm),np.maximum(.001,x-move),np.minimum(1.,x+move))
            if y@dv>fraction*len(x):lo=lm
            else:hi=lm
        fields.append(rho.astype('f4'));raw.append(x.astype('f4'))
        series.append([it+1,pen,J,rho.mean(),abs(y-x).max(),*(C0/C)])
        if it%5==0 or it==iters-1:print(k,it+1,round(J,4),round(rho.mean(),4),round(time.time()-t0,2),flush=True)
        x=y
    np.savez_compressed(D/(k+'.npz'),cells=p['inds'],free=free,origin=p['origin'],h=h,dims=p['dims'],rho=np.array(fields),x=np.array(raw))
    report.update(variables=len(x),iterations=iters,grid_mm=h,stock_cells=len(free),isolated_voxels=p['omitted'],fraction=fraction,radius_mm=radius,labels=['iteration','p','objective','mean_rho','max_update',*p['cases']],stock_compliance=C0,load_counts=p['load_counts'],trace=series)
    save(D/(k+'.json'),report)
if __name__=='__main__':
 for k in sys.argv[1:]:solve(k,*opts[k])
