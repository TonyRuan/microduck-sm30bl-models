"""Free density topology optimization on the P6B body wall. Filtered SIMP with OC.
All design columns start with uniform density. Every iteration re-solves 3D elasticity.
The three manufacturing domains share volume and are optimized simultaneously.
"""
from domain import *
from scipy.spatial import cKDTree
from scipy.sparse import diags
def solve(side,frac=.32,nit=44,rad=3.7):
    dx=1.;p=prepare(original(side),dx,side);fe=FE(p)
    maps,typ=domains(p,side);gid=np.full(len(typ),-1)
    W=[];xyz=[];metadata={}
    for a,e,ok,u,v,region in maps:
        ids=np.full(ok.shape,-1,int);ids[ok]=len(W)+np.arange(ok.sum())
        gid[typ==a]=ids[tuple(e[typ==a].T)]
        W.extend(region[ok]);xyz.extend(np.c_[u[ok],v[ok],np.zeros(ok.sum())+a*1000])
        metadata[f'ids{a}']=ids;metadata[f'u{a}']=u;metadata[f'v{a}']=v
    W=np.array(W);active=gid>=0;g=gid[active]
    assert np.all(np.bincount(g)==W)
    tree=cKDTree(xyz);H=tree.sparse_distance_matrix(tree,rad,output_type='coo_matrix')
    H.data=rad-H.data;H=(diags(1/np.ravel(H.sum(1)))@H).tocsr()
    dv=H.T@W;vol0=sum(W)
    x=np.full(len(W),frac);eps=.0002;beta=12.
    def loss(z,pen):
        xp=H@z
        val=np.ones(len(typ));val[active]=eps+(1-eps)*xp[g]**pen
        c,e=fe.response(val)
        ratio=c/c0
        obj=(np.mean(ratio**beta))**(1/beta)
        weights=(ratio/obj)**(beta-1)/c0/len(c0)
        phi=e[active]@weights
        grad=-H.T@((1-eps)*pen*xp**(pen-1)*np.bincount(g,phi))
        return obj,grad,c
    c0,_=fe.response(np.ones(len(typ)))
    hist=[];density=[];xx=[];check={}
    for it in range(nit):
        t=time.time()
        pen=min(3.0,1.5+it*.10)
        obj,df,c=loss(x,pen)
        if it==0:
            delta=np.random.default_rng(30425).uniform(-1,1,len(x));h=.001
            numerical=(loss(x+delta*h,pen)[0]-loss(x-delta*h,pen)[0])/(2*h)
            check=dict(predicted=float(df@delta),centered_FD=float(numerical),relative_error=abs(numerical-df@delta)/abs(numerical))
            print(side,'FD',check,flush=True)
            assert check['relative_error']<.002
        move=.15
        a=0.;b=max(-df/dv)*1e6
        for _ in range(70):
            l=(a+b)/2
            y=np.clip(x*np.sqrt(np.maximum(1.e-18,-df/dv/l)),np.maximum(.001,x-move),np.minimum(1,x+move))
            if y@dv>vol0*frac:a=l
            else:b=l
        d=H@x
        change=np.max(abs(y-x))
        hist.append([it+1,pen,float(d@W/vol0),obj,change,*list(c/c0)])
        density.append(d);xx.append(x)
        print(side,it+1,round(pen,2),round(obj,5),round(change,4),round(d@W/vol0,4),np.round(c0/c,3),round(time.time()-t,2),flush=True)
        if it>25 and change<.01:break
        x=y
    fn=D/f'{side}_{frac}'
    np.savez_compressed(str(fn)+'.npz',**metadata,columns_xyz=np.array(xyz)[:,:2],column_elements=W,cell_to_column=gid,cell_xyz=p['cells'],history=hist,density=density,design=xx,base_compliance=c0)
    q=dict(side=side,dx=dx,iterations=len(hist),radius=rad,fraction=frac,active_voxels=int(vol0),all_voxels=len(gid),variables=len(x),gradient_check=check,columns=['iteration','p','volume_fraction','objective','delta_next']+p['cases'],history=hist)
    Path(str(fn)+'.json').write_text(json.dumps(q,indent=1,default=lambda x:x.tolist()))
if __name__=='__main__':
 for s in 'LR':solve(s,*map(float,sys.argv[1:2]))
