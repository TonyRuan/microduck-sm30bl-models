"""Linear elastic screening using imported CAD solids. Units N, mm. Not a strength qualification."""
from pathlib import Path
import os,sys,json
for k in ['OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','VECLIB_MAXIMUM_THREADS','MKL_NUM_THREADS']:os.environ[k]='1'
import numpy as np
import gmsh
from scipy.sparse.linalg import splu
from skfem import Basis,ElementTetP1,MeshTet,ElementVector,asm
from skfem.models.elasticity import linear_elasticity,lame_parameters
D=Path(__file__).resolve().parent
def mesh_it(file,size):
    gmsh.initialize()
    try:
        gmsh.option.setNumber('General.Terminal',0)
        gmsh.model.occ.importShapes(str(file))
        gmsh.model.occ.synchronize()
        for k,v in [('Mesh.MeshSizeMin',size*.55),('Mesh.MeshSizeMax',size),('Mesh.MeshSizeFromCurvature',12),('General.NumThreads',1)]:gmsh.option.setNumber(k,v)
        gmsh.model.mesh.generate(3)
        tags,c,_=gmsh.model.mesh.getNodes()
        _,t=gmsh.model.mesh.getElementsByType(4)
        idx=np.argsort(tags)[np.searchsorted(tags[np.argsort(tags)],np.array(t))].reshape(-1,4)
        used,inv=np.unique(idx,return_inverse=True)
        return MeshTet(np.ascontiguousarray(c.reshape(-1,3)[used].T),np.ascontiguousarray(inv.reshape(-1,4).T))
    finally:gmsh.finalize()
def calculate(tag,size):
    saddle=tag.startswith('S')
    f='F01_fixed_saddle.step' if saddle else 'F02_moving_fork.step'
    p=(D.parents[1]/('compact_small/outputs/joint/parts' if saddle else 'fit_42/servo/parts')) if tag in ('S0','F0') else D/'study'/tag
    mesh=mesh_it(p/f,size)
    pts=mesh.p.T
    b=Basis(mesh,ElementVector(ElementTetP1()))
    K=asm(linear_elasticity(*lame_parameters(1500.,.34)),b).tocsr()
    faces=mesh.facets[:,mesh.boundary_facets()].T
    triangle=pts[faces]
    centers=triangle.mean(axis=1)
    area=.5*np.linalg.norm(np.cross(triangle[:,1]-triangle[:,0],triangle[:,2]-triangle[:,0]),axis=1)
    def weights(planes):
        out=np.zeros(len(pts))
        for spec in planes:
            selected=spec(centers)
            assert selected.sum()>3
            np.add.at(out,faces[selected].ravel(),np.repeat(area[selected]/(3*sum(area[selected])*len(planes)),3))
        assert np.isclose(out.sum(),1)
        return out
    def disk(c,ax,r):
        return lambda v:(np.abs(v[:,ax]-c[ax])<.003)&(np.linalg.norm(v-c,axis=1)<r)
    if saddle:
        hold=[disk([19.5,y,z],0,3.9) for y in (-16,-4) for z in (11,23)]
        fixed=np.any([h(pts) for h in hold],axis=0)
        constraints=b.nodal_dofs[:,fixed].ravel()
        ears=[disk([x,y,29.05],2,3.45) for y in (-34.2,14.2) for x in (-4.9,4.9)]
        bearing=[lambda v:(abs(np.linalg.norm(v[:,:2],axis=1)-5.075)<.13)&(v[:,2]<-3.02)&(v[:,2]>-7.0)]
        sets=dict(ears=weights(ears),bearing=weights(bearing),torque=(weights(ears[:2])-weights(ears[2:]))/2)
    else:
        hold=[disk([x,19,46.9],2,4.5) for x in (-5,5)]
        fixed=np.any([h(pts) for h in hold],axis=0)
        journal=(abs(np.linalg.norm(pts[:,:2],axis=1)-2.56)<.008)&(pts[:,2]>=-10.755)&(pts[:,2]<=-9.245)
        constraints=np.unique(np.r_[b.nodal_dofs[:,fixed].ravel(),b.nodal_dofs[:2,journal].ravel()])
        assert journal.sum()>12
        pads=[disk([x,24,z],1,4.) for x in (-5,5) for z in (11,23)]
        sets=dict(port=weights(pads),torsion=weights(pads[:2])-weights(pads[2:]))
    free=np.setdiff1d(np.arange(b.N),constraints)
    factor=splu(K[free,:][:,free].tocsc())
    conn=mesh.t.T
    tet=pts[conn]
    dif=tet[:,1:,:]-tet[:,:1,:]
    vol=np.abs(np.linalg.det(dif))/6
    inv=np.linalg.inv(dif)
    centroid=tet.mean(axis=1)
    x,y,z=centroid.T
    if saddle: region=(np.abs(x)>14.5)&(np.abs(y+10)<6)&(np.abs(z-17)<6)
    else: region=(z<-9.25)&(y>5)&(y<19)
    def p99(a,b): 
        order=np.argsort(a)
        return float(a[order[np.searchsorted(np.cumsum(b[order]),.99*b.sum())]])
    cases={}
    for name,w in sets.items():
        for axis in range(3):
            if name=='torque' and axis==1 or name=='torsion' and axis==0:continue
            g=np.eye(3)[axis]*20
            force=np.zeros(b.N);force[b.nodal_dofs]=g[:,None]*w
            q=np.zeros(b.N);q[free]=factor.solve(force[free])
            resid=(K@q-force)[b.nodal_dofs]
            assert np.linalg.norm((resid+force[b.nodal_dofs]).sum(axis=1))<1e-6
            assert np.linalg.norm(np.cross(pts,(resid+force[b.nodal_dofs]).T).sum(axis=0))<1e-4
            disp=q[b.nodal_dofs]
            cases[name+'_'+'xyz'[axis]]=dict(compliance_mm=float(g@(disp@w)/20),max_disp_mm=float(np.linalg.norm(disp,axis=0).max()))
            du=disp.T[conn]
            eps=inv@(du[:,1:,:]-du[:,:1,:])
            eps=(eps+eps.swapaxes(1,2))/2
            dev=eps-np.eye(3)[None,:,:]*(eps.trace(axis1=1,axis2=2)[:,None,None]/3)
            vm=1500./1.34*np.sqrt(1.5*(dev*dev).sum(axis=(1,2)))
            cases[name+'_'+'xyz'[axis]].update(body_p99_MPa=p99(vm,vol),window_p99_MPa=p99(vm[region],vol[region]),window_peak_MPa=float(vm[region].max()))
    r=dict(tag=tag,size=size,tets=int(mesh.t.shape[1]),nodes=int(len(pts)),fixed_nodes=int(fixed.sum()),cases=cases)
    (D/'study'/f'{tag}_{size}.json').write_text(json.dumps(r,indent=2)+'\n')
    print(tag,size,len(pts),[round(v['compliance_mm'],5) for v in cases.values()],flush=True)
if __name__=='__main__':
    for tag in sys.argv[2:]:calculate(tag,float(sys.argv[1]))
