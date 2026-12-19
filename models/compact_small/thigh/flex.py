"""Small-deflection reference coupon calculation on the printed thigh; N, mm, MPa."""
import json
from pathlib import Path
import gmsh
import numpy as np
from skfem import Basis, ElementTetP1, ElementVector, MeshTet, asm, condense, solve
from skfem.models.elasticity import linear_elasticity,lame_parameters

OUT=Path(__file__).resolve().parents[1]/'outputs/thigh'

def gmsh_mesh(size, step_file=None):
    gmsh.initialize()
    try:
        gmsh.option.setNumber('General.Terminal',0)
        gmsh.model.occ.importShapes(str(step_file or OUT/'STEP/left_thigh.step'))
        gmsh.model.occ.synchronize()
        for key,v in [('Mesh.MeshSizeMin',size*.55),('Mesh.MeshSizeMax',size),('Mesh.MeshSizeFromCurvature',12),
                      ('General.NumThreads',4),('Mesh.ElementOrder',1)]:
            gmsh.option.setNumber(key,v)
        gmsh.model.mesh.generate(3)
        tags,coords,_=gmsh.model.mesh.getNodes()
        _,tet=gmsh.model.mesh.getElementsByType(4)
        tetra=np.argsort(tags)[np.searchsorted(tags[np.argsort(tags)],np.asarray(tet))].reshape(-1,4)
        used,inv=np.unique(tetra,return_inverse=True)
        return MeshTet(np.ascontiguousarray(coords.reshape(-1,3)[used].T),
                       np.ascontiguousarray(inv.reshape(-1,4).T))
    finally:
        gmsh.finalize()

def test(size,ports):
    mesh=gmsh_mesh(size); xyz=mesh.p.T
    basis=Basis(mesh,ElementVector(ElementTetP1()))
    mat=asm(linear_elasticity(*lame_parameters(1500.,.34)),basis)
    def nodes(port,n):
        holes=np.array(port['holes'])
        d=xyz[:,None,:]-holes
        on=np.abs(d @ np.array(n))<.005
        annulus=np.linalg.norm(d,axis=2)<4.1
        indices=np.flatnonzero((on & annulus).any(axis=1))
        assert len(indices)>=12, (len(indices),port)
        return indices
    fix=nodes(ports[0],[0,0,-1]); loaded=nodes(ports[1],[1,0,0])
    fixed_dofs=basis.nodal_dofs[:,fix].ravel()
    values=[]
    for label,f in [('vertical_20N',[0,0,20]),('lateral_10N',[0,10,0])]:
        rhs=np.zeros(basis.N)
        rhs[basis.nodal_dofs[:,loaded]]=np.array(f)[:,None]/len(loaded)
        displacement=solve(*condense(mat,rhs,D=fixed_dofs))
        u=displacement[basis.nodal_dofs]
        values.append(dict(case=label, mean_load_patch_displacement_mm=np.round(u[:,loaded].mean(axis=1),4).tolist(),
                           peak_displacement_mm=round(float(np.linalg.norm(u,axis=0).max()),4)))
    return dict(target_edge_mm=size,tetrahedra=mesh.t.shape[1],nodes=len(xyz),fixed_patch_nodes=len(fix),load_patch_nodes=len(loaded),results=values)

if __name__=='__main__':
    ports=json.loads((OUT/'parts.json').read_text())[0]['ports']
    records=[test(size,ports) for size in [2.0,1.5]]
    result=dict(model='isotropic fully dense linear model; E=1500 MPa, nu=0.34 assumed, not a measured material; fix all DOFs on four hip bolt lands. Distribute vertical 20 N or lateral 10 N over four knee bolt lands. Free rotation of the servos, bolt compliance/slip, print-layer adhesion, impact and fatigue not represented. Use only as comparison of cheek stiffness.',meshes=records)
    print(json.dumps(result,indent=2),flush=True)
    (OUT/'flex.json').write_text(json.dumps(result,indent=2)+'\n')
