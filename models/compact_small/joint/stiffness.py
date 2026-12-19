"""Nominal F02 fork flexibility; small-displacement PETG idealization, N & mm."""
import json
from pathlib import Path
import gmsh
import numpy as np
from scipy.sparse.linalg import splu
from skfem import Basis, ElementTetP1, ElementVector, MeshTet, asm
from skfem.models.elasticity import linear_elasticity,lame_parameters

OUT=Path(__file__).resolve().parents[1]/'outputs/joint'

def mesh_fork(size):
    gmsh.initialize()
    try:
        gmsh.option.setNumber('General.Terminal',0)
        gmsh.model.occ.importShapes(str(OUT/'parts/F02_moving_fork.step'))
        gmsh.model.occ.synchronize()
        for key,value in [('Mesh.MeshSizeMin',size*.55),('Mesh.MeshSizeMax',size),
                          ('Mesh.MeshSizeFromCurvature',12),('General.NumThreads',4)]:
            gmsh.option.setNumber(key,value)
        gmsh.model.mesh.generate(3)
        tags,coords,_=gmsh.model.mesh.getNodes()
        _,tet=gmsh.model.mesh.getElementsByType(4)
        idx=np.argsort(tags)[np.searchsorted(tags[np.argsort(tags)],np.asarray(tet))].reshape(-1,4)
        used,inv=np.unique(idx,return_inverse=True)
        return MeshTet(np.ascontiguousarray(coords.reshape(-1,3)[used].T),
                       np.ascontiguousarray(inv.reshape(-1,4).T))
    finally:
        gmsh.finalize()

def test(size):
    mesh=mesh_fork(size)
    xyz=mesh.p.T
    basis=Basis(mesh,ElementVector(ElementTetP1()))
    K=asm(linear_elasticity(*lame_parameters(1500.,.34)),basis).tocsr()
    top=np.zeros(len(xyz),dtype=bool)
    for x in [-5,5]:
        top |= np.isclose(xyz[:,2],46.90,atol=.003)&(np.linalg.norm(xyz[:,:2]-[x,19],axis=1)<4.5)
    # These are the sides of the 5.12mm journal register, not the M3 hole.
    journal=np.isclose(np.linalg.norm(xyz[:,:2],axis=1),2.56,atol=.008)
    journal &= (xyz[:,2]>=-10.755)&(xyz[:,2]<=-9.245)
    assert top.sum()>12 and journal.sum()>12
    D=np.unique(np.r_[basis.nodal_dofs[:,top].ravel(),basis.nodal_dofs[:2,journal].ravel()])
    free=np.setdiff1d(np.arange(basis.N),D)
    factor=splu(K[free,:][:,free].tocsc())
    facets=mesh.facets[:,mesh.boundary_facets()].T
    points=xyz[facets]
    cent=points.mean(axis=1)
    on_port=np.all(np.abs(points[:,:,1]-24)<.002,axis=1)
    areas=.5*np.linalg.norm(np.cross(points[:,1]-points[:,0],points[:,2]-points[:,0]),axis=1)
    weights=np.zeros(len(xyz))
    for x in [-5,5]:
        for z in [11,23]:
            sel=on_port&(np.linalg.norm(cent[:,[0,2]]-[x,z],axis=1)<4.)
            assert sel.sum()>5
            area=areas[sel].sum()
            np.add.at(weights,facets[sel].ravel(),np.repeat(areas[sel]/(12*area),3))
    assert np.isclose(weights.sum(),1)
    result=[]
    for force in [[20.,0.,0.],[0.,0.,10.]]:
        f=np.asarray(force)
        b=np.zeros(basis.N);b[basis.nodal_dofs]=f[:,None]*weights
        u=np.zeros(basis.N);u[free]=factor.solve(b[free])
        reaction=(K@u-b)[basis.nodal_dofs]
        r0=reaction[:,top].sum(axis=1)
        r1=reaction[:,journal].sum(axis=1)
        assert np.linalg.norm(r0+r1+f)<1e-6
        displacement=u[basis.nodal_dofs]
        norms=np.linalg.norm(displacement,axis=0)
        # Total reaction moment around the nominal bearing axis origin,
        # including translating constraints at different node locations.
        total_moment=np.cross(xyz,reaction.T).sum(axis=0)
        ext_moment=np.cross(xyz,(f[:,None]*weights).T).sum(axis=0)
        assert np.linalg.norm(total_moment+ext_moment)<1e-5
        result.append(dict(applied_force_N=force,
            applied_moment_about_origin_Nmm=ext_moment.round(3).tolist(),
            drive_land_reaction_N=r0.round(4).tolist(),idler_journal_reaction_N=r1.round(4).tolist(),
            weighted_output_port_displacement_mm=(displacement@weights).round(5).tolist(),
            max_displacement_mm=round(float(norms.max()),5),
            maximum_at_xyz_mm=xyz[norms.argmax()].round(3).tolist()))
    return dict(edge_target_mm=size,tetrahedra=int(mesh.t.shape[1]),nodes=int(len(xyz)),
                drive_patch_nodes=int(top.sum()),idler_radial_nodes=int(journal.sum()),results=result)

if __name__=='__main__':
    info=dict(method='Fully dense homogeneous isotropic linear solid. Nominal assumed E=1500 MPa, nu=0.34. F02 drive-side upper bolt lands clamped; steel idler sleeve bore constrained only in local X and Y (Z sliding). Equal quarter loads on 4 output-face bolt lands, area-weighted within each land. X=20 N transverse creates approx 0.48 Nm about Z; Z=10 N pries axially. Mesh is actual F02 FDM CAD. Screw/nut/spline clearance, bolt slip, bearing flexibility, infill, layer anisotropy, creep, temperature, impact and fatigue not included. Results are stiffness screening, not rated strength or safety factors.',
              meshes=[test(s) for s in [1.7,1.20]])
    (OUT/'fork_stiffness.json').write_text(json.dumps(info,indent=2)+'\n')
    print(json.dumps(info,indent=2),flush=True)
