"""Estimate how far the hanging shelf bends with a nominal 250 g pack, N and mm."""
import json
from pathlib import Path
import sys

import numpy as np
from skfem import Basis, ElementTetP1, ElementVector, asm, condense, solve
from skfem.models.elasticity import lame_parameters, linear_elasticity

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(PACKAGE/'thigh'))
from flex import gmsh_mesh

OUT=PACKAGE/'outputs/tray'

def calc(size, dims):
    mesh=gmsh_mesh(size, OUT/'rear_tray.step')
    xyz=mesh.p.T
    width=dims['tab_mating_plane_abs_y_mm']
    annuli=np.logical_or.reduce([np.linalg.norm(xyz[:,[0,2]]-xz,axis=1)<5.
                                 for xz in dims['holes_XZ_mm']])
    fixed_nodes=np.flatnonzero((abs(abs(xyz[:,1])-width)<1.e-4)&annuli)
    # Apply a uniform equivalent pressure across all shelf triangles within the
    # footprint of the reference pack. Nodes are weighted by tributary area.
    cmin=np.array(dims['cargo_min_mm']);cmax=cmin+dims['cargo_size_xyz_mm']
    surfaces=mesh.facets[:,mesh.boundary_facets()].T
    tri=xyz[surfaces]
    centroids=tri.mean(axis=1)
    floor=cmin[2]-.15
    pick=(np.max(abs(tri[:,:,2]-floor),axis=1)<1e-4)&(centroids[:,:2]>=cmin[:2]).all(1)&(centroids[:,:2]<=cmax[:2]).all(1)
    triangles=tri[pick]
    weights=.5*np.linalg.norm(np.cross(triangles[:,1]-triangles[:,0],triangles[:,2]-triangles[:,0]),axis=1)
    assert len(fixed_nodes)>20 and weights.sum()>900
    basis=Basis(mesh,ElementVector(ElementTetP1()))
    stiffness=asm(linear_elasticity(*lame_parameters(1500.,.34)),basis)
    rhs=np.zeros(basis.N)
    force=0.250*9.80665
    np.add.at(rhs,basis.nodal_dofs[2,surfaces[pick]].ravel(),-np.repeat(weights,3)*force/(3*weights.sum()))
    fixed=basis.nodal_dofs[:,fixed_nodes].ravel()
    displacement=solve(*condense(stiffness,rhs,D=fixed))
    peak=np.max(np.linalg.norm(displacement[basis.nodal_dofs],axis=0))
    return dict(target_edge_mm=size,tets=mesh.t.shape[1],loaded_area_mm2=round(weights.sum(),2),perpendicular_force_N=round(force,4),
                fixed_bolt_land_nodes=len(fixed_nodes),maximum_displacement_mm=round(peak,5))

if __name__=='__main__':
    dims=json.loads((OUT/'tray.json').read_text())
    result=dict(method='Fully dense, homogeneous isotropic linear PETG reference E=1500 MPa, nu=0.34; flat shell mating annuli at all four bolt centres rigidly held. Static 250 g equivalent pressure on horizontal shelf over sample cargo footprint. Layer adhesion, wall flex of chassis, fasteners, straps, impacts and fatigue omitted.',
                trials=[calc(size,dims) for size in [2.8,2.1]])
    (OUT/'flex.json').write_text(json.dumps(result,indent=2)+'\n')
    print(result)
