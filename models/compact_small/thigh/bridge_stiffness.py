"""Compare local printed beams under identical distributed service loads (mm, N)."""
import hashlib
from io import BytesIO
import os
import json
import sys
from pathlib import Path

import numpy as np
from scipy.ndimage import label as voxel_components
from scipy.sparse.linalg import splu
from skfem import Basis, ElementTetP1, ElementVector, MeshTet, asm
from skfem.models.elasticity import lame_parameters, linear_elasticity
import trimesh

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'compact_small/frame'))
from voxel import inside_grid

def run(edition, name, dx):
    base=ROOT/edition/'outputs/frame'
    manifest=json.loads((base/'placement.json').read_text())['links'][name]
    stl=base/manifest['mesh']
    source=stl.read_bytes()
    digest=hashlib.sha256(source).hexdigest()
    raw=trimesh.load_mesh(BytesIO(source),file_type="stl")
    # A fixed phase per port and midpoint-filled volume prevent STL slivers
    # from dictating FE size. Compare two voxel refinements, with identical
    # boundary and load idealisations. A conforming tetrahedral split lets
    # the calculation resolve bending and shear throughout the body.
    origin=np.array(manifest['ports'][0]['center'])+dx*np.array([.231,.426,.327])
    lo=np.floor((raw.bounds[0]-origin)/dx).astype(int)-1
    hi=np.ceil((raw.bounds[1]-origin)/dx).astype(int)+1
    edges=[origin[i]+np.arange(lo[i],hi[i]+1)*dx for i in range(3)]
    mask=inside_grid(raw,edges)
    groups,count=voxel_components(mask)
    size=np.bincount(groups.ravel(),minlength=count+1)
    primary=1+size[1:].argmax()
    detached=int(mask.sum()-size[primary])
    inds=np.argwhere(groups==primary)
    offsets=np.array([[0,0,0],[0,0,1],[0,1,0],[0,1,1],[1,0,0],[1,0,1],[1,1,0],[1,1,1]])
    xyz,indices=np.unique((inds[:,None]+offsets).reshape(-1,3),axis=0,return_inverse=True)
    corners=indices.reshape(-1,8)
    pattern=np.array([[0,1,3,7],[0,3,2,7],[0,2,6,7],[0,6,4,7],[0,4,5,7],[0,5,1,7]])
    cells=corners[:,pattern].reshape(-1,4)
    xyz=origin+(xyz+lo)*dx
    mesh=MeshTet(np.ascontiguousarray(xyz.T),np.ascontiguousarray(cells.T))
    basis=Basis(mesh,ElementVector(ElementTetP1()))
    mat=asm(linear_elasticity(*lame_parameters(1500.,.34)),basis)
    def patch(port):
        h=np.array(port['holes']);n=np.array(port['normal'])
        delta=xyz[:,None]-h
        depth=delta@n
        rad=np.linalg.norm(delta-depth[:,:,None]*n,axis=2)
        # Nodes around the four cartridge port holes at their mating surface.
        selected=(abs(depth)<dx*.77)&(rad<4.3)&(rad>=1.6)
        assert selected.sum(0).min()>=5, (edition,name,'incomplete physical port',selected.sum(0).tolist())
        return np.flatnonzero(selected.any(axis=1))
    patches=[patch(p) for p in manifest['ports']]
    fix=np.unique(np.concatenate(patches[:-1]));load=patches[-1]
    assert len(fix)>40 and len(load)>40
    fixed=basis.nodal_dofs[:,fix].ravel()
    free=np.setdiff1d(np.arange(basis.N),fixed)
    solver=splu(mat[free,:][:,free].tocsc())
    cases=[]
    for label,force in [('vertical',np.array([0.,0.,20.])),('lateral',np.array([0.,10.,0.]))]:
        rhs=np.zeros(basis.N);rhs[basis.nodal_dofs[:,load]]=force[:,None]/len(load)
        u=np.zeros(basis.N);u[free]=solver.solve(rhs[free]);vec=u[basis.nodal_dofs]
        cases.append(dict(case=label,force_xyz_N=force.tolist(),
            force_direction_port_displacement_mm=round(float(np.mean(vec[:,load],axis=1)@(force/np.linalg.norm(force))),4),
            peak_displacement_mm=round(float(np.linalg.norm(vec,axis=0).max()),4)))
    del solver
    catalog=json.loads((base/'placement.json').read_text())['links']
    origin_top=(np.mean([np.array(catalog[k]['ports'][1]['center']) for k in ('neck_front','neck_rear')],axis=0)
                if name.startswith('neck_') else np.array(manifest['ports'][-1]['center']))
    imposed=basis.nodal_dofs[:,load].T.ravel()
    inner=np.setdiff1d(free,imposed)
    solve_inner=splu(mat[inner,:][:,inner].tocsc())
    offset=xyz[load]-origin_top
    rigid=np.zeros((len(load),3,6))
    rigid[:,:,:3]=np.eye(3)
    for i in range(3):rigid[:,:,3+i]=np.cross(np.eye(3)[i],offset)
    rigid=rigid.reshape(-1,6)
    coupling=mat[inner,:][:,imposed]@rigid
    # Moving the common rigid head carriage six ways yields a port
    # stiffness matrix at its shared centre. The two beams add in parallel.
    condensed=(rigid.T@(mat[imposed,:][:,imposed]@rigid)-coupling.T@solve_inner.solve(coupling)).tolist()
    return dict(name=name,edition=edition,pitch_mm=dx,file_sha256=digest,
                clamped_ports=[p['joint'] for p in manifest['ports'][:-1]],loaded_port=manifest['ports'][-1]['joint'],
                occupied_cells=len(inds),detached_voxel_cells=detached,omitted_detached_mm3=round(detached*dx**3,2),tetrahedra=mesh.t.shape[1],computed_volume_mm3=round(len(inds)*dx**3,1),
                solid_volume_mm3=round(float(raw.volume),1),clamped_nodes=len(fix),loaded_nodes=len(load),cases=cases,
                rigid_patch_origin_neutral_xyz_mm=origin_top.tolist(),common_carriage_stiffness_N_mm_rad=condensed)
if __name__=='__main__':
    names=sys.argv[1:] or ['left_shin','neck_front','neck_rear']
    for name in names:
        out=ROOT/'compact_small/outputs/validation'/('bridge_stiffness_'+name+'.json')
        cached=json.loads(out.read_text()).get('trials',[]) if out.exists() else []
        rows=[]
        for dx in [1.40,1.05]:
            for edition in ['compact','compact_small']:
                base=ROOT/edition/'outputs/frame'
                row=json.loads((base/'placement.json').read_text())['links'][name]
                digest=hashlib.sha256((base/row['mesh']).read_bytes()).hexdigest()
                same=next((r for r in cached if r['pitch_mm']==dx and r['edition']==edition
                           and r['file_sha256']==digest and 'common_carriage_stiffness_N_mm_rad' in r),None)
                result=run(edition,name,dx) if same is None or os.environ.get("MDFIT_FORCE_EDITION")==edition else same
                rows.append(result);print(result,flush=True)
        out=ROOT/'compact_small/outputs/validation'/('bridge_stiffness_'+name+'.json')
        out.write_text(json.dumps(dict(method='Midpoint voxelized actual STL split into linear tets; both variants share 1.40/1.05 mm grid with same phase relative to first port, isotropic E=1500 MPa, nu=0.34. Four annular lands on every port except the last fully held. The last port is assigned a pure distributed vertical 20 N or lateral 10 N. Intended only for direct stiffness comparison, no proof of absolute strength, infill or real tightening.',trials=rows),indent=2)+'\n')

    pair_files=[ROOT/'compact_small/outputs/validation'/('bridge_stiffness_neck_'+side+'.json') for side in ('front','rear')]
    if all(p.exists() for p in pair_files):
        groups=[json.loads(p.read_text())['trials'] for p in pair_files]
        combined=[]
        for f,b in zip(*groups):
            if not f.get('common_carriage_stiffness_N_mm_rad') or not b.get('common_carriage_stiffness_N_mm_rad'):continue
            K=np.array(f['common_carriage_stiffness_N_mm_rad'])+np.array(b['common_carriage_stiffness_N_mm_rad'])
            assert np.linalg.eigvalsh(K).min()>0
            cases=[]
            for name,load in [('down_20N',[0,0,-20,0,0,0]),('side_10N',[0,10,0,0,0,0]),('down_20N_40mm_forward',[0,0,-20,0,800,0])]:
                q=np.linalg.solve(K,load)
                cases.append(dict(case=name,head_port_translation_mm=q[:3].round(5).tolist(),
                                  head_port_rotation_deg=np.degrees(q[3:]).round(5).tolist()))
            combined.append(dict(edition=f['edition'],pitch_mm=f['pitch_mm'],cases=cases))
        if combined:
            out=ROOT/'compact_small/outputs/validation/neck_pair_stiffness.json'
            out.write_text(json.dumps(dict(method='Both neck bridges fitted between the same two rigid motor housings. Four bolt lands on each lower face held and four lands on each upper face kinematically coupled to a common rigid carriage. Stiffness summed at that carriage, central and eccentrically loaded. Mesh and material assumptions as in component reports.',trials=combined),indent=2)+'\n')
