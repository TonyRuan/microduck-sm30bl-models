"""Locate concentrated strain energy under forward load on the hip bridge at the port."""
from pathlib import Path
import json
import sys
import numpy as np
from scipy.ndimage import label
from scipy.sparse.linalg import splu
from skfem import Basis, ElementTetP1, ElementVector, MeshTet, asm
from skfem.models.elasticity import lame_parameters, linear_elasticity
import trimesh
from compare import ROOT,HERE,PORTS,UPDATE,digest
sys.path.insert(0,str(ROOT/'compact_small/frame'))
from voxel import inside_grid


def scan(name):
    dx=1.40
    meta=PORTS[name]
    history=HERE/'no_ribs'
    raw=trimesh.load_mesh(history/(name+'.stl'))
    origin=np.array(meta['ports'][0]['center'])+dx*np.array([.231,.426,.327])
    lo=np.floor((raw.bounds[0]-origin)/dx).astype(int)-1
    hi=np.ceil((raw.bounds[1]-origin)/dx).astype(int)+1
    edges=[origin[i]+np.arange(lo[i],hi[i]+1)*dx for i in range(3)]
    groups,n=label(inside_grid(raw,edges))
    inds=np.argwhere(groups==1+np.argmax(np.bincount(groups.ravel())[1:]))
    offsets=np.array([[0,0,0],[0,0,1],[0,1,0],[0,1,1],[1,0,0],[1,0,1],[1,1,0],[1,1,1]])
    xyz,indices=np.unique((inds[:,None]+offsets).reshape(-1,3),axis=0,return_inverse=True)
    corners=indices.reshape(-1,8)
    pattern=np.array([[0,1,3,7],[0,3,2,7],[0,2,6,7],[0,6,4,7],[0,4,5,7],[0,5,1,7]])
    cells=corners[:,pattern].reshape(-1,4)
    xyz=origin+(xyz+lo)*dx
    mesh=MeshTet(np.ascontiguousarray(xyz.T),np.ascontiguousarray(cells.T))
    basis=Basis(mesh,ElementVector(ElementTetP1()))
    lam,mu=lame_parameters(1500.,.34)
    mat=asm(linear_elasticity(lam,mu),basis)

    def patch(port):
        h=np.array(port['holes']);n=np.array(port['normal'])
        delta=xyz[:,None]-h
        depth=delta@n
        rad=np.linalg.norm(delta-depth[:,:,None]*n,axis=2)
        hits=(abs(depth)<dx*.77)&(rad<4.3)&(rad>=1.6)
        return np.flatnonzero(hits.any(axis=1))
    fixed,load=map(patch,meta['ports'])
    boundary=basis.nodal_dofs[:,load].T.ravel()
    internal=np.setdiff1d(np.arange(basis.N),np.r_[basis.nodal_dofs[:,fixed].ravel(),boundary])
    offset=xyz[load]-np.array(meta['ports'][1]['center'])
    rigid=np.zeros((len(load),3,6))
    rigid[:,:,:3]=np.eye(3)
    for i in range(3):rigid[:,:,3+i]=np.cross(np.eye(3)[i],offset)
    rigid=rigid.reshape(-1,6)
    K=json.loads((history/f'{name}_1.4.json').read_text())
    assert digest(history/(name+'.stl'))==K['file_sha256']
    prescribed=np.linalg.solve(np.array(K['common_carriage_stiffness_N_mm_rad']),np.array([10.,0,0,0,0,0]))
    u=np.zeros(basis.N)
    u[boundary]=rigid@prescribed
    rhs=-mat[internal,:][:,boundary]@u[boundary]
    solver=splu(mat[internal,:][:,internal].tocsc())
    u[internal]=solver.solve(rhs)
    del solver
    disp=u[basis.nodal_dofs].T
    X=xyz[cells];B=X[:,1:]-X[:,:1]
    U=disp[cells]
    grad=np.linalg.solve(B,U[:,1:]-U[:,:1])
    e=(grad+grad.transpose(0,2,1))*.5
    energy=(.5*lam*np.trace(e,axis1=1,axis2=2)**2+mu*np.sum(e**2,axis=(1,2)))*(dx**3/6)
    assert abs(energy.sum()-.5*10*prescribed[0]) < 1.e-6
    centers=X.mean(axis=1)
    grouped={}
    for size in (5,10):
        coords=np.floor(centers/size).astype(int)*size
        key,inv=np.unique(coords,axis=0,return_inverse=True)
        values=np.bincount(inv,weights=energy)/energy.sum()
        order=np.argsort(-values)
        grouped[size]=[dict(low_xyz_mm=key[i].tolist(),energy_pct=round(float(100*values[i]),3)) for i in order[:16]]
    z=centers[:,2];hist=[]
    for z0 in np.arange(115,220,5):
        mask=(z>=z0)&(z<z0+5)
        hist.append(dict(z_mm=int(z0),energy_pct=round(float(100*energy[mask].sum()/energy.sum()),3)))
    result=dict(sha256=K['file_sha256'],dx=dx,force_x_N=10,
                strain_energy_Nmm=float(energy.sum()),port_translation_x_mm=float(prescribed[0]),
                blocks=grouped,by_height_mm=hist)
    print(name,'10mm',grouped[10][:5],'z',sorted(hist,key=lambda h:-h['energy_pct'])[:6],flush=True)
    (history/f'{name}_energy.json').write_text(json.dumps(result,indent=2)+'\n')


if __name__=='__main__':
    for name in ('left_yaw_roll','right_yaw_roll'):scan(name)
