"""Static relative load screen for three P6 stop wedges and one shared F02. mm, N, MPa."""
from pathlib import Path
import numpy as np, trimesh as tm, json, hashlib
from scipy.spatial.transform import Rotation
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import splu
from scipy.ndimage import label
from voxel import inside_grid
from scipy.spatial import cKDTree
report=Path(__file__).resolve().parent.parent
base=report.parent
def save(p,data):p.write_text(json.dumps(data,indent=1,default=lambda x:x.tolist(),allow_nan=False)+'\n')
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def read(k):
 d=json.loads((report/'local_frames.json').read_text())[k]
 path=report/'F02_reference.npz' if k=='F02' else base/'cad'/f'{k}.stl'
 if k=='F02':
  v=np.load(path);body=tm.Trimesh(v['vertices'],v['faces'])
 else:
  body=tm.load(path).apply_transform(np.linalg.inv(np.array(d['local_to_assembly_mm'])))
 return body,d['angle_deg'],sha(path)
def model(k,dx):
    m,angle,hsh=read(k)
    # Crop to the local F02 web or first four-bolt pad. No artificial restraint on cropped boundaries.
    lo,hi=([ -10.4,-14,-24.3],[11.,7.5,-18.2]) if k=='F02' else ([19.,-13.,-6.],[27.2,7.,19.])
    org=np.array(lo)+dx*np.array([.141,.237,.129])
    edges=[np.arange(x,y+dx,dx) for x,y in zip(org,hi)]
    a=inside_grid(m,edges)
    lab,n=label(a)
    cnt=np.bincount(lab.ravel())
    inds=np.argwhere(lab==1+cnt[1:].argmax())
    offsets=np.indices((2,2,2)).reshape(3,-1).T
    xyz,idx=np.unique((inds[:,None]+offsets).reshape(-1,3),axis=0,return_inverse=True)
    xyz=org+xyz*dx
    ids=(3*idx.reshape(-1,8,1)+np.arange(3)).reshape(-1,24)
    E=1500.;nu=.34;mu=E/(2*(1+nu));lam=mu*2*nu/(1-2*nu)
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
    if k=='F02':
        pts=np.array([[x,y,-24.]for x in (-5,5)for y in (-9,3)])
        direction=np.array([0.,0.,1.])
        M=np.eye(3)
        normal=np.array([-1.,0.,0.])
    else:
        pts=np.array([[23.,y,z]for z in (4,16) for y in (-9,3)])
        direction=np.array([1.,0.,0.])
        M=Rotation.from_euler('y',-angle,degrees=True).as_matrix()
        normal=M[:,0]
    off=xyz[:,None]-pts
    ht=off@direction
    rad=np.linalg.norm(off-ht[:,:,None]*direction,axis=2)
    mask=(abs(ht)<.79*dx)&(rad>=1.65)&(rad<=3.05)
    fixed=np.flatnonzero(mask.any(1))
    assert min(mask.sum(0))>3,mask.sum(0)
    # Sample planar pressure uniformly and transfer each quadrature point to its nearest FE node.
    load=np.zeros((len(xyz),3,2))
    arms=[];errors=[];areas=[];load_counts=[]
    tree=cKDTree(xyz)
    for j,extent in enumerate([2.7,1.35]):
        x=10. if k=='F02' else 10.01
        patches=np.array([[x,y,z] for y in -11+(np.arange(140)+.5)*.1 for z in -23+(np.arange(30)+.5)*(extent/30)])
        dist,pick=tree.query(patches@M.T)
        assert not np.intersect1d(pick,fixed).size
        lever=np.mean(-(xyz[pick]@M)[:,2])
        np.add.at(load[:,:,j],pick,1200./lever*normal/len(pick))
        arms.append(lever);errors.append(float(max(dist)));areas.append(14*extent);load_counts.append(len(np.unique(pick)))
    force=load.reshape(-1,2)
    idsfix=(fixed[:,None]*3+np.arange(3)).ravel()
    free=np.setdiff1d(np.arange(xyz.size),idsfix)
    U=np.zeros_like(force)
    U[free]=splu(K[free,:][:,free].tocsc(),permc_spec='MMD_AT_PLUS_A').solve(force[free])
    reaction=K@U-force
    assert np.allclose(reaction.reshape(-1,3,2).sum(0)+load.sum(0),0.,atol=1e-6)
    # Cell centre stresses, not Gauss-point extrema
    B=np.zeros((6,24))
    for i in range(3):B[i,i::3]=signs[:,i]/(4*dx)
    for i in range(3):
        j=(i+1)%3;B[i+3,j::3]=B[i,i::3];B[i+3,i::3]=B[j,j::3]
    stress=C@B@U[ids]
    vm=np.sqrt(.5*((stress[:,0]-stress[:,1])**2+(stress[:,1]-stress[:,2])**2+(stress[:,2]-stress[:,0])**2)+3*np.sum(stress[:,3:]**2,axis=1))
    res=[]
    for j,kind in enumerate(['full','outer_half']):
        F=1200./arms[j];delta=(force[:,j]@U[:,j])/F
        deg=np.degrees(delta/arms[j])
        quant=np.percentile(vm[:,j],[95,99,99.9,100])
        res.append(dict(patch=kind,nodes=load_counts[j],max_transfer_mm=errors[j],lever_mm=arms[j],force_N=F,mean_pressure_MPa=F/areas[j],
             mean_normal_motion_mm=delta,deg=deg,vm_p95_p99_p999_max_MPa=quant,peak_cell_local_mm=org+(inds[vm[:,j].argmax()]+.5)*dx))
    z=dict(key=k,sha256=hsh,dx=dx,E_MPa=E,nu=nu,torque_Nm=1.2,cell_count=len(ids),omitted=int(a.sum()-len(ids)),fixed_per_hole=mask.sum(0),result=res)
    save(report/'fea'/f'{k}_{dx}.json',z)
    print(k,dx,len(ids),[(round(v['mean_normal_motion_mm'],4),round(v['deg'],3),np.round(v['vm_p95_p99_p999_max_MPa'],2))for v in res],flush=True)
if __name__=='__main__':
 import sys
 for dx in [float(v) for v in sys.argv[1:]] or [.65,.5,.4]:
  for k in ('F02','neck_front','left_thigh','right_thigh'):model(k,dx)
