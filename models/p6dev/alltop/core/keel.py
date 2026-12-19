"""Restore original windows by intersecting the earlier swept stock. Preserve later
tool-access cuts, P4 trimming planes and hip yaw running clearance."""
from geom import *
from scipy.ndimage import distance_transform_edt,gaussian_filter
from skimage.measure import marching_cubes
M=md.Manifold
def pin(radius,h,n,a,b):
    trans=tm.geometry.align_vectors([0,0,1],n);trans[:3,3]=h+a*n
    return M.cylinder(b-a,radius,radius,64).transform(trans[:3])
def combine(q):return M.batch_boolean(q,md.OpType.Add)
def restrict():
    g=root/'compact_small/simulation/cad_guard'
    d=json.loads((g/'geometry.json').read_text()); items=[t['name']for t in d['components']]
    lo=np.array([-43.,-53.,124.]);h=.48;shape=[234,223,206]
    a=np.zeros(shape,np.uint8)
    with np.load(g/'triangles.npz')as f:
        for side,sg in [('left',1),('right',-1)]:
            c=d['joints'][side+'_hip_yaw']['center']
            for suffix in ('_yaw_roll','_hip_roll/F01_fixed_saddle','_hip_roll/REF_SM30BL_case','_hip_roll/F02_moving_fork','_hip_roll/F03_drive_cheek','_hip_roll/moving_hardware'):
                if suffix=='_yaw_roll':m=orig(side+suffix)
                else:
                    i=items.index(side+suffix);m=tm.Trimesh(f['v'+str(i)],f['f'+str(i)])
                edges=[np.arange(l-1.1*h,r+1.2*h,h)for l,r in m.bounds.T]
                pos=np.argwhere(grid(m,edges))*h+np.array([e[0]+.5*h for e in edges])
                pos=pos[pos[:,2]>123]
                x,y,z=(pos-c).T;cx,cy,cz=c-lo
                iz=np.rint((z+cz)/h).astype(np.int32)
                for angle in np.arange(-23,21.1,.7):
                    r=np.deg2rad(angle*sg);C=np.cos(r);S=np.sin(r)
                    ix=np.rint((cx+C*x+S*y)/h).astype(np.int32);iy=np.rint((cy-S*x+C*y)/h).astype(np.int32)
                    ok=(ix>=0)&(ix<shape[0])&(iy>=0)&(iy<shape[1])&(iz>=0)&(iz<shape[2])
                    a[ix[ok],iy[ok],iz[ok]]=1
                print('yaw',side,suffix,len(pos),flush=True)
    f=1.48-gaussian_filter(distance_transform_edt(a==0,sampling=h).astype(np.float32),.52)
    f[[0,-1],:,:]=-1;f[:,[0,-1],:]=-1;f[:,:,[0,-1]]=-1
    v,i,*_=marching_cubes(f,0.,spacing=(h,)*3,allow_degenerate=False)
    q=tm.Trimesh(v+lo,i)
    if q.volume<0:q.invert()
    neg=solid(q).simplify(.08)
    assert neg.status()==md.Error.NoError
    b=neg.to_mesh64()
    np.savez_compressed('yaw_excl.npz',vertices=b.vert_properties,faces=b.tri_verts)
    return neg
def npzread(path):
    v=np.load(D/path)
    return M(md.Mesh64(np.ascontiguousarray(v['vertices'],float),np.ascontiguousarray(v['faces'],np.uint64)))
def keel(o,allowance=0,simplify=True):
    a=npzread('pre_keel.npz')
    neg=npzread('yaw_excl.npz') if (D/'yaw_excl.npz').exists() else restrict()
    pads=[]
    for port in ports('trunk'):
        n=np.array(port['normal'])
        for h in port['holes']:
            pads.extend([pin(5.0,np.array(h),n,-2.,5.),pin(3.20,np.array(h),n,3.51,120.)])
    cylinders=[]
    for x,z,rx,rz in [(-30,184,6.6,14),(-30,163,5.4,6),(-20,149,6.0,5.4),(-6,141.5,7.8,6.5),(13.7,140,8.6,7.6),(33.7,141.7,7.4,7.7),(48,151.7,6.5,9.0),(53.1,171.8,5.5,8.6)]:
        cylinders.append(M.cylinder(120,1,1,56,center=True).rotate([90,0,0]).scale([rx+.32,1,rz+.32]).translate([x,0,z]))
    for sy in [-1,1]:
        for y,ry in [(12,5.5),(28,5.2)]:
            cylinders.append(M.cylinder(21.,1,1,48,center=True).rotate([0,90,0]).scale([1,ry+.3,6.8]).translate([-32,sy*y,208]))
    u=a^combine(cylinders)
    if allowance:
        for i in [-1.,1.]:
            # set the infill back from the original curved outer surface
            # to avoid coincident boundaries at the edges of reassigned material
            u=u^a.translate(i*allowance*np.array([.667,.955,.381]))
    u=u-combine(pads)-neg
    for n,t in [([-4,0,3],198.),([1,1,0],-72.),([1,-1,0],-72.),([3,0,-4],-989.)]:
        u=u.trim_by_plane(n,(t+.005)/np.linalg.norm(n))
    print('keel filler',u.volume(),u.status())
    merged=max((o+u).decompose(),key=lambda b:b.volume())
    return merged.simplify(.003)if simplify else merged
if __name__=='__main__':restrict()
