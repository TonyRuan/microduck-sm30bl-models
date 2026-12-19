"""Find an interior path within the rear rib and bound its thickness against the actual STL triangles."""
from common import *
from scipy.ndimage import distance_transform_edt,label
from scipy.sparse.csgraph import breadth_first_order
from scipy.sparse import coo_matrix
from numba import njit
sys.path.insert(0,str(ROOT/'compact_small/frame'))
from voxel import inside_grid

@njit
def connect(valid,start,end):
 a=valid.ravel();b=start.ravel();c=end.ravel()
 nx,ny,nz=valid.shape
 seen=np.full(len(a),-1,np.int32)
 queue=np.empty(np.sum(a),np.int32)
 head=0;tail=0
 for i in range(len(a)):
    if a[i] and b[i]:
        queue[tail]=i
        tail+=1;seen[i]=i
 while head<tail:
    i=queue[head];head+=1
    if c[i]:
        route=[i]
        while seen[i]!=i:
            i=seen[i];route.append(i)
        return np.array(route)
    for j in (i-1,i+1,i-nz,i+nz,i-ny*nz,i+ny*nz):
        if 0<=j<len(a) and a[j] and seen[j]<0:
            seen[j]=i;queue[tail]=j;tail+=1
 return np.empty(0,np.int32)
def run(path,h):
 mesh=trimesh.load_mesh(path)
 right=path.stem.startswith('right')
 if right:mesh.apply_transform(np.diag([1.,-1.,1.,1.]))
 edges=[np.arange(a,b+h,h) for a,b in [(-40.,-7.),(10.,56.),(119.,188.)]]
 mask=inside_grid(mesh,edges)
 X,Y,Z=[((a[1:]+a[:-1])/2).reshape(tuple(-1 if j==i else 1 for j in range(3))) for i,a in enumerate(edges)]
 start=np.broadcast_to((X>=-18)&(Y>41)&(Z>=126)&(Z<140),mask.shape).copy()
 end=np.broadcast_to((X>=-24)&(X<-13)&(Y>15)&(Y<32)&(Z>=175),mask.shape).copy()
 mask[[0,-1],:,:]=False;mask[:,[0,-1],:]=False;mask[:,:,[0,-1]]=False
 dist=distance_transform_edt(mask).astype(np.float32)*h
 best=None
 lo=0.;hi=7.
 for _ in range(11):
    mid=.5*(lo+hi)
    p=connect(dist>=mid,start,end)
    if len(p):
        best=p;lo=mid
    else:hi=mid
 assert best is not None
 indices=np.array(np.unravel_index(best,mask.shape)).T
 points=indices*h+np.array([e[0]+h/2 for e in edges])
 distances=[]
 for i in range(0,len(points),24):
    distances.extend(trimesh.proximity.closest_point(mesh,points[i:i+24])[1])
 dist=np.array(distances);i=int(dist.argmin())
 # The distance to a closed set is 1-Lipschitz. Every point on an edge is no
 # further than half a grid pitch from one endpoint.
 assert np.max(np.linalg.norm(np.diff(points,axis=0),axis=1))<=h*1.00001
 winding=solid(mesh).winding_number(points[:1])[0]
 assert winding>0 and dist.min()>h*.5
 if right:points[:,1]*=-1
 row=dict(name=path.stem,sha256=hashfile(path),voxel_mm=h,voxel_largest_radius_mm=lo,point_min_distance_mm=dist[i],
    conservative_diameter_mm=2*dist[i]-h,witness_xyz_mm=points[i].tolist(),path_start=points[0].tolist(),path_end=points[-1].tolist(),nodes=len(points))
 print(row,flush=True)
 row['path_xyz_mm']=points.round(5).tolist()
 return row
if __name__=='__main__':
 result=[]
 for h in (.30,.20):
    for side in ('left','right'):
        result.append(run(D/(side+'_yaw_roll.stl'),h))
        out('neck.json',result)
