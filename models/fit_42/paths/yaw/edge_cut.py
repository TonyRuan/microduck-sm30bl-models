"""Find the shortest boundary separating the unsupported forward tip from the rigid right hip."""
from common import *
from scipy.sparse.csgraph import maximum_flow,breadth_first_order
from scipy.sparse import coo_matrix
mesh=trimesh.load_mesh(D/'before_lip/right_yaw_roll.stl')
idx=mesh.face_adjacency
edges=mesh.face_adjacency_edges
xyz=mesh.triangles_center
x,y,z=xyz.T
a=np.where((x>=24.)&(y<-44.)&(z<170.)&(z>166.))[0]
b=np.where((x<14.)|(z>177.)|(z<164.)|(y>-29.))[0]
n=len(x)
cost=np.rint(np.linalg.norm(np.diff(mesh.vertices[edges],axis=1),axis=2).ravel()*1e4).astype(np.int32)+1
u=np.r_[idx[:,0],idx[:,1],np.full(len(a),n),b];v=np.r_[idx[:,1],idx[:,0],a,np.full(len(b),n+1)]
w=np.r_[cost,cost,np.full(len(a)+len(b),1000000)]
G=coo_matrix((w,(u,v)),shape=(n+2,n+2)).tocsr()
res=maximum_flow(G,n,n+1)
remain=G-res.flow;remain.eliminate_zeros()
subset=breadth_first_order(remain,n,return_predecessors=False)
cut=np.sum(np.isin(idx,subset),axis=1)==1
p=mesh.vertices[edges[cut]]
result=dict(sha256=hashfile(D/'before_lip/right_yaw_roll.stl'),faces=len(subset)-1,boundary_edges=len(p),perimeter_mm=res.flow_value/1e4,lo=p.min(axis=(0,1)).tolist(),hi=p.max(axis=(0,1)).tolist())
xyz=np.unique(p.reshape(-1,3),axis=0)
assert len(xyz)==3
result.update(cut_xyz_mm=xyz.tolist(),cut_area_mm2=float(np.linalg.norm(np.cross(xyz[1]-xyz[0],xyz[2]-xyz[0]))*.5))
print(result,flush=True)
out('before_lip/edge_cut.json',result)
