"""Check the small asymmetric front lip in a local front-right crop."""
from neck import *
def edge(h):
 mesh=trimesh.load_mesh(D/'before_lip/right_yaw_roll.stl')
 edges=[np.arange(a,b+h,h) for a,b in [(7.,37.),(-49.,-18.),(161.,186.)]]
 mask=inside_grid(mesh,edges)
 X,Y,Z=[((a[1:]+a[:-1])/2).reshape(tuple(-1 if j==i else 1 for j in range(3))) for i,a in enumerate(edges)]
 start=np.broadcast_to((X>=24.)&(Y<-44.)&(Z<170.),mask.shape).copy()
 end=np.broadcast_to((X<=12.)&(Y>-33.)&(Z>173.),mask.shape).copy()
 mask[[0,-1],:,:]=False;mask[:,[0,-1],:]=False;mask[:,:,[0,-1]]=False
 groups,count=label(mask)
 counts=np.bincount(groups.ravel())[1:]
 largest=[]
 for j in np.argsort(counts)[-3:]:
    sel=np.argwhere(groups==j+1)
    xyz=(sel+.5)*h+np.array([a[0] for a in edges])
    largest.append(dict(mm3=counts[j]*h**3,lo=xyz.min(0).round(3).tolist(),hi=xyz.max(0).round(3).tolist()))
 result=dict(step=h,regions=largest,connected=bool(len(connect(mask,start,end))))
 if result['connected']:
    dist=distance_transform_edt(mask).astype(np.float32)*h
    lo,hi=0.,2.
    for _ in range(10):
        mid=.5*(lo+hi)
        p=connect(dist>=mid,start,end)
        if len(p):best=p;lo=mid
        else:hi=mid
    indices=np.array(np.unravel_index(best,mask.shape)).T
    points=indices*h+np.array([e[0]+h/2 for e in edges])
    distances=[]
    for i in range(0,len(points),24):distances.extend(trimesh.proximity.closest_point(mesh,points[i:i+24])[1])
    dist=np.array(distances);i=int(dist.argmin())
    result.update(voxel_diameter=2*lo,witness=points[i].round(3).tolist(),path_min_diameter_mm=2*dist[i]-h)
 print(result,flush=True);return result
if __name__=='__main__':
 results=[]
 for h in (.50,.25,.18,.125,.10):
    results.append(edge(h));out('before_lip/edge.json',results)
