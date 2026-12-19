from inspectmesh import *
from scipy.ndimage import distance_transform_edt
import shapely as sh
def local(m):
 o=solid(m)
 def gap(x,y):
  a=o.ray_cast([x,y,425],[x,y,374])
  return a[0].position[2]-a[1].position[2] if len(a)>1 else 0.
 mat=np.array([[gap(x,y)for x in np.linspace(-35,-5,301)]for y in np.linspace(28,3,251)])
 eligible=mat[distance_transform_edt(mat>0)>=10]
 before=np.array([gap(x,y)for x,y in [(-25,12),(-21,21),(-15,9)]])
 return [dict(samples=mat.size,missing=int((mat==0).sum()),thin=int(((mat>0)&(mat<.4)).sum()),min_outside_rim=eligible.min(),readings=before.tolist()),mat]
if __name__=='__main__':
 data={};matrices=[]
 for t,f in [('old','baseline/cad/head_L.stl'),('stock','fixed_L.stl'),('trial','trial296/cad/head_L.stl')]:
  r,m=local(tr.load(D/f));print(t,r,flush=True);data[t]=r;matrices.append(m)
 (D/'samples.json').write_text(json.dumps(data,indent=2));np.savez_compressed('heights.npz',z=matrices)
