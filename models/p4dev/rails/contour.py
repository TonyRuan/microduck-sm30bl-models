from models import *
from scipy.spatial.transform import Rotation
from scipy.spatial import ConvexHull
def calc(dst,k,fn):
 q=np.load(fn)['qpos'];origin=np.array([0,0,180])
 nz=Rotation.from_quat(q[:,[4,5,6,3]]).as_matrix()[:,2,:]
 base=q[:,2]*1000
 cl=np.vstack(list(read(dst/'profile.json')['rails'].values()))
 sim=base+np.min(nz@(cl-origin).T,axis=1)-5.
 pts=np.vstack([tm.load(f).vertices for f in (dst/'cad').glob('*.stl')]);pts=pts[ConvexHull(pts).vertices]
 z=base+np.min(nz@(pts-origin).T,axis=1);delta=(z-sim)
 print(k,sha(fn)[:7],len(q),round(z[-1000:].min(),3),round(z.min(),3),np.round([delta.min(),delta.max()],4))
 return dict(hash=sha(fn),frames=len(q),clear_last_1s_mm=z[-1000:].min(),cad_minus_capsule_mm=[delta.min(),delta.max()],min_z_mm=z.min())
if __name__=='__main__':
 dst=D/'deliver';checks={}
 for k in ('ff','fb','back','prone'):
  f=D.parent/'recovery/results'/(k+'.npz')
  checks[k]=calc(dst,k,f)
 save(dst/'checks/contour.json',checks)
