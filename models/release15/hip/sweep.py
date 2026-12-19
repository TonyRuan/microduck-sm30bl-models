from quick import *
from construct import save
import time
def radius(name,j):
 c=g.centers[10*j];a=g.centers[10*j+1]
 k=g.names.index(name);mid=g.mid[k];half=g.half[k]
 if g.node[k]==10*j+1:return [np.linalg.norm((abs(mid-c)+half)[:2]),0]
 assert g.node[k]==10*j+2 and a[1]==c[1]
 p=np.linalg.norm((abs(mid-a)+half)[1:])
 return [np.hypot(abs(mid[0]-c[0])+half[0],p),p]
def sweep(piece,hy,hr):
 fresh=setup()
 result={}
 for j,side in enumerate(sides):
  key=side+'_hip_roll/'+piece
  obj=g.objects[g.names.index(key)]
  ry,rr=radius(key,j)
  print(key,ry,rr,flush=True)
  inter=ry*np.deg2rad(hy)/2+rr*np.deg2rad(hr)/2
  cases=[]
  for y in np.linspace(-6,6,1+round(12/hy)):
   for a in np.linspace(-11,11,1+round(22/hr))if hr else [0.]:
    obj.setTransform(eff(j,y,a))
    d,p=distance(obj,fresh)
    cases.append((d,y,a,p))
  def summary(limit):
   subset=[v for v in cases if abs(v[1])<=limit+1.e-10]
   d,y,a,p=min(subset,key=lambda x:x[0])
   return dict(n=len(subset),nearest_mm=d,yaw_deg=y,roll_deg=a,points_mm=p,continuous_lower_mm=d-inter)
  result[key]=dict(yaw_grid_deg=hy,roll_grid_deg=hr,arm_bounds_mm=[ry,rr],grid_error_bound_mm=inter,at_5=summary(5),at_6=summary(6))
  print(key,result[key],flush=True)
 save(D/(piece+'.json'),result)
if __name__=='__main__':
 for name in sys.argv[1:]:
  if name=='F03':sweep('F03_drive_cheek',.25,.25)
  elif name=='plugs':sweep('rear_plugs',.1,0.)
  elif name=='case':sweep('REF_SM30BL_case',.02,0.)
  elif name=='saddle':sweep('F01_fixed_saddle',.1,0.)
