from pathlib import Path
import numpy as np, trimesh as tm, fcl, manifold3d as md
from scipy.spatial.transform import Rotation
from geom.cadcheck import make
root=Path(__file__).resolve().parent;P=root.parent/'P6'
config={'neck_front':(55.,np.eye(3),np.array([52.85902,0.,218.247952]),'neck_pitch'),
'left_thigh':(54.,np.array([[0,0,-1],[0,-1,0],[-1,0,0]]),np.array([7.438948,89,141.247952]),'left_hip_pitch'),
'right_thigh':(54.,np.array([[0,0,-1],[0,1,0],[-1,0,0]]),np.array([7.438948,-89,141.247952]),'right_hip_pitch')}
def transform(key):
 d,R,c,z=config[key];T=np.eye(4);T[:3,:3]=R;T[:3,3]=c;return T
def local(key,part=None):
 p=part if part else P/f'simulation/assets/{key}.stl'
 a=tm.load(p);return a.apply_transform(np.linalg.inv(transform(key)))
def section(a,y):
 v=a.vertices[:,[0,2,1]].copy();v[:,2]*=-1
 b=md.Manifold(md.Mesh64(np.array(v,dtype='f8'),np.array(a.faces,dtype='u8')))
 return b.slice(-y).simplify(.025).to_polygons()
if __name__=='__main__':
 for key in config:
  a=local(key)
  print(key,a.bounds)
  for y in [-9,-6,-3,1,3]:
   print(y,[v[v[:,1]<6].round(3).tolist()for v in section(a,y) if len(v)>0 and v[:,1].min()<5])
  if key!='right_thigh':
   b=local(key,config[key][-1]+'__F02_moving_fork.stl')
   print('F02',b.bounds,[v.round(3).tolist()for v in section(b,-3)])
