from pathlib import Path
import numpy as np, trimesh as tm, fcl, manifold3d as md
from scipy.spatial.transform import Rotation
import sys
report=Path(__file__).resolve().parents[1]
root=report.parent
P=root.parent if (root.parent/'simulation/balance.xml').exists() else root.parent/'P6'
sys.path.insert(0,str(P/'geom'))
from cadcheck import make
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
