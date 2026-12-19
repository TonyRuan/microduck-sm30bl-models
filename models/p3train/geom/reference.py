import sys, json, itertools, os, time, numpy as np
from pathlib import Path
import xml.etree.ElementTree as ET
D=Path(__file__).resolve().parent;R=D.parents[1];S=D.parent/'simulation'
xml=ET.parse(S/'balance.xml')
joints=xml.findall('.//body/joint')
names=[v.attrib['name']for v in joints]
lim=np.rad2deg([np.fromstring(v.attrib['range'],sep=' ')for v in joints]).round(6)
stand=np.rad2deg(np.fromstring(xml.find('.//key').attrib['qpos'],sep=' ')[7:])
read=lambda p:json.loads(p.read_text())
def write(p,d):p.write_text(json.dumps(d,ensure_ascii=False,indent=2,default=lambda v:v.tolist(),allow_nan=False)+'\n')
V=S
save=write
import multiprocessing as mp
def init():
 global g,scan
 sys.path.insert(0,str(R/'form15'))
 import check15
 from validate import init as new,add
 from base import shift
 from audit import files as lightweight,parts
 import trimesh as tm
 g,_=new();scan=check15.check
 for j,k in enumerate(g.joint_names):g.centers[j]+=shift(k+'/',10,0,0)
 files={k:S/'assets'/(k.split('/')[-1]+'.stl')for k in ['trunk','head_yaw_roll','skin/head_L','skin/head_R','left_roll_pitch','right_roll_pitch']}
 for side in ['left','right']:
  files[side+'_shin']=S/'assets/P3'/(side+'_shin.stl')
  files['skin/'+side+'_foot']=S/'assets/P2'/(side+'_foot.stl')
 assert set(files)<=set(g.names)
 with np.load(R/'fit_42/training/cad_guard/triangles.npz')as arr:
  for i,k in enumerate(g.names):
   v=shift(k,10,0,0)
   if k not in files and not np.any(v):continue
   if k in files:M=tm.load(files[k])
   elif k.split('/')[-1]in lightweight:M=tm.load(lightweight[k.split('/')[-1]]).apply_transform(parts[k.replace('skin/','').replace('/','__')]['matrix'])
   else:M=tm.Trimesh(arr[f'v{i}'],arr[f'f{i}'],process=False)
   add(g,k,g.node[i],M.apply_translation(v))
 assert list(g.joint_names)==list(read(V/'bounds.json'))
def ranges(grid,c):
 b=np.flatnonzero(np.diff(np.r_[False,c,False]))
 return [[grid[i],grid[j-1]] for i,j in b.reshape(-1,2)]
def solo():
 init();print(g.joint_names,len(g.names),len(g.pairs),flush=True);st=time.time()
 for i,k in enumerate(names):
  qs=np.arange(*[lim[i,0],lim[i,1]+.01],1.)
  rows=stand+np.outer(qs-stand[i],np.eye(15)[i])
  d=scan(np.deg2rad(rows),g);print(k,ranges(qs,~np.isin(np.arange(len(rows)),[j for hit in d['hits'].values()for j in hit])),list(d['hits'])[:5],round(time.time()-st,2),flush=True)
if __name__=='__main__':solo()
