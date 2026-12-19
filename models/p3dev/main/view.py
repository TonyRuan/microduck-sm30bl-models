from init import *
import numpy as np
V=S
save=write
import trimesh as tm
scene=tm.Scene();pose=read(R/'release15/pose.json');views=[];updated=[]
for key,path,rgb,mat,n in pose:
 M=np.array(mat);M[2,3]-=8.547952
 for side,sig in [('left',1),('right',-1)]:
  if n.startswith(side+'_ankle__') or n==side+'_foot':M[1,3]-=sig*10
  if n==side+'_foot':path=str(V/'assets/P2'/(n+'.stl'))
  if n==side+'_shin':path=str(V/'assets/P3'/(n+'.stl'))
 updated.append([key,path,rgb,M,n])
 obj=tm.load(path).apply_transform(M).apply_scale(.001)
 obj.apply_transform(tm.transformations.rotation_matrix(-np.pi/2,[1,0,0]))
 obj.visual.face_colors=np.array([*(255*np.clip(rgb,0,1)**.4545),255],np.uint8)
 scene.add_geometry(obj,node_name=n,geom_name=n)
scene.export(K/'P3.glb');s=tm.load_scene(K/'P3.glb');assert len(s.geometry)==len(pose)
print(s.bounds*1e3,s.extents*1e3,len(s.geometry))
save(E/'dimensions.json',dict(visual_xyz_mm=s.extents[[0,2,1]]*1e3,parts=len(s.geometry)))
for i,nodes in enumerate([read(R/"p2study/core/updated.json"),updated]):
 for k,p,rgb,m,n in nodes:
  if not any(u in n for u in ['_knee','_ankle','_shin','_foot','_thigh']):continue
  t=tm.transformations.rotation_matrix(-.48,[0,0,1])@m;t[1,3]+=(i-.5)*310
  if i==0 and (k.endswith('_shin')or k.endswith('_foot')):rgb=[.39,.48,.54]
  views.append([k,p,rgb,t,n])
save(D/'views.json',views);save(D/'updated.json',updated)
s=(R/'release15/render.py').read_text().replace("D/'pose.json'","D/'views.json'").replace('1120','724').replace('1840','1640').replace('(-40,-2.06),(78,1.97)','(0,0)').replace('12,0,5.13','12,0,4.15').replace('0,0,2.17','0,0,.99').replace('8.95','6.45').replace("D/'MicroDuck_SM30BL_P1/preview.png'","D.parent/'MicroDuck_SM30BL_P3/ankles.png'")
s=s.replace('@Matrix.Translation((37,0,0))','')
(D/'compare_render.py').write_text(s)
s=(R/'release15/render.py').read_text().replace("D/'pose.json'","D/'updated.json'").replace("D/'MicroDuck_SM30BL_P1/preview.png'","D.parent/'MicroDuck_SM30BL_P3/preview.png'").replace('1120','910').replace('1840','1495').replace('8.95','8.85')
(D/'render.py').write_text(s)
