from common import *
import numpy as np
def pose():
 import mujoco as mj
 assets=read(T/'assembly/parts.json');param=read(T/'training/model/parameters.json')
 m=mj.MjModel.from_xml_path(str(S/'balance.xml'));d=mj.MjData(m);mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
 loc={}
 for b in range(1,m.nbody):
  k=m.body(b).name
  anchor=param['joints'][k[:-5]]['anchor_CAD_mm'] if k!='torso' else param['neutral_root_cad_mm']
  M=np.eye(4);M[:3,:3]=d.xmat[b].reshape(3,3);M[:3,3]=d.xpos[b]*1e3-M[:3,:3]@anchor;loc[k]=M
 out=[];valid={p['name'] for p in read(E/'mass.json')}
 for o in assets:
  key=o['part'];n=o['name']
  if n not in valid and key!='REF_SM30BL_shaft':continue
  b=o['motion']+'_link' if o['motion'] else 'torso'
  file=S/'assets'/(key+'.stl') if key!='REF_SM30BL_shaft' else R/o['mesh']
  assert file.is_file(),file
  rgb=o['color'][:3]
  if key in ['head_L','head_R','body_L','body_R']:rgb=[.91,.855,.73]
  if key in ['left_shin','right_shin','trunk','left_thigh','right_thigh']:rgb=[.015,.32,.293]
  if key=='face':rgb=[.012,.091,.124]
  if key in ['lower_bill','left_foot','right_foot']:rgb=[1.,.32,.016]
  if key=='REF_SM30BL_case':rgb=[.032,.042,.049]
  out.append([key,str(file),rgb,(loc[b]@o['matrix']).tolist(),n])
 write(D/'pose.json',out)
 text=(F/'render15.py').read_text()
 text=text[:text.index('pose=read')]+"pose=read(D/'pose.json')\n"+text[text.index('bpy.ops.wm.read_factory'):]
 text=text[:text.index('for info,')]+"""for key,path,rgb,m,n in pose:
 pieces.append((key,path,rgb,Matrix(m)))
"""+text[text.index('for turn,'):]
 text=text.replace("D/'simple.png'","D/'MicroDuck_SM30BL_P1/preview.png'").replace("(-40,-2.02),(8,2.04)","(-40,-2.06),(78,1.97)").replace('samples=15','samples=24')
 (D/'render.py').write_text(text)
def view():
 import trimesh as tm
 scene=tm.Scene()
 for k,path,rgb,m,n in read(D/'pose.json'):
  obj=tm.load(path).apply_transform(m).apply_scale(.001)
  obj.apply_transform(tm.transformations.rotation_matrix(-np.pi/2,[1,0,0]))
  obj.visual.face_colors=np.array([*(255*np.clip(rgb,0,1)**.4545),255],np.uint8)
  scene.add_geometry(obj,node_name=n,geom_name=n)
 scene.export(K/'assembly.glb');s=tm.load_scene(K/'assembly.glb')
 assert len(s.geometry)==len(read(D/'pose.json'))
 print(s.bounds*1e3,s.extents*1e3,len(s.geometry))
 write(E/'dimensions.json',dict(visual_xyz_mm=s.extents[[0,2,1]]*1e3,parts=len(s.geometry)))
if __name__=='__main__':globals()[sys.argv[1]]()
