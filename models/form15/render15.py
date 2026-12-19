"""blender -b -t 8 --python combined_render.py"""
import bpy,math,json,os
from pathlib import Path
from mathutils import Vector,Matrix
D=Path(__file__).resolve().parent
A=D.parent/'agile_hardware'
read=lambda f:json.loads(f.read_text())
pose=read(A/'model/full_pose.json')
valid={p['name'] for p in read(A/'model/full.json')}
assets=[v for v in read(D.parent/'fit_42/assembly/parts.json') if v['name'] in valid or v['part']=='REF_SM30BL_shaft']
assert len(pose)==len(assets)
bpy.ops.wm.read_factory_settings(use_empty=True)
s=bpy.context.scene;s.render.engine='CYCLES';s.cycles.samples=15;s.cycles.use_denoising=True
s.render.resolution_x=1840;s.render.resolution_y=1120;s.render.resolution_percentage=100
s.world=bpy.data.worlds.new('Studio');s.world.use_nodes=True
bg=s.world.node_tree.nodes['Background'];bg.inputs[0].default_value=(.83,.90,.97,1);bg.inputs[1].default_value=.6
s.view_settings.view_transform='AgX';s.view_settings.look='AgX - Medium High Contrast'
mats={};meshes={}
def mat(rgb):
 rgb=tuple(rgb)
 if rgb not in mats:
  a=bpy.data.materials.new(str(rgb));a.use_nodes=True
  b=a.node_tree.nodes.get('Principled BSDF');b.inputs['Base Color'].default_value=(*rgb,1);b.inputs['Roughness'].default_value=.405
  if rgb==metal:b.inputs['Metallic'].default_value=.72
  mats[rgb]=a
 return mats[rgb]
metal=(.52,.59,.63)
cream=(.85,.81,.70);jade=(.013,.36,.31);orange=(1.,.34,.011);blue=(.029,.19,.28);rust=(.76,.115,.03)
pieces=[];T={}
for info,(key,path,rgb,m) in zip(assets,pose):
 assert key==info['part']
 path=A/path
 if key in ['head_L','head_R','body_L','body_R']:rgb=cream
 if key in ('head_L','head_R'):path=D/'chin/cad'/(key+'.stl')
 if key in ['left_shin','right_shin']:
    path=D/'width/open/d4_x0'/(key+'.stl');rgb=jade
 if key=='face':rgb=[.012,.091,.124]
 if key in ['lower_bill','left_foot','right_foot']:rgb=orange
 if key=='REF_SM30BL_case':rgb=[.032,.042,.049]
 tf=Matrix(m)
 if info['name'].startswith('left_ankle__')or key=='left_foot':tf=Matrix.Translation((0,-4.,0))@tf
 if info['name'].startswith('right_ankle__')or key=='right_foot':tf=Matrix.Translation((0,4.,0))@tf
 pieces.append((key,path,rgb,tf))
for turn,offset in [(-40,-2.02),(8,2.04)]:
 change=Matrix.Translation((0,offset,0))@Matrix.Rotation(math.radians(turn),4,'Z')@Matrix.Scale(.01,4)@Matrix.Translation((37,0,0))
 for k,path,rgb,t in pieces:
  if path not in meshes:
   bpy.ops.wm.stl_import(filepath=str(path));o=bpy.context.selected_objects[0]
   meshes[path]=o.data;o.data.materials.append(mat(rgb))
  else:
   o=bpy.data.objects.new(k,meshes[path]);s.collection.objects.link(o)
  o.name=k;o.matrix_world=change@t
bpy.ops.mesh.primitive_plane_add(size=500,location=(0,0,-.006));bpy.context.object.data.materials.append(mat([.745,.815,.835]))
bpy.ops.object.camera_add(location=(12,0,5.13));cam=bpy.context.object;s.camera=cam;cam.data.type='ORTHO';cam.data.ortho_scale=8.95
cam.rotation_euler=(Vector((0,0,2.17))-cam.location).to_track_quat('-Z','Y').to_euler()
for p,power,sz in [((4,-5,8),760,5),((2,6,5),390,4),((-4,0,8),660,4)]:
 bpy.ops.object.light_add(type='AREA',location=p);l=bpy.context.object;l.data.shape='DISK';l.data.energy=power;l.data.size=sz;l.rotation_euler=(Vector((0,0,2.2))-l.location).to_track_quat('-Z','Y').to_euler()
s.render.filepath=str(D/'simple.png');bpy.ops.render.render(write_still=True)
