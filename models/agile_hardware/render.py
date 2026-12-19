import bpy,math,json
from pathlib import Path
from mathutils import Vector,Matrix
D=Path(__file__).resolve().parent
bpy.ops.wm.read_factory_settings(use_empty=True)
s=bpy.context.scene;s.render.engine='CYCLES';s.cycles.samples=12;s.cycles.use_denoising=True
s.render.resolution_x=1640;s.render.resolution_y=1080;s.render.resolution_percentage=100
s.world=bpy.data.worlds.new('Warm');s.world.use_nodes=True;s.world.node_tree.nodes['Background'].inputs[0].default_value=(.84,.92,.97,1);s.world.node_tree.nodes['Background'].inputs[1].default_value=.65
s.view_settings.view_transform='AgX';s.view_settings.look='AgX - Medium High Contrast'
mats={};meshes={}
def mat(rgb):
 rgb=tuple(rgb)
 if rgb not in mats:
  a=bpy.data.materials.new(str(rgb));a.use_nodes=True
  b=a.node_tree.nodes.get('Principled BSDF');b.inputs['Base Color'].default_value=(*rgb,1);b.inputs['Roughness'].default_value=.43
  mats[rgb]=a
 return mats[rgb]
for v,offset in [('full',-1.95),('pod',1.95)]:
 rot=Matrix.Rotation(math.radians(31),4,'Z')
 for k,path,rgb,T in json.loads((D/'model'/(v+'_pose.json')).read_text()):
  if k in ['head_L','head_R','body_L','body_R','pod_hood']:rgb=[.85,.81,.70]
  if k in ['face','pod_face']:rgb=[.018,.125,.157]
  if k in ['lower_bill','left_foot','right_foot','pod_bill']:rgb=[.99,.37,.022]
  if k=='REF_SM30BL_case':rgb=[.032,.042,.049]
  if path not in meshes:
   bpy.ops.wm.stl_import(filepath=str(D/path));o=bpy.context.selected_objects[0];meshes[path]=o.data;o.data.materials.append(mat(rgb))
  else:
   o=bpy.data.objects.new(k,meshes[path]);s.collection.objects.link(o)
  o.matrix_world=Matrix.Translation((0,offset,0))@rot@Matrix.Scale(.01,4)@Matrix.Translation((37,0,0))@Matrix(T)
bpy.ops.mesh.primitive_plane_add(size=500,location=(0,0,-.006));bpy.context.object.data.materials.append(mat([.75,.815,.82]))
bpy.ops.object.camera_add(location=(12,0,6.35));cam=bpy.context.object;s.camera=cam;cam.data.type='ORTHO';cam.data.ortho_scale=8.68
cam.rotation_euler=(Vector((0,0,2.22))-cam.location).to_track_quat('-Z','Y').to_euler()
for p,power,sz in [((4,-4,8),800,5),((2,6,6),450,4),((-3,0,7),600,4)]:
 bpy.ops.object.light_add(type='AREA',location=p);l=bpy.context.object;l.data.shape='DISK';l.data.energy=power;l.data.size=sz;l.rotation_euler=(Vector((0,0,2.2))-l.location).to_track_quat('-Z','Y').to_euler()
s.render.filepath=str(D/'variants.png');bpy.ops.render.render(write_still=True)
