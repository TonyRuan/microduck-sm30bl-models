"""Blender render of the nominal envelope and installed rack. No print instructions are embedded."""
import bpy,math
from pathlib import Path
from mathutils import Vector,Matrix
D=Path(__file__).resolve().parent
bpy.ops.wm.read_factory_settings(use_empty=True)
s=bpy.context.scene;s.render.engine='CYCLES';s.cycles.samples=18;s.cycles.use_denoising=True
s.render.resolution_x=1540;s.render.resolution_y=654;s.render.resolution_percentage=100
s.world=bpy.data.worlds.new('Studio');s.world.use_nodes=True
bg=s.world.node_tree.nodes['Background'];bg.inputs[0].default_value=(.88,.93,.98,1);bg.inputs[1].default_value=.56
s.view_settings.view_transform='AgX';s.view_settings.look='AgX - Medium High Contrast'
materials={}
cols={'rear_tray':(.015,.245,.275),'battery':(.94,.28,.025),'controller':(.033,.075,.14),'bands':(.95,.70,.18),'pads':(.17,.30,.38),'exit':(.66,.31,.03),'_body_L':(.87,.875,.72),'_body_R':(.87,.875,.72),'_tray_bolts':(.4,.46,.49)}
def paint(name):
 c=cols[name];o=bpy.data.materials.new(name);o.use_nodes=True
 b=o.node_tree.nodes.get('Principled BSDF');b.inputs['Base Color'].default_value=(*c,1);b.inputs['Roughness'].default_value=.38
 if 'bolts' in name:b.inputs['Metallic'].default_value=.8
 return o
def stl(name,offset,rotation,local):
 bpy.ops.wm.stl_import(filepath=str(D/(name+'.stl')));o=bpy.context.selected_objects[0];o.data.materials.append(paint(name))
 o.matrix_world=Matrix.Translation(offset)@Matrix.Rotation(math.radians(rotation),4,'Z')@Matrix.Scale(.014,4)@Matrix.Translation(local)
 if name in ('battery','controller'):
  a=o.modifiers.new('schematic rounded edge','BEVEL');a.width=1.25;a.segments=4
for n,x in [('rear_tray',0),('battery',-103),('controller',-162)]:stl(n,(-1.23,0,.01),-29,(134+x,0,-126.25))
for n in ('_body_L','_body_R','_tray_bolts','rear_tray','battery','controller','bands','pads'):
 stl(n,(1.68,0,.018),-54,(38,0,-126.25))
bpy.ops.mesh.primitive_plane_add(size=90,location=(0,0,-.005));floor=bpy.context.object;cols['floor']=(.74,.80,.82);floor.data.materials.append(paint('floor'))
bpy.ops.object.camera_add(location=(0,-10,4.75));cam=bpy.context.object;s.camera=cam;cam.data.type='ORTHO';cam.data.ortho_scale=6.60
cam.rotation_euler=(Vector((0,0,.78))-cam.location).to_track_quat('-Z','Y').to_euler()
for p,power,sz in [((-2,-4,6),380,4),((3,2,4),305,4),((3,-3,5),180,3)]:
 bpy.ops.object.light_add(type='AREA',location=p);l=bpy.context.object;l.data.shape='DISK';l.data.size=sz;l.data.energy=power;l.rotation_euler=(Vector((0,0,.8))-l.location).to_track_quat('-Z','Y').to_euler()
# first view previously emitted
# An underside and oblique rear view of the same assembly. The outlet block is a clearance marker.
for obj in list(bpy.data.objects):
 if obj.type=='MESH' and obj!=floor:bpy.data.objects.remove(obj,do_unlink=True)
s.render.resolution_x=1350;s.render.resolution_y=690
cam.data.ortho_scale=5.65
def pose(n,x,rotZ,rotX):
 bpy.ops.wm.stl_import(filepath=str(D/(n+'.stl')))
 o=bpy.context.selected_objects[0];o.data.materials.append(paint(n))
 o.matrix_world=Matrix.Translation((x,0,.86))@Matrix.Rotation(math.radians(rotX),4,'X')@Matrix.Rotation(math.radians(rotZ),4,'Z')@Matrix.Scale(.014,4)@Matrix.Translation((72,0,-170))
for n in ('rear_tray','battery','controller','bands','pads'):
 pose(n,-1.2,55,0)
for n in ('rear_tray','battery','controller','bands','pads','exit'):
 pose(n,1.23,90,-70)
s.render.filepath=str(D/'harness.png');bpy.ops.render.render(write_still=True)
