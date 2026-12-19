"""Render actual CAD, showing the unmounted face at left and fitted head at right."""
from mathutils import Matrix,Vector
import bpy,json,math
from pathlib import Path
D=Path(__file__).resolve().parent
fit=D.parents[1]/'fit_42'
bpy.ops.wm.read_factory_settings(use_empty=True)
s=bpy.context.scene
s.render.engine='CYCLES';s.cycles.samples=14;s.cycles.use_denoising=True
s.render.resolution_x=1584;s.render.resolution_y=820;s.render.resolution_percentage=100
s.world=bpy.data.worlds.new('Neutral');s.world.use_nodes=True;s.world.node_tree.nodes['Background'].inputs[0].default_value=(.91,.94,.97,1);s.world.node_tree.nodes['Background'].inputs[1].default_value=.58
s.view_settings.view_transform='AgX'
s.view_settings.look='AgX - Medium High Contrast'
def mat(name,color):
    m=bpy.data.materials.new(name);m.use_nodes=True
    b=m.node_tree.nodes['Principled BSDF'];b.inputs['Base Color'].default_value=(*color,1)
    b.inputs['Roughness'].default_value=.44
    return m
shell=mat('Sand',(.825,.78,.67));ink=mat('Petrol',(.033,.135,.166));bill=mat('Yellow',(.99,.39,.032));screw=mat('Screw',(.08,.10,.11));floor=mat('Backdrop',(.85,.90,.89))
def stl(fn,m,xf):
    bpy.ops.wm.stl_import(filepath=str(fn))
    o=bpy.context.selected_objects[0];o.data.materials.append(m)
    o.matrix_world=xf
    return o
x0,y0,_=json.loads((D/'check.json').read_text())['bed_offset']
to_cad=Matrix(((0,0,1,130),(1,0,0,x0),(0,1,0,y0),(0,0,0,1)))
scale=Matrix.Scale(.01,4)
tr=Matrix.Translation;rot=lambda angle,ax:Matrix.Rotation(math.radians(angle),4,ax)
# X towards viewer, Y to right, Z upward
main=tr((0,.91,0)) @ rot(-18,'Z') @ scale @ tr((-66,0,-371.5))
for name in ('head_L','head_R','lower_bill'):
    stl(fit/'revisions'/(name+'.stl'),bill if name=='lower_bill' else shell,main)
stl(D/'face_one.stl',ink,main@to_cad)
for a in json.loads((D/'check.json').read_text())['bolts']:
    x,y,z=a['center_mm']
    bpy.ops.mesh.primitive_cylinder_add(vertices=48,radius=2.82,depth=1.65)
    v=bpy.context.object;v.data.materials.append(screw)
    v.matrix_world=main @ tr((x+4.19,y,z)) @ rot(90,'Y')
loose=tr((0,-.975,.035)) @ rot(10,'Z') @ rot(-22,'Y') @ rot(-10,'X') @ scale @ tr((-131,0,-382))
stl(D/'face_one.stl',ink,loose@to_cad)
bpy.ops.mesh.primitive_plane_add(size=400,location=(0,0,-.73));bpy.context.object.data.materials.append(floor)
bpy.ops.object.camera_add(location=(6.,.02,1.52))
cam=bpy.context.object;s.camera=cam;cam.data.type='ORTHO';cam.data.ortho_scale=3.93
cam.rotation_euler=(Vector((0,.02,.06))-cam.location).to_track_quat('-Z','Y').to_euler()
for pos,energy,sz in [((1.55,-3.7,3.6),330,2.7),((1.3,3.2,2.2),100,2.),((-2,1,3),230,2.4)]:
    bpy.ops.object.light_add(type='AREA',location=pos)
    a=bpy.context.object;a.data.shape='DISK';a.data.energy=energy;a.data.size=sz
    a.rotation_euler=(-Vector(pos)).to_track_quat('-Z','Y').to_euler()
s.render.filepath=str(D/'face.png')
bpy.ops.render.render(write_still=True)
