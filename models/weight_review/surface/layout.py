"""Layout in mm, scaled uniformly into Blender."""
import bpy,sys,json,math
from mathutils import Matrix,Vector
from pathlib import Path
D=Path(__file__).resolve().parent
data=json.loads((Path(sys.argv[-1])/'sections.json').read_text())
bpy.ops.wm.read_factory_settings(use_empty=True)
s=bpy.context.scene
s.render.engine='CYCLES'
s.cycles.samples=12
s.cycles.use_denoising=True
s.render.resolution_x=1920
s.render.resolution_y=650
s.render.resolution_percentage=100
s.view_settings.view_transform='AgX'
s.view_settings.look='AgX - Medium High Contrast'
s.world=bpy.data.worlds.new('Warm')
s.world.use_nodes=True
s.world.node_tree.nodes['Background'].inputs[0].default_value=(.94,.97,1,1)
s.world.node_tree.nodes['Background'].inputs[1].default_value=.68
def mat(name,color,flat=False):
    m=bpy.data.materials.new(name);m.use_nodes=True
    b=m.node_tree.nodes['Principled BSDF'];b.inputs['Base Color'].default_value=(*color,1)
    b.inputs['Roughness'].default_value=.48
    if flat:
        b.inputs['Emission Color'].default_value=(*color,1)
        b.inputs['Emission Strength'].default_value=.45
    return m
teal=mat('Face',(.036,.174,.208))
black=mat('Print',(.006,.019,.023),True)
tan=mat('More',(.407,.087,.009),True)
green=mat('Less',(.004,.158,.110),True)
white=mat('Ivory',(.87,.865,.81))
fonts=[bpy.data.fonts.load('/System/Library/Fonts/'+font) for font in ['STHeiti Medium.ttc','Supplemental/Arial Bold.ttf']]
def text(label,x,y,high,m,num=0):
    bpy.ops.object.text_add(location=(x/100,y/100,.001))
    o=bpy.context.object
    t=o.data
    t.body=label;t.align_x='CENTER';t.align_y='CENTER';t.font=fonts[num]
    bpy.context.view_layer.update()
    o.scale=[high/100/o.dimensions.y]*3
    t.materials.append(m)
    o.visible_shadow=False
for i,(title,tag,color) in enumerate([('原一体面板','original',black),('填平凹槽','filled',tan),('削低眼圈','low',green)]):
    x=(i-1)*156
    bpy.ops.wm.stl_import(filepath=data['files'][i])
    o=bpy.context.selected_objects[0];o.data.materials.append(teal)
    o.matrix_world=Matrix.Translation((x/100,.13,.0001))@Matrix.Rotation(math.radians(15),4,'X')@Matrix.Scale(.01,4)@Matrix.Translation((-70,-34.36,0))
    o.location.z=.006
    text(title,x,63,8.7,black)
    pts=data['profiles'][i]
    t=bpy.data.curves.new('Profile','CURVE');t.dimensions='2D';t.fill_mode='BOTH'
    sp=t.splines.new('POLY');sp.points.add(len(pts)-1)
    for v,(u,z) in zip(sp.points,pts):
        v.co=((x+2.25*u)/100,(-41+2.25*z)/100,.002,1)
    sp.use_cyclic_u=True
    prof=bpy.data.objects.new('Cross section',t);s.collection.objects.link(prof)
    t.materials.append(color)
    prof.visible_shadow=False
    mass=json.loads((D/'results.json').read_text())[tag]['mass_g']
    text(f'{mass:.2f} g',x,-58,11,color,1)
bpy.ops.mesh.primitive_plane_add(size=300);bpy.context.object.data.materials.append(white)
bpy.ops.object.camera_add(location=(0,0,6))
cam=bpy.context.object
s.camera=cam;cam.data.type='ORTHO';cam.data.ortho_scale=4.79
for pos,w,a in [((-1,4.,3.5),250,2.8),((2,-.5,4.),65,3.6)]:
    bpy.ops.object.light_add(type='AREA',location=pos)
    lamp=bpy.context.object;lamp.data.shape='DISK';lamp.data.size=a;lamp.data.energy=w
    lamp.rotation_euler=(-lamp.location).to_track_quat('-Z','Y').to_euler()
bpy.ops.object.light_add(type='SUN',location=(1,4,5))
lamp=bpy.context.object;lamp.data.energy=1.55;lamp.data.angle=.15
lamp.rotation_euler=Vector((.5,-2.,-1.)).to_track_quat('-Z','Y').to_euler()
s.render.filepath=str(D/'comparison.png')
bpy.ops.render.render(write_still=True)
