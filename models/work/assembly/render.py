"""Run via Blender in background. Render the actual exported engineering meshes."""
import json, math, sys
from pathlib import Path
import bpy
from mathutils import Vector, Matrix

ROOT=Path(__file__).resolve().parents[2]
VIEW=ROOT/'outputs/views'
VIEW.mkdir(exist_ok=True)
MODE=sys.argv[-1]
scene=bpy.context.scene
bpy.ops.object.select_all(action='SELECT')
bpy.ops.object.delete(use_global=False)
scene.render.engine='CYCLES'
scene.cycles.samples=20
scene.cycles.use_denoising=True
scene.view_settings.view_transform='AgX'
scene.view_settings.look='AgX - Medium High Contrast'
scene.render.image_settings.file_format='PNG'
scene.render.film_transparent=True
scene.world.color=(.5,.5,.5)
scene.world.use_nodes=True
scene.world.node_tree.nodes['Background'].inputs[0].default_value=(.88,.92,1,1)
scene.world.node_tree.nodes['Background'].inputs[1].default_value=.53
cache={}
materials={}
def material(key,rgb):
    if key not in materials:
        mat=bpy.data.materials.new(key);mat.use_nodes=True
        bs=mat.node_tree.nodes.get('Principled BSDF')
        bs.inputs['Base Color'].default_value=tuple(v/12.92 if v<=.04045 else ((v+.055)/1.055)**2.4 for v in rgb)+(1,)
        metal=any(x in key for x in ['J04','REF_'])
        bs.inputs['Metallic'].default_value=.68 if metal else .10
        bs.inputs['Roughness'].default_value=.32 if metal else .44
        materials[key]=mat
    return materials[key]
def part(path,name,color,T):
    k=str(path)
    if k not in cache:
        bpy.ops.wm.stl_import(filepath=k)
        obj=bpy.context.selected_objects[0];cache[k]=obj.data
        obj.data.materials.append(material(path.stem,color))
    else:
        obj=bpy.data.objects.new(name,cache[k]);bpy.context.collection.objects.link(obj)
    obj.name=name;obj.matrix_world=T
    return obj
def aim(obj,p):
    obj.rotation_euler=(Vector(p)-obj.location).to_track_quat('-Z','Y').to_euler()
def light(place,energy,size):
    data=bpy.data.lights.new('Studio',type='AREA')
    data.energy=energy;data.shape='DISK';data.size=size
    obj=bpy.data.objects.new('Studio',data);bpy.context.collection.objects.link(obj)
    obj.location=place;aim(obj,(0,0,.25))
def camera(loc,center,scale,rx,ry):
    bpy.ops.object.camera_add(location=loc)
    obj=bpy.context.object;aim(obj,center);obj.data.type='ORTHO';obj.data.ortho_scale=scale
    obj.data.clip_start=.001;obj.data.clip_end=50;scene.camera=obj
    scene.render.resolution_x=rx;scene.render.resolution_y=ry;scene.render.resolution_percentage=100
    return obj
if MODE=='robot':
    for p in json.loads((ROOT/'outputs/assembly/parts.json').read_text()):
        xf=Matrix.Scale(.001,4)@Matrix(p['matrix'])
        part(ROOT/p['mesh'],p['name'],p['color'],xf)
    light((1.1,-1.2,1.7),65,1.3);light((-.9,.5,1.25),75,1.0);light((.8,.7,.35),22,.8)
    camera((1.15,-1.58,.86),(.015,0,.354),.784,650,920)
    scene.render.filepath=str(VIEW/'assembled.png')
    bpy.ops.render.render(write_still=True)
    camera((.16,-1.8,.68),(.015,0,.357),.784,650,920)
    scene.render.filepath=str(VIEW/'profile.png');bpy.ops.render.render(write_still=True)
elif MODE=='joint':
    xyz={'J01_fixed_cradle':(0,0,0),'J02_moving_spine':(0,0,-41),
         'J03_drive_arm':(0,0,73),'J04_steel_pin':(0,0,-27), 'J06_bearing_retainer':(0,0,-16),
         'J05_fixed_port':(0,-22,0),'REF_625_2RS':(0,0,-8),
         'REF_SM30BL':(0,0,31),'REF_factory_horn':(0,0,55)}
    spec=json.loads((ROOT/'outputs/joint/joint_parts.json').read_text())['parts']
    for name,p in spec.items():
        M=Matrix.Scale(.001,4)@Matrix.Translation(Vector(xyz[name]))
        part(ROOT/'outputs/joint'/(name+'.stl'),name,p['color'],M)
    light((.4,-.4,.5),9,.35);light((-.4,.25,.35),8,.28);light((.3,.3,.05),4,.25)
    cam=camera((.25,.24,.15),(0,-.005,.036),.218,750,940)
    scene.render.filepath=str(VIEW/'joint_exploded.png');bpy.ops.render.render(write_still=True)
    # Project a visible point on each part for dimensionless external labeling.
    from bpy_extras.object_utils import world_to_camera_view
    anchors={'J03':(-5,24,50),'J02':(-8,26,-7),'J01':(14,8,26),'J05':(12,-41,30),
             'J06':(-8,0,-6.6),'J04':(8,0,-10),'625':(5,0,-4),'SM30BL':(12,1,30),'HORN':(7,-4,46)}
    names={'J03':'J03_drive_arm','J02':'J02_moving_spine','J01':'J01_fixed_cradle',
           'J05':'J05_fixed_port','J06':'J06_bearing_retainer','J04':'J04_steel_pin','625':'REF_625_2RS',
           'SM30BL':'REF_SM30BL','HORN':'REF_factory_horn'}
    xy={}
    for key,pt in anchors.items():
        p=.001*(Vector(xyz[names[key]])+Vector(pt))
        v=world_to_camera_view(scene,cam,p)
        xy[key]=[int(v.x*750),int((1-v.y)*940)]
    (VIEW/'exploded_labels.json').write_text(json.dumps(xy,indent=2)+'\n')
