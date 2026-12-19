"""Render the built meshes with identical orthographic cameras. Run in Blender."""
import json
import sys
from pathlib import Path

import bpy
from mathutils import Matrix, Vector

ROOT = Path(__file__).resolve().parents[2]
VIEW = ROOT/'compact_small/outputs/views'
model, config = sys.argv[-2:]
info = json.loads(Path(config).read_text())
bmin,bmax = (Vector(p) for p in info['bounds_mm'])
height = bmax.z - bmin.z
center = (bmin + bmax) * .5
bpy.ops.object.select_all(action='SELECT')
bpy.ops.object.delete(use_global=False)
scene=bpy.context.scene
scene.render.engine='CYCLES'
scene.cycles.samples=16
scene.cycles.use_denoising=True
scene.render.film_transparent=True
scene.render.image_settings.file_format='PNG'
scene.view_settings.view_transform='AgX'
scene.view_settings.look='AgX - Medium High Contrast'
scene.world.use_nodes=True
shader=scene.world.node_tree.nodes['Background']
shader.inputs[0].default_value=(.92,.94,1,1)
shader.inputs[1].default_value=.54
mesh_cache={}
for part in info['items']:
    key=(part['mesh'],tuple(part['color']))
    if key not in mesh_cache:
        bpy.ops.wm.stl_import(filepath=str(ROOT/part['mesh']))
        obj=bpy.context.selected_objects[0]
        mat=bpy.data.materials.new(part['name']);mat.use_nodes=True
        bs=mat.node_tree.nodes.get('Principled BSDF')
        def linear(v): return v/12.92 if v<=.04045 else ((v+.055)/1.055)**2.4
        bs.inputs['Base Color'].default_value=(*map(linear,part['color']),1)
        bs.inputs['Metallic'].default_value=.43 if any(s in part['name'].lower() for s in ['shaft','pin','bearing','metal','cheek','alum']) else .10
        bs.inputs['Roughness'].default_value=.4
        obj.data.materials.append(mat)
        mesh_cache[key]=obj.data
    else:
        obj=bpy.data.objects.new(part['name'],mesh_cache[key]);bpy.context.collection.objects.link(obj)
    obj.name=part['name']
    obj.matrix_world=Matrix.Scale(1/height,4)@Matrix.Translation(-center)@Matrix(part['matrix'])
def aim(obj,at=(0,0,0)):
    obj.rotation_euler=(Vector(at)-obj.location).to_track_quat('-Z','Y').to_euler()
for site,energy,size in [((1.6,-1.6,2.1),135,1.5),((-.8,.7,1.6),100,1.2),((.9,1,.4),35,1)]:
    lamp=bpy.data.lights.new('Softbox',type='AREA');lamp.energy=energy;lamp.size=size
    o=bpy.data.objects.new('Softbox',lamp);bpy.context.collection.objects.link(o);o.location=site;aim(o)
bpy.ops.object.camera_add()
cam=bpy.context.object;cam.data.type='ORTHO';scene.camera=cam
cam.data.ortho_scale=1.13;cam.data.clip_start=.005
scene.render.resolution_percentage=100
scene.render.resolution_x=760;scene.render.resolution_y=960
for name,site in [('three_quarter',(1.25,-1.9,.54)),('side',(0,-2,0))]:
    cam.location=site;aim(cam)
    scene.render.filepath=str(VIEW/(model+'_'+name+'.png'))
    bpy.ops.render.render(write_still=True)
