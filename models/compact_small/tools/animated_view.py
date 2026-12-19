"""Render the tested animation in Blender and assemble a portable GIF."""
import json
import sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'compact_small/outputs'

def render(folder):
    import bpy
    from mathutils import Vector
    scene=bpy.context.scene
    bpy.ops.object.select_all(action='SELECT');bpy.ops.object.delete(use_global=False)
    bpy.ops.import_scene.gltf(filepath=str(OUT/'assembly/双足动作预览.glb'))
    tips=json.loads((OUT/'validation/preview.json').read_text());frames=tips['samples']
    scene.render.engine='BLENDER_WORKBENCH'
    display=scene.display.shading
    display.light='STUDIO';display.color_type='VERTEX';display.show_shadows=True;display.show_cavity=True
    display.cavity_type='WORLD';display.background_type='WORLD'
    scene.world.color=(.88,.90,.86)
    bpy.ops.object.camera_add(location=(.64,-.98,.43));cam=bpy.context.object
    center=Vector((.015,0,.20));cam.rotation_euler=(center-cam.location).to_track_quat('-Z','Y').to_euler()
    cam.data.type='ORTHO';cam.data.ortho_scale=.52;cam.data.clip_start=.001;scene.camera=cam
    scene.render.resolution_x=444;scene.render.resolution_y=460;scene.render.resolution_percentage=100
    scene.render.image_settings.file_format='PNG'
    scene.view_settings.view_transform='Standard'
    folder.mkdir(exist_ok=True,parents=True)
    fps=scene.render.fps/scene.render.fps_base
    seq=list(range(0,frames,3))
    if seq[-1]!=frames-1:seq.append(frames-1)
    from math import floor
    for index,k in enumerate(seq):
        frame=k*fps/14
        scene.frame_set(floor(frame),subframe=frame-floor(frame))
        scene.render.filepath=str(folder/f'{index:04d}.png')
        bpy.ops.render.render(write_still=True)

def gif(folder):
    from PIL import Image,ImageDraw,ImageFont
    rows=json.loads((OUT/'validation/actions.json').read_text())['actions']
    timeline=[k for k,v in rows.items() if v['nominal_ok'] for r in v['records']]
    f=ImageFont.truetype('/System/Library/Fonts/STHeiti Medium.ttc',20)
    seq=[]
    for ix,path in enumerate(sorted(folder.glob('*.png'))):
        im=Image.open(path).convert('RGB')
        canvas=Image.new('RGB',(im.width,im.height+45),'#eff2ed');canvas.paste(im)
        ImageDraw.Draw(canvas).text((20,im.height+10),'双足动作试算  /  '+timeline[min(ix*3,len(timeline)-1)],font=f,fill='#21423c')
        seq.append(canvas.convert('P',palette=Image.Palette.ADAPTIVE,colors=128))
    assert len(seq)>=45
    seq[0].save(OUT/'views/双足动作.gif',save_all=True,append_images=seq[1:],duration=215,loop=0,optimize=False,disposal=2)

if __name__=='__main__':
    mode,folder=sys.argv[-2:]
    (render if mode=='render' else gif)(Path(folder))
