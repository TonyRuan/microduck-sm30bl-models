"""Render the annotated SM30BL joint from its fitted CAD meshes.

Run with Python + Pillow, with Blender available on PATH.
The JSON specifies display offsets and native-coordinate surface annotation anchors.
BLENDER_BIN / CJK_REGULAR / CJK_MEDIUM may override the executable or font paths.
"""
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve()
ROOT = HERE.parents[2]
MANIFEST = HERE.with_name("diagram.json")
VIEWS = ROOT / "compact_small/outputs/views"


def render_in_blender(folder, mode):
    import bpy
    from bpy_extras.object_utils import world_to_camera_view
    from mathutils import Vector

    spec = json.loads(MANIFEST.read_text())
    catalog_path = ROOT / spec["source"]
    catalog = json.loads(catalog_path.read_text())["parts"]
    bpy.ops.object.select_all(action="SELECT")
    bpy.ops.object.delete(use_global=False)
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.samples = 24
    scene.cycles.use_denoising = True
    scene.render.film_transparent = True
    scene.render.image_settings.color_mode = "RGBA"
    scene.render.resolution_x, scene.render.resolution_y = 620, 1080
    scene.render.resolution_percentage = 100
    scene.view_settings.view_transform = "AgX"
    scene.view_settings.look = "AgX - Medium High Contrast"
    scene.world.use_nodes = True
    bg = scene.world.node_tree.nodes["Background"]
    bg.inputs[0].default_value = (.96,.97,1,1)
    bg.inputs[1].default_value = .58
    scale = .006
    verts, anchors = [], {}
    for row in spec["parts"]:
        part = catalog[row["id"]]
        bpy.ops.wm.stl_import(filepath=str(catalog_path.parent / part["mesh"]))
        obj = bpy.context.selected_objects[0]
        obj.name = row["id"]
        obj.scale = (scale,)*3
        offset = Vector(row["offset"] if mode == "exploded" else (0,0,0))*scale
        obj.location = offset
        mat = bpy.data.materials.new(obj.name)
        mat.use_nodes = True
        bsdf = mat.node_tree.nodes.get("Principled BSDF")
        rgb = [v/12.92 if v < .04045 else ((v+.055)/1.055)**2.4 for v in part["color"]]
        bsdf.inputs["Base Color"].default_value = (*rgb,1)
        bsdf.inputs["Metallic"].default_value = .55 if part["material"] in ("metal","steel","aluminium") else .08
        bsdf.inputs["Roughness"].default_value = .38
        obj.data.materials.append(mat)
        verts.extend(v.co * scale + offset for v in obj.data.vertices)
        if "anchor" in row:
            anchors[row["id"]] = Vector(row["anchor"])*scale + offset
    bpy.ops.object.camera_add()
    cam = bpy.context.object
    scene.camera = cam
    cam.data.type = "ORTHO"
    direction = Vector(spec["camera_direction"] if mode == "exploded" else (1.6,1.55,1.0)).normalized()
    cam.rotation_euler = (-direction).to_track_quat("-Z","Y").to_euler()
    rotation = cam.rotation_euler.to_matrix()
    right, up = rotation @ Vector((1,0,0)), rotation @ Vector((0,1,0))
    ext = [(min(p.dot(a) for p in verts), max(p.dot(a) for p in verts)) for a in (right, up, direction)]
    centre = sum((sum(e)/2 * a for e,a in zip(ext,(right,up,direction))), Vector((0,0,0)))
    cam.location = centre + direction * 3
    ratio = scene.render.resolution_x / scene.render.resolution_y
    cam.data.ortho_scale = max((ext[0][1]-ext[0][0])/ratio,ext[1][1]-ext[1][0])*1.025
    for pos,energy,size in [((1.8,-2.1,2.5),170,1.5),((-1.5,-.6,1.1),92,1.1),((.8,1.4,1.6),145,1.2)]:
        light = bpy.data.lights.new("Area",type="AREA")
        light.energy, light.shape, light.size = energy, "DISK", size
        obj = bpy.data.objects.new("Studio light",light)
        bpy.context.collection.objects.link(obj)
        obj.location = centre + Vector(pos)
        obj.rotation_euler = (centre-obj.location).to_track_quat("-Z","Y").to_euler()
    bpy.context.view_layer.update()
    projected = {}
    for name, anchor in anchors.items():
        ndc = world_to_camera_view(scene,cam,anchor)
        projected[name] = [ndc.x,1-ndc.y]
    if mode == "exploded":
        (folder / "anchors.json").write_text(json.dumps(projected))
    scene.render.filepath = str(folder / (mode + ".png"))
    bpy.ops.render.render(write_still=True)


def compose(folder):
    from PIL import Image, ImageDraw, ImageFont

    spec = json.loads(MANIFEST.read_text())
    anchors = json.loads((folder / "anchors.json").read_text())
    output = Image.new("RGB",(1480,1060),"#F8F7F2")
    draw = ImageDraw.Draw(output)
    ink, gray, line = "#1D3537", "#4D6262", "#829393"
    regular = os.getenv("CJK_REGULAR", "/System/Library/Fonts/STHeiti Light.ttc")
    medium = os.getenv("CJK_MEDIUM", "/System/Library/Fonts/STHeiti Medium.ttc")
    def font(size,bold=False):
        return ImageFont.truetype(medium if bold else regular,size)
    def label(x,y,t,size,color=ink,bold=False):
        draw.text((x,y),t,font=font(size,bold),fill=color,anchor="lm")
    def place_cropped(im,rect):
        im = im.crop(im.getchannel("A").getbbox())
        x0,y0,x1,y1 = rect
        im.thumbnail((x1-x0,y1-y0),Image.Resampling.LANCZOS)
        xy = (x0+(x1-x0-im.width)//2,y0+(y1-y0-im.height)//2)
        output.paste(im,xy,im)
    label(60,63,"SM30BL 单边轴关节",48,bold=True)
    label(62,121,"用四个打印件把舵机和从动侧轴承装在同一条转轴上。",24,gray)
    draw.line((60,158,1420,158),fill="#B8C5C1",width=2)
    label(64,207,"装配状态",31,bold=True)
    label(64,251,"橙色件随舵盘转动，青色件固定在舵机上。",22,gray)
    draw.line((552,185,552,925),fill="#CDD5D1",width=2)
    label(591,207,"分解视图",31,bold=True)
    label(591,249,"沿轴向分开显示，叉架向侧方移开。",22,gray)
    place_cropped(Image.open(folder/"assembled.png").convert("RGBA"),(64,345,505,800))
    label(65,870,"舵盘带动驱动臂和叉架。",23,ink,bold=True)
    label(65,907,"下端的隔套贴合轴承内圈，给叉架第二个支点。",20,gray)
    im = Image.open(folder/"exploded.png").convert("RGBA")
    xy, wh = (570,274),(385,670)
    im = im.resize(wh,Image.Resampling.LANCZOS)
    output.paste(im,xy,im)
    ys = [295,380,463,549,634,714,795,883]
    for row, y in zip((r for r in spec["parts"] if "label" in r),ys):
        u,v = anchors[row["id"]]
        x0,y0 = int(xy[0]+u*wh[0]), int(xy[1]+v*wh[1])
        end, turn = 1019, 970
        draw.line([(x0,y0),(x0+15,y0),(turn,y),(end,y)],fill=line,width=2)
        draw.ellipse((x0-4,y0-4,x0+4,y0+4),fill="#F8F7F2",outline=ink,width=2)
        is_print = row["type"] == "打印"
        tag_x = 1033
        draw.rounded_rectangle((tag_x,y-15,tag_x+57,y+15),radius=6,fill="#DCEAE4" if is_print else "#E6E8E5")
        label(tag_x+9,y+1,row["type"],19,"#285F53" if is_print else "#46575B",bold=True)
        label(1107,y,row["label"],25,bold=True)
        label(1107,y+31,row["detail"],18,gray)
    draw.line((60,959,1420,959),fill="#B8C5C1",width=2)
    label(62,1006,"图中省略螺钉、螺母与垫片。隔套的内孔供 M3 螺栓穿过，其光滑外圆与轴承配合。",22,gray)
    output.save(VIEWS/"单边轴支承.png",optimize=True)


def main():
    if "--render-exploded" in sys.argv:
        render_in_blender(Path(sys.argv[-1]),sys.argv[-2])
        return
    with tempfile.TemporaryDirectory(prefix="microduck-joint-") as td:
        folder = Path(td)
        blender = os.getenv("BLENDER_BIN") or shutil.which("blender")
        if not blender:
            raise RuntimeError("Set BLENDER_BIN to the Blender executable.")
        for mode in ("assembled","exploded"):
            subprocess.run([blender,"-b","-P",str(HERE),"--","--render-exploded",mode,td],check=True)
        compose(folder)

if __name__ == "__main__":
    main()
