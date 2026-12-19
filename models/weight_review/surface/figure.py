"""Build a new CAD comparison figure with true center sections, using Blender."""
from pathlib import Path
import subprocess, sys, tempfile, json
from compare import models, as_mesh, tm, solid, D, F
def prepare(path):
    variants,_,meta=models()
    parts=[F/'face_one.stl',path/'filled.stl',D/'face_low.stl']
    fill=as_mesh(variants['filled'])
    fill.apply_translation(-fill.bounds[0])
    fill.export(parts[1])
    sections=[]
    for f in parts:
        m=solid(tm.load_mesh(f)).translate(meta['bed_offset'])
        # XY in section plane are bed X and bed Z. The optical center is at X = -0.16.
        section=m.translate((.16,-380.70822,0)).rotate((90,0,0)).slice(0.)
        import manifold3d as md
        clip=section^md.CrossSection.square((54,8)).translate((-27,-7))
        pts=clip.to_polygons()
        assert len(pts)==1 and max(-y for x,y in pts[0])>=2.5
        sections.append([[float(x),float(-y)] for x,y in pts[0]])
    (path/'sections.json').write_text(json.dumps(dict(files=list(map(str,parts)),profiles=sections)))
    subprocess.run(['blender','-b','-t','6','-P',str(D/'layout.py'),'--',str(path)],check=True)
if __name__=='__main__':
    with tempfile.TemporaryDirectory() as root: prepare(Path(root))
