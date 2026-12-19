"""Export printed frame fittings to STEP solids and separately oriented print meshes."""
from pathlib import Path
import json
import numpy as np
import cadquery as cq
from OCP.RWStl import RWStl
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeShapeOnMesh
import trimesh
from layout import OUT,read,dump
def convert(path):
    tri=RWStl.ReadFile_s(str(path))
    faces=cq.Shape.cast(BRepBuilderAPI_MakeShapeOnMesh(tri).Shape()).Faces()
    shell=cq.Shell.makeShell(faces)
    assert shell.Closed(),path
    s=cq.Solid.makeSolid(shell).clean()
    assert s.isValid() and s.Volume()>0,path
    return s
def orient(m):
    # Rest the part on a real outer planar facet of its convex envelope.
    hull=m.convex_hull
    normals=np.vstack((hull.facets_normal,hull.face_normals))
    normals=np.unique(np.round(normals,4),axis=0)
    areas=[]
    for n in normals:
        n=n/np.linalg.norm(n)
        z=m.vertices@n
        contact=np.min(z[m.faces],axis=1)>=z.max()-.05
        area=m.area_faces[contact].sum()
        h=z.ptp() if hasattr(z,'ptp') and not np.lib.NumpyVersion(np.__version__)>='2.0.0' else np.ptp(z)
        # Favor broad bed contact; break ties with shorter layer stack.
        areas.append(area/(1+h/100))
    n=normals[np.argmax(areas)]
    t=trimesh.geometry.align_vectors(n,[0,0,-1])
    out=m.copy();out.apply_transform(t);d=-out.bounds[0]
    out.apply_translation(d);t[:3,3]+=d
    return out,t
def main():
    p=read(OUT/'placement.json')
    asm=cq.Assembly(name='custom_frame_links')
    for sub in ('print','STEP'):(OUT/sub).mkdir(exist_ok=True)
    manifest={}
    for name,part in p['links'].items():
        path=OUT/part['mesh'];m=trimesh.load_mesh(path)
        s=convert(path)
        v=abs(s.Volume()-m.volume)/m.volume
        assert v<.0001,(name,v)
        cq.exporters.export(s,str(OUT/'STEP'/(name+'.step')))
        asm.add(s,name=name,color=cq.Color(.59,.70,.69))
        pr,t=orient(m);pr.export(OUT/'print'/(name+'.stl'))
        manifest[name]=dict(local_to_print=t.round(8).tolist(),dimensions_mm=pr.extents.round(2).tolist(),
                            print_qty=1,volume_cm3=round(m.volume/1000,4),step_valid=True)
    asm.export(str(OUT/'frame_links.step'));dump(OUT/'print/orientation.json',manifest)
if __name__=='__main__':main()
