"""Export printed frame fittings to STEP solids and separately oriented print meshes."""
from pathlib import Path
import argparse
import hashlib
import io
import sys
import numpy as np
import cadquery as cq
from OCP.RWStl import RWStl
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeShapeOnMesh
import trimesh
from layout import ROOT,OUT,read,dump
sys.path.insert(0,str(ROOT/'compact_small/tools'))
from step_assembly import write_assembly,write_single

FORMAT = 'AP214-exact-facets-1'
def convert(path):
    tri=RWStl.ReadFile_s(str(path))
    faces=cq.Shape.cast(BRepBuilderAPI_MakeShapeOnMesh(tri).Shape()).Faces()
    shell=cq.Shell.makeShell(faces)
    assert shell.Closed(),path
    raw=cq.Solid.makeSolid(shell)
    if not raw.isValid() or raw.Volume()<=0:
        raise ValueError(('invalid triangular solid',path))
    # Unifying coplanar faces can make microscopic slivers invalid on
    # multi-pose clearance contours. Preserve the raw valid boundary then.
    try:
        clean=raw.clean()
        if clean.isValid() and abs(clean.Volume()-raw.Volume())<.00001*raw.Volume():
            return clean
    except (ValueError,RuntimeError):
        pass
    return raw
def orient(m,opposite=False):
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
    if opposite:
        # On this fitted right housing the broadest bed face triggers a Cura
        # inner-wall winding error. The opposite parallel face has 468 mm²
        # planar bed contact and the same 36.23 mm build height.
        out=trimesh.load_mesh(io.BytesIO(out.export(file_type='stl')),file_type='stl')
        flip=trimesh.transformations.euler_matrix(np.pi,0,0)
        out.apply_transform(flip)
        shift=-out.bounds[0]
        out.apply_translation(shift)
        flip[:3,3]+=shift
        t=flip@t
    return out,t
def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--parts',nargs='+')
    args=parser.parse_args()
    layout=read(OUT/'placement.json');parts=layout['links']
    for sub in ('print','STEP'):(OUT/sub).mkdir(exist_ok=True)
    metadata=OUT/'print/orientation.json'
    records=read(metadata) if metadata.exists() else {}
    for name in args.parts or list(parts):
        data=parts[name];path=OUT/data['mesh'];step=OUT/'STEP'/(name+'.step');printed=OUT/'print'/(name+'.stl')
        sourcehash=hashlib.sha256(path.read_bytes()).hexdigest()
        bed='opposite' if name=='right_yaw_roll' else 'largest'
        if records.get(name,{}).get('bed_side','largest')==bed and records.get(name,{}).get('source_sha256')==sourcehash and records[name].get('writer')==FORMAT and step.exists() and printed.exists():
            continue
        m=trimesh.load_mesh(path)
        write_single(path,step)
        solid=cq.importers.importStep(str(step)).val()
        if not solid.isValid() or len(solid.Solids())!=1:
            # Some OCC readers need an explicit triangulated BRep for tiny edges.
            cq.exporters.export(convert(path),str(step))
            solid=cq.importers.importStep(str(step)).val()
        assert solid.isValid() and len(solid.Solids())==1,name
        assert abs(solid.Volume()-m.volume)<.0001*m.volume,name
        pr,t=orient(m,opposite=bed=='opposite');pr.export(printed)
        records[name]=dict(local_to_print=t.round(8).tolist(),dimensions_mm=pr.extents.round(2).tolist(),
                print_qty=1,writer=FORMAT,bed_side=bed,source_sha256=sourcehash,volume_cm3=round(m.volume/1000,4),step_valid=True)
        dump(metadata,records);print('exported',name,flush=True)
    if args.parts:return
    items=[]
    for name,data in parts.items():
        data['volume_cm3']=records[name]['volume_cm3']
        items.append(dict(name=name,part=name,category='frame',color=[.59,.70,.69],
                          mesh=str((OUT/data['mesh']).relative_to(ROOT)),matrix=np.eye(4)))
    dump(OUT/'placement.json',layout)
    write_assembly(items,OUT/'frame_links.step',name='custom_frame_links')
    shape=cq.importers.importStep(str(OUT/'frame_links.step')).val()
    bodies=shape.Solids()
    assert len(bodies)==len(parts) and all(s.isValid() for s in bodies)
    total=sum(x['volume_cm3'] for x in records.values())
    assert abs(shape.Volume()/1000-total)<.003
    dump(OUT/'step-check.json',dict(solids=len(bodies),all_valid=True,total_volume_cm3=round(shape.Volume()/1000,4)))
if __name__=='__main__':main()
