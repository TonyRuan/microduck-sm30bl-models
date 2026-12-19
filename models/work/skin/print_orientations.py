"""Write separately placeable STL files, retaining the neutral geometry for assembly."""
import json
from pathlib import Path
import numpy as np
import trimesh
from geometry import ROOT

SKIN = ROOT / "outputs/skin"
PRINT = SKIN / "print"
# Each direction in the assembly frame points up from the print bed.
DIRECTIONS = {"left_foot": [0,0,1], "right_foot": [0,0,1], "beak": [1,0,0],
              "torso": [0,0,-1], "head": [-1,0,0]}


def main():
    PRINT.mkdir(exist_ok=True)
    details=[]
    for name,u in DIRECTIONS.items():
        mesh=trimesh.load_mesh(SKIN/(name+".stl"))
        a=trimesh.geometry.align_vectors(u,[0,0,1])
        mesh.apply_transform(a)
        delta=-mesh.bounds[0]
        mesh.apply_translation(delta)
        a[:3,3]+=delta
        mesh.export(PRINT/(name+".stl"))
        low = mesh.triangles[:,:,2].max(1) < .03
        details.append({
            "name":name, "assembly_to_print":np.round(a,6).tolist(),
            "size_mm":np.round(mesh.extents,2).tolist(),
            "bed_contact_mm2":round(float(mesh.area_faces[low].sum()),1),
            "solid_watertight":bool(mesh.is_volume)})
    (PRINT/"orientations.json").write_text(json.dumps(details,indent=2)+"\n")
    return details

if __name__=="__main__":
    print(main())
