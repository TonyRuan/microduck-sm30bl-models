"""Place each individual manufactured link on a flat, axis-aligned bed contact."""
import itertools
import json
from pathlib import Path
import numpy as np
import trimesh

ROOT=Path(__file__).resolve().parents[2]
FRAME=ROOT/'outputs/frame'


def main():
    dest=FRAME/'print'
    dest.mkdir(exist_ok=True)
    results={}
    for src in sorted((FRAME/'STL').glob('*.stl')):
        mesh=trimesh.load_mesh(src)
        normals=mesh.face_normals
        points=mesh.triangles_center
        best=None
        for i,s in itertools.product(range(3),(-1,1)):
            axis=np.eye(3)[i]*s
            base=np.max(mesh.vertices@axis)
            on_bed=(np.abs(points@axis-base)<.015)&(normals@axis>.999)
            area=mesh.area_faces[on_bed].sum()
            span=np.ptp(mesh.vertices@axis)
            score=area/(1+span/100)
            if best is None or score>best[0]:
                best=(score,axis,area)
        _,axis,area=best
        transform=trimesh.geometry.align_vectors(axis, [0,0,-1])
        mesh.apply_transform(transform)
        translation=-mesh.bounds[0]
        mesh.apply_translation(translation)
        transform[:3,3]=translation
        assert mesh.is_volume
        mesh.export(dest/src.name)
        results[src.stem]=dict(world_to_print_matrix=transform.tolist(),extents_mm=mesh.extents.round(2).tolist(),
                               bed_face_area_mm2=round(area,2))
    (dest/'orientation.json').write_text(json.dumps(results,indent=2)+'\n')


if __name__=='__main__':
    main()
