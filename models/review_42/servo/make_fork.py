"""Relieve only the leading edge on the inner face of the SM30BL fork bridge.

Run with the original mechanical project available and CadQuery, trimesh,
numpy installed. Units millimetres, +Z towards output shaft.
"""
from pathlib import Path
import json,sys
import numpy as np
import cadquery as cq
import trimesh as tm
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
SOURCE=ROOT/'compact_small/outputs/joint'
NAME="F02_moving_fork"
TOP_EDGE_Y=15.60

def build():
    original=cq.importers.importStep(str(SOURCE/f'parts/{NAME}.step')).val()
    cut=cq.Solid.makeBox(25,TOP_EDGE_Y-12.5,10,(-12.5,12.5,38.5))
    shape=original.cut(cut).clean()
    assert shape.isValid() and len(shape.Solids())==1
    print('volumes',original.Volume(),shape.Volume(),original.Volume()-shape.Volume())
    modelpath=HERE/'parts'
    modelpath.mkdir(exist_ok=True,parents=True)
    cq.exporters.export(shape,str(modelpath/(NAME+'.step')))
    cq.exporters.export(shape,str(modelpath/(NAME+'.stl')),tolerance=.025,angularTolerance=.11)
    mesh=tm.load_mesh(modelpath/(NAME+'.stl'));assert mesh.is_volume
    data=json.loads((SOURCE/'print/print_placement.json').read_text())[NAME]
    mesh.apply_transform(data['local_to_print'])
    assert np.linalg.norm(mesh.bounds[0])<.001
    (HERE/'print').mkdir(exist_ok=True)
    mesh.export(HERE/f'print/{NAME}.stl')
    assert tm.load_mesh(HERE/f'print/{NAME}.stl').is_volume
    result={'units':'mm','feature':'Inner edge y=14 to y=15.6, at z=39.1 through 46.9. No other cut, hole or envelope change.',
            'pilot_inside_wall_mm':19.-2.-TOP_EDGE_Y,'insert_outer_envelope_wall_mm':19.-2.3-TOP_EDGE_Y,
            'original_volume_mm3':original.Volume(),'result_volume_mm3':shape.Volume(),'result_centroid_mm':shape.Center().toTuple(),
            'print_extents_mm':mesh.extents.tolist(),'local_to_print':data['local_to_print']}
    (HERE/'fork_change.json').write_text(json.dumps(result,indent=2)+'\n')
if __name__=='__main__': build()
