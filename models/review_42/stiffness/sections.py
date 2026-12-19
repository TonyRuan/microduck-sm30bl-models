"""Compare continuous CAD geometry before and after opening the assembly tool paths."""
import json
import sys
from pathlib import Path
import numpy as np
import trimesh

from compare import ROOT, UPDATE, HERE, digest

sys.path.insert(0,str(ROOT/'compact_small/walking/hip'))
from check_sections import section_properties,solid


def main():
    old=UPDATE/'trunk_before_ports.stl'
    new=UPDATE/'trunk.stl'
    samples={}
    geometry=[trimesh.load_mesh(src) for src in (old,new)]
    for axis in range(3):
        parts=[]
        for part in geometry:
            copy=part.copy()
            # Rotate XYZ cyclically to put the selected axis along section normal Z.
            copy.vertices=np.roll(part.vertices,2-axis,axis=1)
            parts.append(solid(copy))
        low,high=geometry[0].bounds[:,axis]
        rows=[]
        for value in np.arange(low+.125,high,.25):
            ao,io=section_properties(parts[0],value)
            an,inn=section_properties(parts[1],value)
            if ao<1 or min(io)<=0:continue
            rows.append(dict(station_mm=float(value),area_before_mm2=ao,area_after_mm2=an,
                         area_loss_pct=float(100*(1-an/ao)),weak_I_loss_pct=float(100*(1-inn[0]/io[0])),
                         strong_I_loss_pct=float(100*(1-inn[1]/io[1]))))
        samples['xyz'[axis]]=dict(samples=len(rows),extrema={k:max(rows,key=lambda row:row[k]) for k in
                                     ('area_loss_pct','weak_I_loss_pct','strong_I_loss_pct')})
    report=dict(before_sha256=digest(old),after_sha256=digest(new),
        method='Entire CAD sections through trunk in three orientations, 0.25 mm stations from mid-cell. Moments are centroidal principal area moments; the material within a plane can be disconnected. Geometric diagnostics only.',samples=samples)
    (HERE/'trunk_sections.json').write_text(json.dumps(report,indent=2)+'\n')
    for axis,value in samples.items():
        print(axis,[(k,round(v['station_mm'],2),round(v[k],2)) for k,v in value['extrema'].items()])


if __name__=='__main__':main()
