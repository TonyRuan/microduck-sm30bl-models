"""Compare horizontal slices of both CAD solids. Geometric stiffness proxies only."""
import json
from pathlib import Path

import numpy as np
import trimesh

from build_relief import solid
HERE=Path(__file__).resolve().parent
SIM=HERE.parents[1]/'simulation'


def section_properties(shape,z):
    area=0.
    first=np.zeros(2)
    tensor=np.zeros((2,2))
    for loop in shape.slice(z).to_polygons():
        p=np.asarray(loop)
        q=np.roll(p,-1,axis=0)
        cross=p[:,0]*q[:,1]-q[:,0]*p[:,1]
        area+=cross.sum()/2.
        first+=((p+q)*cross[:,None]).sum(axis=0)/6.
        diag=((p*p+p*q+q*q)*cross[:,None]).sum(axis=0)/12.
        tensor[0,0]+=diag[0];tensor[1,1]+=diag[1]
        tensor[0,1]+=((2*p[:,0]*p[:,1]+p[:,0]*q[:,1]+q[:,0]*p[:,1]+2*q[:,0]*q[:,1])*cross).sum()/24.
    tensor[1,0]=tensor[0,1]
    centroid=first/area
    centroidal=tensor-area*np.outer(centroid,centroid)
    return area,np.linalg.eigvalsh(centroidal)


def main():
    old=solid(trimesh.load_mesh(SIM/'model/assets/trunk.stl'))
    new=solid(trimesh.load_mesh(HERE/'trunk.stl'))
    rows=[]
    # Sample cell midpoints through the revised height range. Include all material
    # in each XY section and retain the weakest- and strongest-axis area moments.
    for z in np.arange(128.25,163.5,.5):
        ao,io=section_properties(old,z)
        an,inn=section_properties(new,z)
        if not (ao>1 and (io>0).all()):continue
        rows.append(dict(z_mm=z,old_area_mm2=ao,new_area_mm2=an,area_ratio=an/ao,
                         old_principal_I_mm4=io.tolist(),new_principal_I_mm4=inn.tolist(),
                         minor_ratio=inn[0]/io[0],major_ratio=inn[1]/io[1]))
    report=dict(method='Horizontal slices every 0.5 mm from z=128.25 through 163.25 mm. Geometric properties of the full CAD cross-section; excludes vertical and oblique section load paths, polymer fill/layer direction, stress concentration, fatigue, bolt slip and yielding.',
                samples=len(rows),columns=list(rows[0]),
                minimum_ratios={x:min(rows,key=lambda r:r[x]) for x in ('area_ratio','minor_ratio','major_ratio')},
                rows=rows)
    (HERE/'section_properties.json').write_text(json.dumps(report,indent=2)+'\n')
    print([(k,v['z_mm'],v[k]) for k,v in report['minimum_ratios'].items()])
if __name__=='__main__':
    main()
