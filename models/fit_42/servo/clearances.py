"""Rank real moving interfaces in the bare cassette, excluding designed fits."""
from verify_path import HERE,SOURCE,tm,part,get,obj,dist,transform,cylinder
from pathlib import Path
import numpy as np
import json
import fcl

def assess():
    fixed_hw=get('fixed_hardware').split()
    turning_hw=get('moving_hardware').split()
    above=[it for it in fixed_hw if it.centroid[2]>31.]
    posts=[it for it in fixed_hw if abs(it.centroid[0])>14.]
    output_nuts=[it for it in turning_hw if it.centroid[1]>18]
    lower=[it for it in turning_hw if it.centroid[2]<0]
    fixed={'F01':part('F01_fixed_saddle'),'F04':part('F04_bearing_cover'),'case':part('REF_SM30BL_case'),
           'ear_nuts':tm.util.concatenate(above),'port_nuts':tm.util.concatenate(posts),'plugs':get('rear_plugs')}
    mobile={'F02':tm.load_mesh(HERE/'parts/F02_moving_fork.stl'),'F03':part('F03_drive_cheek'),
            'fork_port_nuts':tm.util.concatenate(output_nuts),'idler_bolt':tm.util.concatenate(lower),
            'horn':part('REF_SM30BL_horn')}
    data=[]
    angles=np.linspace(0,84,841)
    for a,m in mobile.items():
        A=obj(m)
        for b,n in fixed.items():
            B=obj(n)
            if n.bounds[0,2]-m.bounds[1,2]>5 or m.bounds[0,2]-n.bounds[1,2]>5: continue
            vals=[]
            for ang in angles:
                transform(A,ang)
                vals.append(dist(A,B))
            arr=np.array(vals)
            if arr.min()>2:continue
            i=int(np.argmin(arr[:251])); k=int(np.argmin(arr))
            info={'moving':a,'fixed':b,'z0_mm':round(float(vals[0]),4),
                  '0_to_25deg_gap_mm':round(float(arr[i]),4),'0_to_25deg_angle':round(float(angles[i]),2),
                  '0_to_84deg_gap_mm':round(float(arr[k]),4),'0_to_84deg_angle':round(float(angles[k]),2)}
            transform(A,angles[k])
            qr=fcl.DistanceResult(); fcl.distance(A,B,fcl.DistanceRequest(enable_nearest_points=True),qr)
            info['extreme_near_points_mm']=np.round(qr.nearest_points,3).tolist()
            data.append(info)
    data.sort(key=lambda row: row['0_to_25deg_gap_mm'])
    # Check center screw reaches through F03 and does not hit adjacent countersinks.
    center=obj(cylinder(0,0,46.9,62.,2.85))
    F03=obj(mobile['F03'])
    F02=obj(mobile['F02'])
    item={'scope':'Unlinked SM30BL cassette, +0...84 deg, 0.1-deg nominal STL samples. Symmetric saddle and nut placement. Radial fits, sleeve and bearing checked by dimensional stack. Excludes flexible wires, adjacent links, and manufacturing variation.',
          'min_gaps_mm':data,'center_D5_7_vs_F03_radial_mm':dist(center,F03),'center_D5_7_vs_F02_mm':dist(center,F02)}
    (HERE/'clearances.json').write_text(json.dumps(item,indent=2)+'\n')
    for row in data:print(row['moving'],row['fixed'],row['z0_mm'],row['0_to_25deg_gap_mm'],row['0_to_84deg_gap_mm'])
if __name__=='__main__':assess()
