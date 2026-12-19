"""Check a filled battery tray and its mounting fasteners while the robot moves."""
import json
import sys
from pathlib import Path

import manifold3d as mf
import numpy as np

PACKAGE=Path(__file__).resolve().parents[1]
OUT=PACKAGE/'outputs'
sys.path.insert(0,str(PACKAGE/'frame'))
from verify import items_for, mesh_solids, motion_maps

def fixtures(data):
    cargo=mf.Manifold.cube(data['cargo_size_xyz_mm']).translate(data['cargo_min_mm'])
    screws=mf.Manifold()
    y0=data['tab_mating_plane_abs_y_mm']
    for side in [-1,1]:
        for x,z in data['holes_XZ_mm']:
            def cyl(y,r,h):
                return mf.Manifold.cylinder(h,r,r,48).rotate((side*90,0,0)).translate((x,side*y,z))
            screws+=cyl(y0+7.65,2.85,1.65)+cyl(y0+6,1.5,14)+cyl(y0-3.5,3.18,2.4)
    return {'sample_cargo':cargo,'tray_screws':screws}

def main():
    state=json.loads((OUT/'frame/placement.json').read_text())
    limits=json.loads((OUT/'frame/motion-check.json').read_text())['isolated']
    baseline=json.loads((PACKAGE.parent/'compact/outputs/frame/motion-check.json').read_text())['isolated']
    ranges={n:[min(v['-1']['last_clear_test_deg'],baseline[n]['-1']['last_clear_test_deg']),
               max(v['1']['last_clear_test_deg'],baseline[n]['1']['last_clear_test_deg'])] for n,v in limits.items()}
    assert len(ranges)==15
    joints=state['joints']
    parts=items_for(joints)
    data=json.loads((OUT/'tray/tray.json').read_text())
    objects=fixtures(data)
    bbox={k:np.array(v.bounding_box()).reshape(2,3) for k,v in objects.items()}
    solid={}
    tested={}
    overlaps=[]
    testcount=0
    for item in parts:
        if item['name']=='rear_tray':
            objects['tray']=mesh_solids(item['raw'])
            bbox['tray']=np.array(objects['tray'].bounding_box()).reshape(2,3)
    by_motion={}
    for item in parts:
        if item['name']!='rear_tray':
            by_motion.setdefault(item['motion'],[]).append(item)
    def run(q,tag):
        nonlocal testcount
        testcount+=1
        maps=motion_maps(joints,q)
        for motion,items in by_motion.items():
            mat=maps[motion][:3]
            key=(motion,mat.round(7).tobytes())
            if key in tested:
                pairs=tested[key]
                if pairs:overlaps.extend([[tag,*p] for p in pairs])
                continue
            pairs=[]
            for p in items:
                box=p['corners']@mat[:,:3].T+mat[:,3]
                lo=box.min(axis=0);hi=box.max(axis=0)
                for n,obj in objects.items():
                    bb=bbox[n]
                    if np.min(np.minimum(hi,bb[1])-np.maximum(lo,bb[0]))<.0002:continue
                    name=p['name']
                    if name not in solid:solid[name]=mesh_solids(p['raw'])
                    v=(obj^solid[name].transform(mat)).volume()
                    if v>.025:pairs.append([n,name,round(v,3)])
            tested[key]=pairs
            if pairs:overlaps.extend([[tag,*p] for p in pairs])
    run({},'zero')
    for n,(lower,upper) in ranges.items():
        for a in range(lower,upper+1):run({n:a},n+' '+str(a))
    # Inward/outward synchronized hip yaw and double-support ankle movements.
    for n,vals in [('hip_yaw',range(-22,23)),('ankle',np.arange(-9.,9.1,.5))]:
        for a in vals:run({'left_'+n:a,'right_'+n:-a},'paired '+n+' '+str(a))
    rng=np.random.default_rng(3287)
    for a in [2,4,8,12]:
        for i in range(100):
            q={k:float(rng.uniform(max(v['original_range_deg'][0],-a),min(v['original_range_deg'][1],a))) for k,v in joints.items()}
            run(q,'mixed '+str(a)+' #'+str(i))
    result={'method':'Separate rigid manifold overlap checks of filled tray, 28x58x90 reference cargo and four M3x14 low head/shaft/nut/tail envelopes relative to moving physical joint/connector, bridge, thigh and exterior geometry. Inertia, loose straps and cable loops are not represented. Threshold 0.025 mm³.',
            'poses':testcount,'ranges_deg':ranges,'isolated_scope':'Union of the previously validated larger assembly limits and the current isolated limits. Other assembly pairs may reach contact first.','body_relative_transforms':len(tested),
            'counts':{typ:sum(r[1]==typ for r in overlaps) for typ in objects},'first_hits':overlaps[:40]}
    (OUT/'tray/motion.json').write_text(json.dumps(result,indent=2)+'\n')
    print(result,flush=True)
if __name__=='__main__':main()
