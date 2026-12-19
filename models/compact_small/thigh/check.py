"""Check cheeks against port hardware, rear connectors and rotary pieces in motor coordinates."""
import json
from pathlib import Path
import manifold3d as mf
import numpy as np
import trimesh

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'compact_small/outputs'
EPS=.01

def manifold(mesh):
    solid=mf.Manifold(mf.Mesh(np.asarray(mesh.vertices,dtype=np.float32),
                             np.asarray(mesh.faces,dtype=np.uint32)))
    assert solid.status()==mf.Error.NoError
    return solid

def file(p):
    return trimesh.load_mesh(p)

def main():
    d=json.loads((OUT/'frame/placement.json').read_text())
    jdata=json.loads((OUT/'joint/joint_parts.json').read_text())['parts']
    solids={k:manifold(file(OUT/'joint'/v['mesh'])) for k,v in jdata.items()}
    fixed={k:s for k,s in solids.items() if jdata[k]['group']=='fixed'}
    fixed.update({k:manifold(file(OUT/'joint'/(k+'.stl'))) for k in ('fixed_hardware','rear_plugs')})
    moving={k:s for k,s in solids.items() if jdata[k]['group']=='moving'}
    if (OUT/"joint/moving_hardware.stl").exists():
        moving["moving_hardware"]=manifold(file(OUT/"joint/moving_hardware.stl"))
    rot=mf.Manifold.batch_boolean(list(moving.values()),mf.OpType.Add)
    records={}
    for side in ['left','right']:
        for k in ['hip_pitch','knee']:
            name=f'{side}_{k}'
            M=np.asarray(d['joints'][name]['matrix'])
            cheek=file(OUT/'thigh'/(side+'_thigh.stl'));cheek.apply_transform(np.linalg.inv(M))
            c=manifold(cheek)
            sign=(1 if side=='left' else -1)*(1 if k=='hip_pitch' else -1)
            # Head envelopes for four M3x8 low round-head fasteners, plus
            # a straight 15 mm stub key beyond the seated screw head.
            head=[]; tools=[]
            for y in (-16,-4):
                for z in (11,23):
                    for pieces,r,x1,x2 in [(head,2.85,23.0,24.65),(tools,2.5,24.65,39.65)]:
                        h=mf.Manifold.cylinder(x2-x1,r,r,48).rotate((0,90*sign,0)).translate((sign*x1,y,z))
                        pieces.append(h)
            heads=mf.Manifold.batch_boolean(head,mf.OpType.Add)
            drivers=mf.Manifold.batch_boolean(tools,mf.OpType.Add)
            fixed_errors={key:round((c^s).volume(),4) for key,s in fixed.items() if (c^s).volume()>EPS}
            tool_cut=(drivers ^ c).volume()
            bolt_cut=(heads ^ c).volume()
            r={}
            candidate=c+heads
            for sign_a in [-1,1]:
                for a in range(0,91):
                    deg=a*sign_a
                    v=(candidate ^ rot.rotate((0,0,deg))).volume()
                    if v>EPS:
                        hits={k:round((candidate ^ val.rotate((0,0,deg))).volume(),4) for k,val in moving.items()
                              if (candidate ^ val.rotate((0,0,deg))).volume()>EPS/10}
                        r[str(sign_a)]=dict(clear_until_deg=deg-sign_a,first_hit_deg=deg,hit_components_mm3=hits)
                        break
                else:r[str(sign_a)]=dict(clear_until_deg=90*sign_a)
            records[name]=dict(stationary_overlaps_mm3=fixed_errors,head_overlap_mm3=round(bolt_cut,3),
                driver_inside_cheek_mm3=round(tool_cut,3),relative_cheek_fork_sweep=r)
    print(json.dumps(records,indent=2))
    (OUT/'thigh/fit.json').write_text(json.dumps(records,indent=2)+'\n')
    assert not any(r['stationary_overlaps_mm3'] or r['head_overlap_mm3']>.01 or r['driver_inside_cheek_mm3']>.01 for r in records.values())

if __name__=='__main__':
    main()
