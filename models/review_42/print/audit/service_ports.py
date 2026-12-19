"""Clear the right-hand service panel screw and the ankle insertion paths."""
import argparse
import json
import hashlib
from pathlib import Path
import numpy as np
import trimesh
import manifold3d as md
from open_heads import solid,as_mesh,MODEL,REVISIONS,pin
from bolt_access import read,OUT,ports
from verify import transform_for

def box(x0,x1,y0,y1,z0,z1,sign=1):
    return md.Manifold.cube([x1-x0,y1-y0,z1-z0]).translate([x0, y0 if sign>0 else -y1,z0])

def panel():
    layout=read(OUT/'frame/placement.json')
    n=np.array([1.,0.,0.])
    shift=np.array(layout['official_trunk_shift_before_scaling'])
    p=(np.array([81.25,-31.,139.])+shift)*layout['scale']
    return [pin(3.05,p,n,3.365,63.)]

def cut(name,shapes,publish):
    group='frame' if name.endswith('_shin') else 'skin'
    source=MODEL/(name+'.stl')
    stock=solid(trimesh.load_mesh(source))
    cutter=md.Manifold.batch_boolean(shapes,md.OpType.Add)
    parts=sorted((stock-cutter).decompose(),key=lambda q:-q.volume())
    raw=parts[0].simplify(.0002) if group=='frame' else parts[0]
    loss=[]
    for k,p in ports():
        if k!=name:continue
        for h in p['holes']:
            keep=pin(3.30,np.array(h),np.array(p['normal']),.01,3.49)
            loss.append(float((stock^keep).volume()-(raw^keep).volume()))
    out=as_mesh(raw)
    report=dict(name=name,raw_volume_mm3=stock.volume(),new_volume_mm3=raw.volume(),reduction_percent=100*(1-raw.volume()/stock.volume()),trimmed_fragments_mm3=[p.volume() for p in parts[1:] if p.volume()>.001],port_land_loss_mm3=loss)
    print(name,report['reduction_percent'],sum(report['trimmed_fragments_mm3']),max(loss or [0]),out.is_volume)
    if publish:
        assert raw.status()==md.Error.NoError and out.is_volume and max(loss or [0])<.001 and report['reduction_percent']<4
        rev=REVISIONS/(name+'.stl')
        out.export(rev);report['sha256']=hashlib.sha256(rev.read_bytes()).hexdigest()
        tf=transform_for(group,name)
        out.apply_transform(tf);tf[:3,3]-=out.bounds[0];out.apply_translation(-out.bounds[0])
        report['local_to_print']=tf.tolist()
        path=REVISIONS/'print'/(name+'.stl')
        out.export(path)
        mesh=trimesh.load_mesh(path);assert mesh.is_volume and len(mesh.split(only_watertight=False))==1
        rev.with_suffix('.json').write_text(json.dumps(report,indent=2)+'\n')

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--publish',action='store_true')
    args=p.parse_args()
    cut('face',panel(),args.publish)
    for side,s in [('left',1),('right',-1)]:
        cut(side+'_foot',[box(-59.36,-38.56,46.1,53.6,16.2,40,s),box(-61.55,-36.37,108.42,113.5,16.2,40,s)],args.publish)
        cut(side+'_shin',[box(-68.863,-29.513,86.353,91.351,61.983,78.652,s),box(-63.351,-34.552,90.541,95.152,61.871,77.461,s),box(-57.809,-40.113,95.052,99.221,61.638,77.419,s)],args.publish)
