"""Neutral, assembled driver clearance to all 144 module interfaces, incl. other parts."""
from pathlib import Path
import numpy as np
import json
import sys
import fcl,trimesh
HERE=Path(__file__).resolve().parent
BASE=HERE.parents[1]/'compact_small'
sys.path.insert(0,str(BASE/'walking'))
from cad_guard import CadGuard

def jobs():
    state=json.loads((BASE/'outputs/frame/placement.json').read_text())
    for name,link in state['links'].items():
        for port in link['ports']:yield name,port
    for link in json.loads((BASE/'outputs/thigh/parts.json').read_text()):
        for p in link['ports']:
            joint=state['joints'][p['joint']]
            sign=1 if p['port']=='fixed+' else -1
            yield link['name'],dict(normal=sign*np.array(joint['matrix'])[:3,0],local_port=p['port'],holes=p['holes'],joint=p['joint'])
    shells={'torso_left':'body_L','torso_right':'body_R','head_a':'head_R','head_b':'head_L','beak':'lower_bill','left_foot':'left_foot','right_foot':'right_foot'}
    for k,o in shells.items():yield 'skin/'+o,state['skin_ports'][k]

def main():
    g=CadGuard()
    cr=fcl.CollisionRequest(num_max_contacts=1,enable_contact=False)
    rows=[]
    for receiver,p in jobs():
        n=np.array(p['normal'])
        mat=trimesh.geometry.align_vectors([0,0,1.],n)[:3,:3]
        for k,h in enumerate(p['holes']):
            tests={}
            for name,start,rad,length in [('short_driver',5.18,1.16,15.),('screw_insertion',5.18,2.85,8.)]:
                center=np.array(h)+(start+.5*length)*n
                tool=fcl.CollisionObject(fcl.Cylinder(rad,length),fcl.Transform(mat,center))
                broad=np.where((np.abs(g.mid-center)<g.half+np.abs(n*length*.5)+rad).all(1))[0]
                tests[name]=[g.names[i] for i in broad if fcl.collide(tool,g.objects[i],cr,fcl.CollisionResult())]
            rows.append(dict(part=receiver,joint=p['joint'],port=p['local_port'],hole=k+1,**tests))
    assert len(rows)==144
    bad=[r for r in rows if r['short_driver'] or r['screw_insertion']]
    print('count',len(bad))
    for r in bad:print(r['part'],r['joint'],r['hole'],r['short_driver'],r['screw_insertion'])
    (HERE/'access.json').write_text(json.dumps(dict(description='Complete neutral pose. Cylindrical envelopes start 5.18 mm from the bare pad. A clash indicates a sequencing or tool-access requirement, not a final assembly collision. No peripheral equipment installed.',total=len(rows),blocked=bad,all=rows),indent=2)+'\n')
if __name__=='__main__':main()
