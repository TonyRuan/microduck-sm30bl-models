"""Trace every used external SM30BL module port to the actual neutral link mesh."""
from collections import defaultdict
import json
import numpy as np
from reference import ROOT,OUT
import trimesh

def main():
    layout=json.loads((OUT/'frame/placement.json').read_text())
    ports=[]
    for k,v in layout['links'].items():
        for p in v['ports']:
            ports.append((k,OUT/'frame'/v['mesh'],p))
    skins={'torso_left':'body_L','torso_right':'body_R','head_a':'head_R','head_b':'head_L',
           'left_foot':'left_foot','right_foot':'right_foot','beak':'lower_bill'}
    for k,p in layout['skin_ports'].items():
        owner=skins[k];ports.append((owner,OUT/'skin'/(owner+'.stl'),p))
    thighs=json.loads((OUT/'thigh/parts.json').read_text())
    for v in thighs:
        for p in v['ports']:
            xf=np.array(layout['joints'][p['joint']]['matrix']);sign=1 if p['port']=='fixed+' else -1
            q=dict(local_port=p['port'],normal=sign*xf[:3,0],u=xf[:3,1],v=xf[:3,2],holes=p['holes'],joint=p['joint'])
            ports.append((v['name'],ROOT/v['mesh'],q))
    seen={}; out=[]
    for owner,path,p in ports:
        k=(p['joint'],p['local_port'])
        if k in seen:raise AssertionError(('double-booked port',k,owner,seen[k]))
        seen[k]=owner
        mesh=trimesh.load_mesh(path)
        normal,u,v=np.array(p['normal']),np.array(p['u']),np.array(p['v'])
        holes=np.array(p['holes'])
        centerline=np.array([h+d*normal for h in holes for d in [.15,1.75,3.1]])
        # Clamping land near hole mid-depth: eight radial points per hole.
        land=np.array([h+1.5*normal+2.5*(u*np.cos(a)+v*np.sin(a)) for h in holes for a in np.arange(8)*np.pi/4])
        blocked=int(mesh.contains(centerline).sum())
        absent=int((~mesh.contains(land)).sum())
        out.append(dict(joint=k[0],port=k[1],receiver=owner,obstructed_center_samples=blocked,missing_annular_samples=absent))
    assert all({s[1] for s in seen if s[0]==j}&{'fixed-','fixed+'} and (j,'moving') in seen for j in layout['joints'])
    doc=dict(ports=len(ports),total_port_bolts=len(ports)*4,unique_interface_claims=True,
             all_parent_child_connections_present=True,hole_centerline_samples=12*len(ports),
             land_samples=32*len(ports),records=out)
    (OUT/'validation/ports.json').write_text(json.dumps(doc,indent=2)+'\n')
    bad=[r for r in out if r['obstructed_center_samples'] or r['missing_annular_samples']]
    print('ports',len(ports),'suspect',bad,flush=True)
    assert not bad

if __name__=='__main__':main()
