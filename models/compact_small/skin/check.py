"""Neutral and isolated sampled interface checks. Coordinates in mm, positive volume in mm³."""
from pathlib import Path
import json
import itertools
import numpy as np
from scipy.spatial.transform import Rotation
from common import *
from generate import PLACEMENT

class Piece:
    def __init__(self,n,s,m,skin=False):
        self.name=n;self.s=s;self.m=m;self.skin=skin
        self.box=np.array(s.bounding_box()).reshape(2,3)

def read_mesh(path):
    m=trimesh.load_mesh(path)
    # Boolean loaded mesh; components, e.g. screw heads, can be separate.
    assert m.is_volume,path
    return manifold(m)
def parts():
    ss=[Piece(p['part'],read_mesh(OUT/p['mesh']),p['motion'],True)
        for p in json.loads((OUT/'parts.json').read_text())]
    jj=OUT.parent/'joint'
    reg=json.loads((jj/'joint_parts.json').read_text())['parts']
    grouped={g:fused([read_mesh(jj/info['mesh']) for name,info in reg.items() if info['group']==g]) for g in ('fixed','moving')}
    for g in ['rear_plugs','fixed_hardware','moving_hardware','moving_port_heads','fixed_negative_port_heads','fixed_positive_port_heads']:
        # Hardware STLs can be compound meshes; union the individual closed solids.
        mesh=trimesh.load_mesh(jj/(g+'.stl'))
        grouped[g]=fused([manifold(piece) for piece in mesh.split(only_watertight=False)])
    active={k:set() for k in PLACEMENT['joints']}
    def activate(k,which):active[k].add({'moving':'moving_port_heads','fixed-':'fixed_negative_port_heads','fixed+':'fixed_positive_port_heads'}[which])
    for p in PLACEMENT['skin_ports'].values(): activate(p['joint'],p['local_port'])
    for link in PLACEMENT.get('links',{}).values():
        for p in link['ports']: activate(p['joint'],p['local_port'])
    thigh=OUT.parent/'thigh/parts.json'
    if thigh.exists():
        for link in json.loads(thigh.read_text()):
            for p in link['ports']:activate(p['joint'],p['port'])
    rows=ss.copy()
    for k,row in PLACEMENT['joints'].items():
        T=np.array(row['matrix'])[:3]
        for g,s in grouped.items():
            if g.endswith('port_heads') and g not in active[k]:continue
            m=row['moving_motion'] if g.startswith('moving') else row['fixed_motion']
            rows.append(Piece(k+':'+g,s.transform(T),m))
    if thigh.exists():
        for q in json.loads(thigh.read_text()):
            rows.append(Piece(q['name'],read_mesh(ROOT/q['mesh']),q['motion']))
    for k,row in PLACEMENT.get('links',{}).items():
        rows.append(Piece(k,read_mesh(OUT.parent/'frame'/row['mesh']),row['motion']))
    tray=OUT.parent/'tray/rear_tray.stl'
    if tray.exists(): rows.append(Piece('rear_tray',read_mesh(tray),None))
    return ss,rows

def motion(angle,k):
    j=PLACEMENT['joints'][k]
    R=Rotation.from_rotvec(np.deg2rad(angle)*np.array(j['axis'])).as_matrix()
    t=np.array(j['center']);return np.column_stack((R,t-R@t))
def desc(owner,k):
    while owner is not None:
        if owner==k:return True
        owner=PLACEMENT['joints'][owner]['parent']
    return False
def common(p,q):
    if np.min(np.minimum(p.box[1],q.box[1])-np.maximum(p.box[0],q.box[0]))<1.e-5:return 0.
    return (p.s^q.s).volume()
def checks(poses,parts_):
    ss,rows=parts_
    base={}
    for p,q in itertools.combinations(rows,2):
        if not (p.skin or q.skin): continue
        v=common(p,q)
        if v>.008:base[p.name+' vs '+q.name]=round(v,3)
    out={}
    for k,ang in poses:
        R=motion(ang,k);cache={}
        wh={}
        for obj in rows:
            wh[obj.name]=desc(obj.m,k)
            cache[obj.name]=Piece(obj.name,obj.s.transform(R),obj.m,obj.skin) if wh[obj.name] else obj
        conflicts={}
        for p,q in itertools.combinations(rows,2):
            if not (p.skin or q.skin) or wh[p.name]==wh[q.name]:continue
            v=common(cache[p.name],cache[q.name])
            if v>.008:conflicts[p.name+' vs '+q.name]=round(v,2)
        if conflicts:out[f'{k} {ang}']=conflicts
    return base,out
if __name__=='__main__':
    P=parts()
    jj=PLACEMENT['joints']
    poses=[(k,a) for k in jj for a in (-10,10) if jj[k]['original_range_deg'][0]<=a<=jj[k]['original_range_deg'][1]]
    poses+= [('mouth',a) for a in range(1,31)]+[(k,a) for k in ['left_ankle','right_ankle'] for a in (-30,-20,20,30)]
    base,results=checks(poses,P)
    shapes={p.name:p.s for p in P[0]}
    open_bill=shapes['lower_bill'].transform(motion(30,'mouth'))
    gaps={side:round(shapes[side].min_gap(open_bill,20),4) for side in ('head_L','head_R')}
    print('neutral:',base,'\nposed:',results,'\nfully open bill versus fixed cheek (mm):',gaps)
    (OUT/'motion_check.json').write_text(json.dumps(dict(threshold_mm3=.008,neutral=base,isolated_poses=poses,collisions=results,fully_open_bill_to_head_mm=gaps),indent=2)+'\n')
