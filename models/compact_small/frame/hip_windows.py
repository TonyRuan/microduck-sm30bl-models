"""Open through-windows in the reinforced hip web, retaining perimeter and fastener land."""
import sys
from pathlib import Path
import itertools,json
import numpy as np
import trimesh,manifold3d as md
from layout import OUT,read,dump
from bridges import mesh,pp,pbox,cyl
from verify import mesh_solids

def windowed(source,state,side,radius=6.8,spacing=19.0):
    name=side+'_yaw_roll';doc=state['links'][name];sy=1 if side=='left' else -1
    part=mesh_solids(trimesh.load_mesh(source))
    # The front-to-back projections of the end pads retain a 6 mm surrounding collar.
    pads=[]
    for p in doc['ports']:
        pad=pbox(pp(state['joints'],p['joint'],p['local_port']),6.1)
        pads.append(pad.minkowski_sum(md.Manifold.sphere(5.0,10)))
    protect=md.Manifold.batch_boolean(pads,md.OpType.Add)
    # yz->xy for the analytic projected silhouette. A 4.5mm strip remains
    # around its edge. Hexagonal end-to-end perforations remove core mass
    # without trapping supports inside enclosed cavities.
    to_local=[[0,1,0,0],[0,0,1,0],[1,0,0,0]];to_world=[[0,0,1,0],[1,0,0,0],[0,1,0,0]]
    planar=part.transform(to_local).project().offset(-4.4)
    exclusions=[]
    for row in range(-1,10):
        z=112+row*(spacing*.8660254)
        for col in range(-4,5):
            y=sy*(8.+col*spacing+(row%2)*.5*spacing)
            # Round at vertices avoids abrupt notch roots.
            xs=md.CrossSection.circle(radius,6).offset(.75,md.JoinType.Round,18).translate((y,z))
            clip=xs^planar
            if not clip.is_empty():exclusions.append(clip)
    cut=md.CrossSection.batch_boolean(exclusions,md.OpType.Add).extrude(115.).translate((0,0,-54)).transform(to_world)
    s=part-(cut-protect);comps=sorted(s.decompose(),key=lambda item:-item.volume())
    return comps[0],(part.volume(),[i.volume() for i in comps[1:]])
if __name__=='__main__':
    side=sys.argv[1];source=Path(sys.argv[2]);st=read(OUT/'placement.json')
    s,(v,isolated)=windowed(source,st,side)
    p=OUT/'STL'/(side+'_yaw_roll.stl')
    from reinforce_hip import plane_seats
    ports=[pp(st['joints'],q['joint'],q['local_port']) for q in st['links'][side+'_yaw_roll']['ports']]
    for tol in [.055,.025,.005,0]:
        clean=s.simplify(tol) if tol else s
        clean=max(clean.decompose(),key=lambda g:g.volume())
        candidate=plane_seats(clean,ports)
        pieces=sorted(candidate.split(only_watertight=False),key=lambda m:-abs(m.volume))
        m=pieces[0]
        print('mesh',tol,m.is_volume,len(m.faces),len(pieces),flush=True)
        if m.is_volume:break
    assert m.is_volume and len(m.split())==1
    m.export(p)
    print(side,round(v),round(m.volume),isolated[:5],flush=True)
