"""Place plane contact points on the CAD tread boundary, and set the ground solver.

The runtime model stores the new contact geoms in XML. This reconstruction
uses the prior sole poses and the CAD foot mesh already present in the model.
"""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import mujoco as mj
import numpy as np


def convex_outline(points):
    pts=sorted(set(map(tuple,points)))
    def turn(p,q,r):
        return (q[0]-p[0])*(r[1]-p[1])-(q[1]-p[1])*(r[0]-p[0])
    def half(items):
        result=[]
        for p in items:
            while len(result)>=2 and turn(result[-2],result[-1],p)<=0:
                result.pop()
            result.append(p)
        return result
    return np.asarray(half(pts)[:-1]+half(reversed(pts))[:-1])


def support_corners(hull,tolerance):
    # Insert the farthest missing boundary sample until every arc stays within tolerance.
    ids=sorted(set(np.argmax(hull@np.array([np.cos(a),np.sin(a)])) for a in np.arange(4)*np.pi/2))
    while True:
        worst=-1;idx=-1
        for j,first in enumerate(ids):
            last=ids[(j+1)%len(ids)]
            arc=np.arange(first,last+1 if last>first else last+1+len(hull))%len(hull)
            line=hull[last]-hull[first]
            distance=np.abs((hull[arc,0]-hull[first,0])*line[1]-(hull[arc,1]-hull[first,1])*line[0])/np.linalg.norm(line)
            k=int(np.argmax(distance))
            if distance[k]>worst:worst=distance[k];idx=arc[k]
        if worst<=tolerance:return hull[ids],float(worst)
        ids.append(idx);ids.sort()


def revise(source,target,tread=True,time_constant=.002,impedance=".97 .995 .001",physics_dt=.001):
    model=mj.MjModel.from_xml_path(str((source/'scene.xml').resolve()))
    data=mj.MjData(model);mj.mj_resetDataKeyframe(model,data,model.key('stand').id);mj.mj_forward(model,data)
    xml=ET.parse(source/'robot.xml');scene=ET.parse(source/'scene.xml');cfg=json.loads((source/'parameters.json').read_text())
    stats={}
    for side in ('left','right'):
        body=xml.find(f".//body[@name='{side}_ankle_link']")
        i=model.geom('vis_'+side+'_foot').id;mesh=model.geom_dataid[i];v=model.mesh_vertadr[mesh]
        local=model.mesh_vert[v:v+model.mesh_vertnum[mesh]]
        foot=local@data.geom_xmat[i].reshape(3,3).T+data.geom_xpos[i]
        hull=convex_outline(np.round(foot[foot[:,2] < foot[:,2].min()+.000040,:2],8))
        xy,err=support_corners(hull,.00010)
        bodyid=model.body(side+'_ankle_link').id
        radius=.00025
        if tread:
            for g in list(body.findall('geom')):
                if g.get('name','').startswith(side+'_sole_'):body.remove(g)
            for k,(x,y) in enumerate(xy):
                localpos=(np.array([x,y,radius])-data.xpos[bodyid])@data.xmat[bodyid].reshape(3,3)
                ET.SubElement(body,'geom',name=f'{side}_sole_{k:02}',size=f'{radius:.8f}',pos=' '.join(f'{c:.12g}' for c in localpos),attrib={'class':'sole_contact'})
            cfg['sole'][side]=dict(cad_support_polygon_mm=(hull*1000).tolist(),
                                   contact_centers_xy_mm=(xy*1000).tolist(),pad_radius_mm=radius*1000)
        stats[side]=dict(sample_points=len(xy),underside_vertices=len(hull),outline_error_mm=err*1000,nominal_contact_radius_mm=.25)
    ref=f'{time_constant:g} 1'
    xml.find('option').set('timestep',f'{physics_dt:.10f}'.rstrip('0').lstrip('0'))
    sole=xml.find(".//default[@class='sole_contact']/geom")
    sole.set('solref',ref);sole.set('solimp',impedance)
    # The higher priority of the tread makes the specified time constant independent
    # of the legacy half-and-half mix with the floor's generic body-contact setting.
    sole.set('priority','1')
    target.mkdir(exist_ok=True,parents=True)
    xml.write(target/'robot.xml',encoding='utf-8',xml_declaration=True)
    scene.write(target/'scene.xml',encoding='utf-8',xml_declaration=True)
    cfg['tread_contact']=dict(tread_rebuilt=tread,solref=ref,solimp=impedance,priority=1,sides=stats,physics_dt_s=physics_dt)
    if tread:
        cfg['collision_model']['description'] += ' For contact with the plane the previous twelve sole spheres have been replaced by samples of the actual lower CAD hull within 0.10 mm of its horizontal boundary.'
    (target/'parameters.json').write_text(json.dumps(cfg,indent=2)+'\n')
    return cfg['tread_contact']


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('source',type=Path);p.add_argument('target',type=Path)
    args=p.parse_args()
    if args.target.resolve()==args.source.resolve():p.error('Write into a revised copy of the model directory.')
    print(json.dumps(revise(args.source,args.target),indent=2))
