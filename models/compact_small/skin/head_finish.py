"""Open lightening pockets and preserve the short hex-key access in the fitted head bridges."""
import sys,json
from pathlib import Path
import numpy as np
from scipy.ndimage import distance_transform_edt as edt, gaussian_filter
from skimage.measure import marching_cubes
import trimesh,manifold3d as md
from head_braces import C,BASE,source_path,grid,NAMES,inside_grid,mesh_solids,plane_seats,cyl,pp,mesh
from verify import items_for,motion_maps

def finish(name,gross,state,items,rib):
    j=state['joints'];info=state['links'][name];base=mesh_solids(trimesh.load_mesh(source_path(name)))
    old=trimesh.load_mesh(source_path(name))
    dx=1.
    ed=grid(gross.bounds[0]-3,gross.bounds[1]+3,dx)
    centers=np.array([q[0]+dx*.5 for q in ed])
    stock=inside_grid(gross,ed);org=inside_grid(old,ed)
    d0=edt(~org,sampling=dx);depth=edt(stock,sampling=dx)
    x,y,z=np.array(np.meshgrid(*[(a[:-1]+a[1:])*.5 for a in ed],indexing='ij'))
    if name=='head_yaw_roll':
        # Recurrent openings in the two broad faces leave longitudinal shear
        # webs, deep perimeter rails and solid ends on each four-screw pad.
        keep=(d0<rib) | (depth<2.8)&((y%19<3.0)|(np.abs((x-z)%34-17)<1.9))
    elif name=='head_pitch_yaw':keep=(d0<rib)|(depth<2.8)&(abs((x+z)%24-12)<2.0)
    else:
        # Keep the outer fibre of the second rear branch and leave periodic
        # web crossings to tie the top and bottom skins together.
        keep=(depth<=2.9)|(d0<=3.4)|(np.abs((x+y+z)%23-11.5)<1.6)
    if name!='head_carrier':
        # Clear material inside the deep section; leave regular 2.8mm internal webs.
        keep &= (depth<=3.4)|(d0<=3.4)|(np.abs((x+y+z)%24-12)<1.6)
    field=stock&keep
    v,f,*_=marching_cubes(gaussian_filter(edt(field)-edt(~field),.68),0.)
    face=trimesh.Trimesh(v*dx+centers,f)
    if face.volume<0:face.invert()
    light=mesh_solids(face).simplify(.12)
    ports=[pp(j,p['joint'],p['local_port']) for p in info['ports']]
    for it in items:
        if it['name']==name:continue
        if not(it['name'].startswith('skin/') or it['name'].endswith('port_heads')):continue
        if np.any(gross.bounds[0]-1>it['corners'].max(0)) or np.any(it['corners'].min(0)>gross.bounds[1]+1):continue
        # Trim exact registered surfaces as grid interpolation near thin shell walls
        # can hide a facet. Keep original fitting where its interfaces are nominal.
        shape=mesh_solids(it['raw']);volume=(light^shape).volume()
        if volume>.001:
            cutter=md.Manifold.batch_boolean([shape.translate(t) for t in ((0,0,0),(1.,0,0),(-1.,0,0),(0,1.,0),(0,-1.,0),(0,0,1.),(0,0,-1.))],md.OpType.Add)
            light=light-cutter
    nbs=[]
    from bridges import frame_box
    for p in ports:
        n,u,v,c=[p[k] for k in ('normal','u','v','center')]
        light-=frame_box(c-8*n,[u,v,n],[11.,11.,8.14])
        for h in p['holes']:
            nbs.extend([cyl(h-1.0*n,h+3.55*n,1.7),cyl(h+3.5*n,h+5.23*n,3.0),cyl(h+5.15*n,h+23*n,1.50)])
    final=(light+base)-md.Manifold.batch_boolean(nbs,md.OpType.Add)
    out=plane_seats(max(final.decompose(),key=lambda t:t.volume()).simplify(.055),ports)
    assert out.is_volume and len(out.split())==1
    print(name,'mm3',round(out.volume),len(out.faces),flush=True)
    out.export(BASE/info['mesh'])

if __name__=='__main__':
    state=json.loads((BASE/'placement.json').read_text())
    for name in sys.argv[1:] or NAMES:
        raw=trimesh.load_mesh((C/'reference/head_stiffener_stock')/(name+'.stl'))
        finish(name,raw,state,items_for(state['joints']),6.9 if name=='head_yaw_roll' else 6.)
