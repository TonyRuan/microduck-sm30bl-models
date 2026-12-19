"""Compact printable skins. Original visible triangles retained; refit is carried out in mm."""
import json
from pathlib import Path
import numpy as np
import sys
from scipy.spatial import ConvexHull
from common import *

PORT=PLACEMENT['skin_ports']
sys.path.insert(0,str(ROOT/'compact_small/frame'))
from layout import boxes
OUT.mkdir(parents=True,exist_ok=True)

def shell_datum(value):
    """Positions measured on the 1.80-scale shell, in its registered neutral frame."""
    return np.asarray(value)*S/1.80

def oriented(c,u,v,n,lo,hi):
    mat=np.column_stack((u,v,n,c))
    return box(lo,hi).transform(mat)

def shell_mount(body,port):
    """Four recessed screw paths, locally tubular, with a 3.5 mm flat mounting land."""
    p=PORT[port]
    c,n,u,v=[np.array(p[k],float) for k in ('center','normal','u','v')]
    h=np.asarray(p['holes'])
    du=abs((h[0]-c)@u)+3.15; dv=abs((h[0]-c)@v)+3.15
    land=oriented(c,u,v,n,[-du,-dv,0],[du,dv,3.5])
    inserts=[body,land]; cuts=[]
    for pt in h:
        hits=body.ray_cast(pt,pt+n*100)
        distance=max([(np.asarray(hit.position)-pt)@n for hit in hits],default=0)
        if distance<1:
            print('no surface for',port,pt)
        end=max(3.51,distance-.45)
        inserts.append(cyl(pt,pt+n*end,4.65))
        cuts.extend([cyl(pt-n,pt+n*115,1.7),cyl(pt+n*3.5,pt+n*116,3.15)])
    return fused(inserts)-fused(cuts)

@lru_cache(None)
def package_boxes(group):
    jointNames={'torso':['neck_pitch','left_hip_yaw','right_hip_yaw','left_hip_roll','right_hip_roll'],
                'head':['head_pitch','head_yaw','head_roll','mouth'],
                'left_foot':['left_ankle','left_knee'],'right_foot':['right_ankle','right_knee']}
    keys=jointNames[group]
    rows=[]
    for name in keys:
        j=PLACEMENT['joints'][name]; T=np.array(j['matrix'])
        for lo,hi in boxes:
            rows.append(box(lo-.75,hi+.75).transform(T[:3]))
    return fused(rows)

def join_to_side(body,p,vector,r):
    p=np.array(p,float);d=np.array(vector,float)
    # A front insert sometimes lines up with the donor trim opening. In that
    # case aim its web slightly up/down the sidewall, keeping the insert true.
    for tilt in ([0,0,0],[0,0,.15],[0,0,-.15],[-.15,0,0],[-.2,0,.18],[-.2,0,-.18]):
        aim=d+tilt
        aim/=np.linalg.norm(aim)
        hits=body.ray_cast(p,p+160*aim)
        if len(hits)>=2:break
    else:raise RuntimeError(('no wall for insert web',p,vector))
    # Make rib land just inside the wall; its cap is clipped flush to the silhouette below.
    point=np.array(hits[0].position)+.9*aim
    return cyl(p,point,r)

def head_parts():
    core=contained_core(['top_head_shell','bottom_head_shell','face_part','soft_mouth_top','eye','prt0001'],2.1)
    # Upper donor wall is already 1.5 mm before scaling. Preserve its exact curved
    # sheet and through vents; a global convex inner offset would pierce this crown.
    top=keep_edge(src('top_head_shell'),core)+src('top_head_shell').trim_by_plane((0,0,1),126.0)
    # Preserve an attachment strip on the fixed upper bill.
    low=keep_edge(src('bottom_head_shell'),contained_core(['bottom_head_shell'],2.05),box((49,-52,104),(92,51,112)))
    # Fuse the official upper elastic pad to its structural lip with a 0.12 mm native lap.
    low+=src('soft_mouth_top').translate((0,0,.12))
    crown=world(top+low)
    # Separate halves by 0.36mm; hidden bridges join the original crown and liner.
    # Their external faces cannot escape the original model's convex envelope.
    safe=world(contained_core(['top_head_shell','bottom_head_shell'],.45))
    bridges=[]
    for sign in (-1,1):
        for xx in (-9,3):
            for zz in (110.4,112.5):
                p=to_world([xx,sign*28,zz])
                hits=crown.ray_cast(p,p+[0,sign*60,0])
                if not hits:continue
                end=np.array(hits[-1].position)-[0,sign*1.1,0]
                bridges.append(rod(end-[0,0,4],end+[0,0,4],2.2))
    crown += (fused(bridges)^safe)
    # Depressed duct gives the roll/yaw carriers more turning clearance underneath.
    # Clear actual mechanisms after adding the mounting features.
    chunks=[]
    for side,sign,mport in [('R',-1,'head_a'),('L',1,'head_b')]:
        boundary=-.18+sign*.18
        half=main_component(crown.trim_by_plane((0,sign,0),sign*boundary))
        half=shell_mount(half,mport)
        # Front service panel screws are inserted from +X. The boss opens at x=81.25 native.
        pieces=[half];drills=[]
        for z in (124.5,139.0):
            p=to_world((81.25,sign*31.,z))
            b=p- [6.6,0,0]
            pieces.append(cyl(b,p,4.2))
            pieces.append(join_to_side(half,b+[2,0,0],(0,sign,0),3.2)^safe)
            drills.append(cyl(p-[5.4,0,0],p+[.2,0,0],2.0))
        result=(fused(pieces)-fused(drills)).trim_by_plane((0,sign,0),sign*boundary)
        chunks.append((f'head_{side}',result,'head_roll',[.90,.90,.84],['top_head_shell','bottom_head_shell']))

    face=world(main_component(src('face_part').trim_by_plane((1,0,0),81.25)))
    # Use front bezels from the original meshes; leave service access behind them.
    for y,z in [(a*31,b) for a in (-1,1) for b in (124.5,139)]:
        p=to_world([83.4,y,z])
        face-=cyl(p-[8,0,0],p+[2,0,0],1.7)
    eye=world(main_component(src('eye').trim_by_plane((1,0,0),83.07)))
    center=np.array([-.1,131.43])
    ring=cyl((84.05,*center),(84.7,*center),9.15)-cyl((83.9,*center),(84.8,*center),7.55)
    eye=(eye+world(ring)).translate((.13,0,0))
    lens=world(main_component(src('prt0001').trim_by_plane((1,0,0),84.8)))
    flash=world(src('flash_lens'))
    chunks += [('face',face,'head_roll',[.30,.33,.31],['face_part']),('eye_ring',eye,'head_roll',[.98,.67,.12],['eye']),
               ('camera_blank',lens,'head_roll',[.09,.12,.14],['prt0001']),('lamp_blank',flash,'head_roll',[.70,.82,.79],['flash_lens'])]
    # Relieve the concealed inner cheeks for the swept fork-to-jaw stiffeners.
    # The soft lip at the extreme front is recessed 0.9 mm at the mating corner.
    ctr=np.array(PLACEMENT['joints']['mouth']['center'])
    rib_space=beak_ribs(3.15)
    swept=fused([rib_space.translate(-ctr).rotate((0,a,0)).translate(ctr) for a in range(0,32,2)])
    tip=box(shell_datum((152.55,-100,383.55)),shell_datum((160,100,385.75)))
    return [(n,s-swept-tip if n.startswith('head_') else s,m,c,d) for n,s,m,c,d in chunks]

def trunk():
    names=['left_shell','right_shell']; core=contained_core(names,2.1)
    results=[]
    for side,n,mport in [('L',names[0],'torso_left'),('R',names[1],'torso_right')]:
        raw=src(n)
        shaped=keep_edge(raw,core)
        shaped+=raw.trim_by_plane((0,0,1),35.0)+raw.trim_by_plane((1,0,0),15.0)
        shell=world(shaped)
        sign=1 if side=='L' else -1
        shell=main_component(shell.trim_by_plane((0,sign,0),.18))
        mounted=shell_mount(shell,mport)
        # Rear accessory bosses reuse the original side-hole locations. Two slim
        # ribs route a tray load back to each hip-side mount instead of flexing
        # the unreinforced cosmetic wall.
        outer=world(contained_core(names,-.10))
        d=np.array([0,sign,0])
        pc=np.array(PORT[mport]['center'])
        for x,z,delta in [(-64.5,238.0,4.5),(-41.1,198.1,-4.5)]:
            seat=shell_datum([x,sign*46.,z])
            feature=cyl(seat,seat+d*12,8)^outer
            port_n=np.array(PORT[mport]['normal'])
            end=pc+port_n*2.+d*5.+[0,0,delta]
            bend=np.array([end[0],sign*shell_datum(53.4),end[2]])
            web=fused([rod(seat+d*5.0,bend,2.4),rod(bend,end,2.4)])^outer
            mounted+=feature+web
            mounted-=cyl(seat-d,seat+d*20,1.7)+cyl(seat+d*6.,seat+d*21,3.3)
        pp=PORT[mport]
        nport,uu,vv=[np.array(pp[k]) for k in ('normal','u','v')]
        # Re-face the inner mounting land after adding ribs, then re-drill its
        # four holes. In particular no full-width rib crosses a screw path.
        mounted-=oriented(pc,uu,vv,nport,[-9.3,-9.3,-10],[9.3,9.3,-.00001])
        for h in map(np.array,pp['holes']):
            mounted-=cyl(h-.3*nport,h+60*nport,1.7)+cyl(h+3.5*nport,h+61*nport,3.15)
        results.append(('body_'+side,mounted,None,[.74,.79,.73],[n]))
    return results

def beak_ribs(radius):
    p=PORT['beak']
    c,n,u,v=[np.array(p[k],float) for k in ('center','normal','u','v')]
    # The outboard journal end of the fork points along +Y on both configurations.
    out=np.array([0,1,0])
    inside=np.dot(n,c)+.10
    return fused([rod(start,end,radius) for start,end in [
        (c+1.8*n+5*out-5*u,shell_datum((77.0,77.6,389.5))),
        (c+1.8*n+5*out+4*u,shell_datum((74.0,77.7,392.5)))]]).trim_by_plane(n,inside)

def jaw_parts():
    rigid=src('jaw')
    # Keep the donor side cheeks at their original 2.6–2.8 mm scaled thickness.
    # Thin only the solid soft insert, retaining its upper contact skin and perimeter.
    soft=keep_edge(src('jaw_soft'),contained_core(['jaw_soft'],2.05))
    shell=main_component(rigid+soft.translate((0,0,-.15)))
    jaw=world(shell)
    p=PORT['beak']
    c,n,u,v=[np.array(p[k],float) for k in ('center','normal','u','v')]
    pad=oriented(c,u,v,n,[-8.2,-9.6,0],[8.2,9.6,3.5])
    # Lateral pocket wall in donor cheek accepts two short webs from the clevis.
    jaw=fused([jaw,pad,beak_ribs(2.2)])
    for pt in map(np.array,p['holes']):
        jaw-=cyl(pt-n,pt+n*130,1.7)
        jaw-=cyl(pt+n*3.5,pt+n*131,3.15)
    return [('lower_bill',jaw,'mouth',[.97,.57,.105],['jaw','jaw_soft'])]

def foot(side):
    sole=f'sole_{side}__insert_molding'; shoe='foot_'+side
    upper=f'ankle_{side}'
    outsole=world(main_component((src(sole)+src(shoe))-contained_core([sole,shoe],2.4))+src(shoe).trim_by_plane((0,0,1),-94.25))
    # Retain outer ankle cheeks; swept-clearance check will trim the module orbit.
    cheek0=world(keep_edge(src(upper),contained_core([upper],2.35)))
    signed=1 if side=='left' else -1
    cheek=cheek0.trim_by_plane((0,signed,0),shell_datum(124.0))
    # A true planar tread establishes the same floor height on both feet.
    section=outsole.slice(5.0)
    paths=section.to_polygons(); raw=max(paths,key=len)
    points=raw[ConvexHull(raw).vertices]
    tread=mf.CrossSection([points]).extrude(5.5)
    body=fused([outsole,cheek,tread])
    body-=package_boxes(side+'_foot')
    body=main_component(body)
    return (side+'_foot',shell_mount(body,side+'_foot').trim_by_plane((0,0,1),0),side+'_ankle',[.96,.62,.105],[shoe,sole,upper])

def export(items):
    rows=[]
    for n,s,m,c,donors in items:
        decomp=sorted(s.decompose(),key=lambda o:o.volume(),reverse=True)
        comps=[round(o.volume(),1) for o in decomp if o.volume()>.05]
        print(n,'components',comps[:8],flush=True)
        if len(comps)>1 and comps[1]>40:
            raise RuntimeError(('multiple large components',n,comps))
        s=decomp[0].simplify(.012)
        geom=tri(s)
        if geom.volume<=0:raise ValueError(f'{n} empty')
        # Merge STL-quantized coincident vertices and drop only zero-area index triples.
        geom.vertices=np.asarray(geom.vertices,dtype=np.float32)
        geom.merge_vertices()
        geom.update_faces(np.all(np.diff(np.sort(geom.faces,axis=1),axis=1)!=0,axis=1))
        geom.remove_unreferenced_vertices()
        path=OUT/(n+'.stl');geom.export(path)
        assert trimesh.load_mesh(path).is_volume,n
        rows.append(dict(part=n,mesh=path.name,motion=m,color=c,donors=donors,volume_cm3=round(geom.volume/1e3,4),center_mass_mm=geom.center_mass.tolist(),bounds_mm=geom.bounds.tolist()))
    (OUT/'parts.json').write_text(json.dumps(rows,indent=2)+'\n')

if __name__=='__main__':
    export([*head_parts(),*trunk(),*jaw_parts(),foot('left'),foot('right')])
