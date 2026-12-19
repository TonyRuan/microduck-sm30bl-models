"""Machine local clearance around the registered mechanism and sampled swept hardware."""
import itertools
import numpy as np
from check import Piece,parts,desc,motion,PLACEMENT,OUT,box,fused,M,trimesh,tri,json
from common import *
from generate import oriented,shell_datum
from mount_tests import PARTS

def expanded_patch(solid,interference,clearance):
    lo,hi=np.array(interference.bounding_box()).reshape(2,3)
    roi=box(lo-clearance*2.2,hi+clearance*2.2)
    clipped=solid^roi
    if clipped.is_empty():return M()
    # Convexification is local to the actual interference island. Preserve the
    # remaining outer panel, its screw bosses, grooves and molded details.
    return clipped.hull().minkowski_sum(M.cube((2*clearance,)*3,True))

def sample_angles(n):
    if n=='mouth':return [2,6,10,14,18,22,26,30]
    if n=='head_roll':return [-25,-20,-15,*range(-11,0),*range(1,12),15,20,25]
    if n=='head_yaw':return [-25,-20,-15,-10,-5,5,10,15,20,25]
    if n.endswith('_ankle'):
        lo,hi=(-55,74) if n=='left_ankle' else (-74,55)
        return sorted(set([*range(lo,hi+1,3),hi,lo])- {0})
    if n.endswith('hip_roll'):return [-15,-13,-10,-5,5,10,15,18,20,22]
    return [-15,-10,-5,5,10,15]

def main():
    skins,allparts=parts()
    obstacles=[r for r in allparts if not r.skin]
    acc={r.name:[] for r in skins}
    counts={}
    mating={}
    for port,skin in PARTS.items():
        p=PLACEMENT['skin_ports'][port];c,n,u,v=[np.array(p[k],float) for k in ('center','normal','u','v')]
        group=p['local_port'].split('-')[0].split('+')[0]
        d=6.45 if group=='moving' else 7.45
        zone=oriented(c,u,v,n,[-d-1.5,-9.0,-.00002],[d+1.5,9.0,3.5])
        mating.setdefault((skin,p['joint']+':'+group),[]).append(zone)
    # The beam lands are nominally coplanar with the shell bosses. Expand the
    # relief at the nearby truss, while preserving the actual clamping annulus.
    for side,sign in [('L',1),('R',-1)]:
        axis=np.array([0.,sign,0.])
        for x,z in [(-64.5,238.),(-41.1,198.1)]:
            center=shell_datum((x,sign*46.,z))
            zone=cyl(center+.00005*axis,center+6.*axis,5.0)
            mating.setdefault(('body_'+side,'rear_tray'),[]).append(zone)
    def add(s,a,k,deg):
        box1,box2=s.box,a.box
        if np.min(np.minimum(box1[1],box2[1])-np.maximum(box1[0],box2[0]))<.0001:return
        common=s.s^a.s
        if common.volume()<.004:return
        for comp in common.decompose():
            if comp.volume()<.003:continue
            # A single full close-contact plane may have a negligible sliver in float STL.
            lo,hi=np.array(comp.bounding_box()).reshape(2,3)
            if np.min(hi-lo)<.015:continue
            cut=expanded_patch(a.s,comp,.70)
            if (s.name,a.name) in mating:
                cut-=fused(mating[s.name,a.name])
            acc[s.name].append(cut)
            key=f'{s.name} / {a.name}'
            counts[key]=counts.get(key,0)+1
    for s in skins:
        for a in obstacles:add(s,a,None,0)
    # Locate the moving bill's contact patch just beyond the requested opening
    # on each fixed cheek. Sweep only that concealed patch with print clearance.
    named={s.name:s for s in skins}
    jaw=named['lower_bill'].s
    for side,probe in [('head_L',31),('head_R',35)]:
        cheek=named[side].s
        matrix=motion(probe,'mouth')
        far=jaw.transform(matrix)
        H=np.eye(4);H[:3]=matrix
        for island in (cheek^far).decompose():
            if island.volume()<.001:continue
            lo,hi=np.array(island.bounding_box()).reshape(2,3)
            local=(far^box(lo-4.,hi+4.)).transform(np.linalg.inv(H)[:3])
            for angle in range(19,31):
                portion=local.transform(motion(angle,'mouth'))
                acc[side].append(portion.minkowski_sum(M.cube((.95,.95,.95),True)))
    # Inside the right jaw cheek, a second near-parallel hinge edge approaches
    # to 0.18 mm without interpenetrating. Clear its own swept arc as well.
    pocket=box(to_world([13.,-43.,112.]),to_world([22.,-36.,124.]))
    for angle in range(19,31):
        portion=jaw.transform(motion(angle,'mouth'))^pocket
        if not portion.is_empty():
            acc['head_R'].append(portion.minkowski_sum(M.cube((1.1,1.1,1.1),True)))
    for k in PLACEMENT['joints']:
        for angle in sample_angles(k):
            T=motion(angle,k)
            H=np.eye(4);H[:3]=T
            inv=np.linalg.inv(H)
            for skin in skins:
                if skin.name in ['face','eye_ring','camera_blank','lamp_blank']:continue
                for a in obstacles:
                    s_move=desc(skin.m,k);a_move=desc(a.m,k)
                    if s_move==a_move:continue
                    R=inv[:3] if s_move else H[:3]
                    corners=trimesh.bounds.corners(a.box)
                    v=corners@R[:,:3].T+R[:,3]
                    if np.min(np.minimum(skin.box[1],v.max(0))-np.maximum(skin.box[0],v.min(0)))<.0001:continue
                    add(skin,Piece(a.name,a.s.transform(R),a.m),k,angle)
    rows=json.loads((OUT/'parts.json').read_text())
    losses={}
    for s,row in zip(skins,rows):
        if not acc[s.name]:continue
        result=s.s-fused(acc[s.name])
        solids=sorted(result.decompose(),key=lambda x:-x.volume())
        mesh=tri(solids[0].simplify(.016))
        # Constrain tessellated mating faces back to their machined datum. A
        # 0.012 mm mesh allowance suppresses digital overlaps on coplanar faces.
        vv=mesh.vertices.copy()
        for port,skinname in PARTS.items():
            if skinname!=s.name:continue
            p=PLACEMENT['skin_ports'][port];c,n,u,v=[np.array(p[k]) for k in ('center','normal','u','v')]
            local=vv-c
            select=(abs(local@n)<.035)&(abs(local@u)<9.5)&(abs(local@v)<9.5)
            vv[select]+=(.012-(local[select]@n))[:,None]*n
        mesh.vertices=np.asarray(vv,dtype=np.float32)
        mesh.merge_vertices()
        mesh.update_faces(np.all(np.diff(np.sort(mesh.faces,axis=1),axis=1)!=0,axis=1))
        mesh.remove_unreferenced_vertices()
        path=OUT/row['mesh']
        mesh.export(path)
        reloaded=trimesh.load_mesh(path)
        assert reloaded.is_volume,row['part']
        losses[s.name]=dict(before_cm3=round(s.s.volume()/1000,3),after_cm3=round(mesh.volume/1000,3),cutout_islands=len(acc[s.name]),discarded_cm3=round(sum(x.volume() for x in solids[1:])/1000,3))
        row.update(volume_cm3=round(mesh.volume/1e3,4),center_mass_mm=mesh.center_mass.tolist(),bounds_mm=mesh.bounds.tolist())
    (OUT/'parts.json').write_text(json.dumps(rows,indent=2)+'\n')
    if losses:
        (OUT/'reliefs.json').write_text(json.dumps(dict(sampled_contact_patch_count=counts,material=losses),indent=2)+'\n')
    print(losses,flush=True)
if __name__=='__main__':
    main()
