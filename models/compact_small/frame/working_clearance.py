"""Provide running clearance to the three narrow folded-leg crossings on each side."""
from verify import items_for,mesh_solids,motion_maps
from bridges import ROOT,OUT,read,dump,norm,mesh,cuboid,pp,link_ribbon,finish
import numpy as np
import manifold3d as md
import trimesh
from itertools import product

def elbow_gusset(state,pieces,cut,ranges):
    # Add a short web from the load-bearing fixed pad to the existing elbow.
    # Check this *new* material against everything that traverses its volume.
    joint=state['joints'];name='left_yaw_roll'
    lo=np.array([-29.,37.,107.]);hi=np.array([20.,65.,172.]);roi=cuboid(lo,hi)
    obstacles={}
    for p in pieces:
        if p['name']==name:continue
        bounds=p['raw'].bounds
        if np.any(bounds[1]<lo-110) or np.any(bounds[0]>hi+110):continue
        obstacles[p['name']]=(mesh_solids(p['raw']),p['motion'])
    scans=[{}]
    for n in ['left_hip_roll','left_hip_pitch','left_hip_yaw','left_knee','neck_pitch','right_hip_yaw']:
        dlo,dhi=ranges[n];scans.extend([{n:d} for d in range(dlo,dhi+1,2)])
    seen=set();sweep=[]
    for angles in scans:
        trans=motion_maps(joint,angles)
        for key,(geom,motion) in obstacles.items():
            t=(np.linalg.inv(trans['left_hip_yaw'])@trans[motion])[:3]
            token=(key,tuple(t.round(6).ravel()))
            if token in seen:continue
            seen.add(token);g=geom.transform(t.tolist())
            a,b=np.array(g.bounding_box()).reshape(2,3)
            if np.any(b<lo) or np.any(a>hi):continue
            piece=g^roi
            if piece.volume()>.1:sweep.append(piece)
    union=md.Manifold.batch_boolean(sweep,md.OpType.Add)
    shifts=[(0,0,0),(.4,0,0),(-.4,0,0),(0,.4,0),(0,-.4,0),(0,0,.4),(0,0,-.4)]
    keepout=md.Manifold.batch_boolean([union.translate(k) for k in shifts],md.OpType.Add)
    distal=state['links'][name]['ports'][1]
    normal=np.array(distal['normal']);u=np.array(distal['u'])
    start=np.array(distal['center'])+normal*1.75
    web=link_ribbon([start-2*u,start+24*u,np.array([-8.,52.,163.])],9.0,5.8,1.4)
    return max((cut+(web-keepout)).decompose(),key=lambda x:x.volume())


def final_roll_clearance(subject,state,solids,motions):
    joint=state['joints'];lo,hi=np.array(subject.bounding_box()).reshape(2,3);roi=cuboid(lo-1,hi+1);sweep=[]
    for angle in range(-13,23):
        trans=motion_maps(joint,{'left_hip_roll':angle})
        for part in ['F03_drive_cheek','REF_SM30BL_horn','moving_hardware','moving_port_heads','F02_moving_fork']:
            k='left_hip_pitch/'+part;t=np.linalg.inv(trans['left_hip_yaw'])@trans[motions[k]]
            obstacle=solids[k].transform(t[:3].tolist())
            if obstacle.min_gap(subject,.65)<.65:sweep.append(obstacle^roi)
    solid=md.Manifold.batch_boolean(sweep,md.OpType.Add)
    shifts=[np.array(a)/np.linalg.norm(a)*.6 for a in product((-1,0,1),repeat=3) if any(a)]
    tool=md.Manifold.batch_boolean([solid]+[solid.translate(a.tolist()) for a in shifts],md.OpType.Add)
    return max((subject-tool).decompose(),key=lambda x:x.volume()).simplify(.01)


def main():
    state=read(OUT/'placement.json');j=state['joints'];parts=items_for(j)
    solids={p['name']:mesh_solids(p['raw']) for p in parts}
    motions={p['name']:p['motion'] for p in parts}
    ranges={n:[v[str(sign)]['last_clear_test_deg'] for sign in (-1,1)] for n,v in read(ROOT/'compact/outputs/frame/motion-check.json')['isolated'].items()}
    notes={}
    for side in ('left','right'):
        jo=lambda s:side+'_'+s
        for link,cmd,obstacles in [('yaw_roll','hip_roll',[jo('hip_pitch')+'/'+g for g in ('F03_drive_cheek','REF_SM30BL_horn','moving_hardware','F02_moving_fork','moving_port_heads')]),
                                    ('roll_pitch','hip_pitch',[jo('hip_pitch')+'/'+g for g in ('REF_SM30BL_case','F01_fixed_saddle','rear_plugs','fixed_hardware')]),
                                    ('shin','knee',[jo('thigh')])]:
            name=jo(link);cmd=jo(cmd);s=solids[name];before=s.volume();m=motions[name]
            lo,hi=np.array(s.bounding_box()).reshape((2,3))
            roi=cuboid(lo-.8,hi+.8);sweep=[]
            for deg in range(ranges[cmd][0],ranges[cmd][1]+1):
                maps=motion_maps(j,{cmd:deg})
                for ob in obstacles:
                    rel=np.linalg.inv(maps[m])@maps[motions[ob]]
                    other=solids[ob].transform(rel[:3].tolist())
                    if s.min_gap(other,.48)>.47:continue
                    local=other^roi
                    if local.volume()>.002:sweep.append(local)
            print(name,len(sweep),flush=True)
            if sweep:
                # Offset each occupied contour in six directions. Preserve the
                # full output flange at the subject's own seated motor joint.
                points=[(0,0,0),(.42,0,0),(-.42,0,0),(0,.42,0),(0,-.42,0),(0,0,.42),(0,0,-.42)]
                whole=md.Manifold.batch_boolean(sweep,md.OpType.Add)
                tool=md.Manifold.batch_boolean([whole.translate(p) for p in points],md.OpType.Add)
                cut=s-tool; pieces=cut.decompose();s=max(pieces,key=lambda o:o.volume())
                if sum(abs(o.volume()) for o in pieces)-s.volume()>=5:
                    if name!='left_yaw_roll':raise ValueError(('detached load path',name))
                    s=elbow_gusset(state,ps,cut,ranges)
                if name.endswith('yaw_roll'):
                    ports=[pp(j,q['joint'],q['local_port']) for q in state['links'][name]['ports']]
                    s=max(finish(s,ports).simplify(.008).decompose(),key=lambda x:x.volume())
                if name=='left_yaw_roll':s=final_roll_clearance(s,state,solids,motions)
            m=mesh(s);assert m.is_volume and len(m.split())==1
            v=state['links'][name];m.export(OUT/v['mesh']);v['volume_cm3']=round(m.volume/1000,4)
            notes[name]={'removed_mm3':round(before-s.volume(),3),'original_mm3':round(before,3),'samples':len(sweep)}
            print(name,notes[name],flush=True)
    dump(OUT/'placement.json',state);dump(OUT/'working-clearance.json',notes)
if __name__=='__main__':main()
