"""Open straight M3 head paths while retaining all registered holding faces."""
import argparse
import numpy as np
import trimesh
import manifold3d as md
from bolt_access import ports,HERE,PROJECT,read,json
from verify import transform_for
REVISIONS=HERE.parents[1]/'revisions'
MODEL=PROJECT/'walking/model/assets'

def pin(radius,h,n,a,b):
    transform=trimesh.geometry.align_vectors([0,0,1],n);transform[:3,3]=h+a*n
    return md.Manifold.cylinder(b-a,radius,radius,64).transform(transform[:3].tolist())

def solid(mesh):
    return md.Manifold(md.Mesh(np.array(mesh.vertices,dtype='f4'),np.array(mesh.faces,dtype='u4')))

def as_mesh(s):
    t=s.to_mesh()
    return trimesh.Trimesh(vertices=t.vert_properties[:,:3],faces=t.tri_verts)

def inspect(name,publish=False,reference=None):
    stock=solid(trimesh.load_mesh(reference or MODEL/(name+'.stl')))
    openings=[];lands=[];entries=[]
    for k,p in ports():
        if k!=name:continue
        n=np.array(p['normal'])
        for i,v in enumerate(p['holes']):
            h=np.array(v);land=pin(3.3,h,n,.01,3.49)
            lands.append(land)
            base=pin(2.85,h,n,5.15,120.)
            blocked=max(0.,(stock^base).volume())
            openings.append(pin(3.05,h,n,3.51,120.0))
            entries.append(dict(name=k,joint=p['joint'],port=p['local_port'],hole=i+1,mm3=round(blocked,4)))
    cut=md.Manifold.batch_boolean(openings,md.OpType.Add)
    raw=stock-cut
    parts=sorted(raw.decompose(),key=lambda q:-q.volume())
    body=parts[0]
    mesh=as_mesh(body)
    losses=[float((stock^land).volume()-(body^land).volume()) for land in lands]
    crossings=[[(j,round((o^l).volume(),3)) for j,l in enumerate(lands) if (o^l).volume()>.001] for o in openings]
    info=dict(name=name,original_volume_mm3=stock.volume(),updated_volume_mm3=body.volume(),removed_percent=(1-body.volume()/stock.volume())*100,
              cut_away_islands_mm3=[s.volume() for s in parts[1:] if s.volume()>.01],bolt_lands_loss_mm3=losses,
              bolt_land_conflicts=crossings,entries=entries,mesh_ok=bool(mesh.is_volume))
    print(name,info['removed_percent'],'islands',info['cut_away_islands_mm3'][:9],'loss',np.round(losses,4),'cross',crossings,mesh.is_volume)
    if publish:
        assert max(losses)<.001 and mesh.is_volume
        (REVISIONS/'print').mkdir(parents=True,exist_ok=True)
        mesh.export(REVISIONS/(name+'.stl'))
        mesh.apply_transform(transform_for('frame',name));mesh.apply_translation(-mesh.bounds[0])
        mesh.export(REVISIONS/'print'/(name+'.stl'))
        loaded=trimesh.load_mesh(REVISIONS/'print'/(name+'.stl'));assert loaded.is_volume and len(loaded.split(only_watertight=False))==1
    return info

if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--publish',action='store_true')
    args=ap.parse_args()
    data=[inspect(n,args.publish) for n in ('head_carrier','head_yaw_roll','head_pitch_yaw')]
    (HERE/'opening_report.json').write_text(json.dumps(data,indent=2)+'\n')
