"""Cut positive-volume rubs locally from routed bridges. Preserve planar mounting seats.
Runs immediately after bridges.py; all tooling is derived from packaged physical meshes.
"""
from pathlib import Path
import itertools,sys
import numpy as np
import manifold3d as md
import trimesh
from layout import read,dump,OUT,ROOT
from bridges import mesh,pbox,pp
from verify import mesh_solids,motion_maps,items_for,ID
def main():
    st=read(OUT/'placement.json'); j=st['joints']
    pieces=items_for(j)
    subjects={name:mesh_solids(trimesh.load_mesh(OUT/v['mesh'])) for name,v in st['links'].items()}
    protected={name:md.Manifold.batch_boolean([pbox(pp(j,r['joint'],r['local_port'])) for r in d['ports']],md.OpType.Add)
               for name,d in st['links'].items()}
    obs={}
    for p in pieces:
        if p['name'].startswith('skin/'):continue
        obs[p['name']]=[mesh_solids(p['raw']),p['motion']]
    init={k:g.volume() for k,g in subjects.items()}
    log={k:[] for k in subjects}
    # Millimetre-scale sampling around zero to remove accidental material at bends
    # and leave room for free movement inside the route planner's voxel precision.
    scans=[({},'neutral')]
    for k in j:
        scans.extend([({k:d},k+' '+str(d)) for d in (-8,-4,4,8) if j[k]['original_range_deg'][0]<=d<=j[k]['original_range_deg'][1]])
    allowed_shift=np.array([[.4,0,0],[-.4,0,0],[0,.4,0],[0,-.4,0],[0,0,.4],[0,0,-.4]])
    for q,tag in scans:
        maps=motion_maps(j,q)
        for name,d in st['links'].items():
            target=subjects[name]
            for oid,(s,mo) in obs.items():
                if name==oid or (q and mo==d['motion']):continue
                # Cut a pair of routing intersections on only one of their links.
                if oid in subjects:
                    if name=='trunk' and oid.endswith('yaw_roll'):pass
                    elif oid=='trunk' and name.endswith('yaw_roll'):continue
                    elif name<oid:continue
                    s=subjects[oid]
                t=np.linalg.inv(maps[d['motion']])@maps[mo]
                if q and np.allclose(t,ID,atol=1e-10):continue
                s=s.transform(t[:3].tolist())
                loA,hiA=np.array(target.bounding_box()).reshape(2,3);loB,hiB=np.array(s.bounding_box()).reshape(2,3)
                if np.min(np.minimum(hiA,hiB)-np.maximum(loA,loB))<.0002:continue
                common=(s^target).volume()
                if common<.006:continue
                pband=(target^protected[name]^s).volume()
                if pband>12:
                    print('seat relief',tag,name,oid,round(pband,3),flush=True)
                # Allow clearance only away from pad bearing surfaces. The two
                # parts retain nominal plane contact at their registered faces.
                expanded=md.Manifold.batch_boolean([s.translate(a.tolist()) for a in allowed_shift],md.OpType.Add)
                cutter=s+(expanded-protected[name]); candidate=target-cutter
                components=candidate.decompose()
                if not components:raise ValueError(name+' consumed by relief')
                candidate=max(components,key=lambda x:x.volume())
                loss=target.volume()-candidate.volume()
                if sum(c.volume() for c in components)-candidate.volume()>2 or loss>init[name]*.12:
                    print('oversize relief skipped',tag,name,oid,round(loss),flush=True)
                    continue
                target=candidate
                log[name].append([tag,oid,round(common,3),round(loss,3)])
            subjects[name]=target
    for name,d in st['links'].items():
        m=mesh(subjects[name]);assert m.is_volume and len(m.split())==1,name
        m.export(OUT/d['mesh']);d['volume_cm3']=round(m.volume/1000,4)
        print(name, 'removed %',round(100*(1-m.volume/init[name]),3),'by',len(log[name]),flush=True)
    dump(OUT/'placement.json',st);dump(OUT/'fit-reliefs.json',log)
if __name__=='__main__':main()
