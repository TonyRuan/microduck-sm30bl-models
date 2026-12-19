"""Remove isolated triangle grazes with sub-millimetre local surface relief."""
import json,sys,hashlib
import numpy as np
import manifold3d as md
import fcl
import trimesh
from reinforce_shin import C,OUT,pp,items_for,motion_maps,mesh_solids,mesh
from keel_windows import close_mesh
from verify import Checker

def make(name):
    st=json.loads((OUT/'placement.json').read_text());j=st['joints'];row=st['links'][name]
    ports=[pp(j,p['joint'],p['local_port']) for p in row['ports']]
    base=json.loads((C.parent/'compact/outputs/frame/motion-check.json').read_text())['isolated']
    nps=items_for(j);c=Checker(j,nps);ids={x['name']:k for k,x in enumerate(nps)};idx=ids[name]
    c.indices=np.asarray([(a,b) for a,b in c.indices if idx in (a,b)])
    scenes=[({},'neutral')]
    for k,v in base.items():
        lo,hi=[v[a]['last_clear_test_deg'] for a in ('-1','1')]
        scenes.extend([({k:d},k+' '+str(d)) for d in range(lo,hi+1) if d])
    rng=np.random.default_rng(3287)
    for amp in (2,4,8,12):
        for i in range(100):
            q={k:float(rng.uniform(max(v['original_range_deg'][0],-amp),min(v['original_range_deg'][1],amp))) for k,v in j.items()}
            scenes.append((q,'mixed '+str(amp)+' #'+str(i)))
    actions=json.loads((C/'outputs/validation/actions.json').read_text())['actions']
    for label,action in actions.items():
        scenes.extend((v['q_deg'],label) for v in action['records'])
    req=fcl.CollisionRequest(num_max_contacts=128,enable_contact=True)
    loc=[];tags={};seen=set()
    for q,tag in scenes:
        pairs=c.collisions(q)
        if not pairs:continue
        maps=motion_maps(j,q);inv=np.linalg.inv(maps[row['motion']])
        for a,b in pairs:
            other=b if a==name else a
            key=(other,(inv@maps[nps[ids[other]]['motion']])[:3].round(5).tobytes())
            if key in seen:continue
            seen.add(key)
            o,n=nps[ids[other]],nps[idx]
            res=fcl.CollisionResult();fcl.collide(n['obj'],o['obj'],req,res)
            pts=[inv[:3,:3]@np.asarray(p.pos)+inv[:3,3] for p in res.contacts]
            if pts:
                loc+=pts;tags.setdefault(other,[]).append(tag)
    if not loc:
        print(name,'PASS',len(scenes),flush=True);return
    # Each contact ball is wider than the angle interpolation gap near individual
    # remaining edge tips. Ordinary load paths around the bolts remain intact.
    loc=np.asarray(loc);cell_ids=np.unique(np.round(loc/.7).astype(int),axis=0,return_inverse=True)[1]
    loc=np.asarray([loc[cell_ids==i].mean(0) for i in np.unique(cell_ids)])
    print(name,'remaining contact points',len(loc),'tags',{k:len(v) for k,v in tags.items()},flush=True)
    for p in ports:
        holes=np.array(p['holes']);ds=np.linalg.norm(loc[:,None]-holes[None,:],axis=2)
        print('nearest land centre',round(ds.min(),2),flush=True)
    s=mesh_solids(nps[idx]['raw']);orig=s.volume()
    balls=[md.Manifold.sphere(1.8,16).translate(x) for x in loc]
    s-=md.Manifold.batch_boolean(balls,md.OpType.Add)
    parts=sorted(s.decompose(),key=lambda x:-x.volume());out=mesh(parts[0]);out.merge_vertices();out.remove_unreferenced_vertices()
    if not out.is_volume:out=close_mesh(parts[0],ports)
    assert abs(orig-out.volume)/orig<.02
    dest=OUT/row['mesh'];out.export(dest);print(name,'removed mm3',orig-out.volume,flush=True)
    (OUT/(name+'_edge_relief.json')).write_text(json.dumps(dict(triangle_hit_tags=tags,centres_mm=loc.tolist(),radius_mm=1.8,volume_mm3=float(out.volume),sha256=hashlib.sha256(dest.read_bytes()).hexdigest()),indent=2)+'\n')
if __name__=='__main__':
    for name in sys.argv[1:]:make(name)
