"""Remove local interference where adjacent independently refitted gussets meet."""
import argparse
import json
from pathlib import Path

import manifold3d as md
import numpy as np
import trimesh

from reinforce_shin import C,OUT,pp,cyl,output_mesh,items_for,mesh_solids,motion_maps
from verify import Checker,true_neutral

def restore_lands(s,ports):
    """Retain the 3.5 mm clamping washer land while clearing its own head."""
    rings=[]
    for p in ports:
        n=p['normal']
        for h in p['holes']:
            rings.append(cyl(h+n*.014,h+n*3.482,3.2)-cyl(h-n,h+n*5,1.70))
    return md.Manifold.batch_boolean([s,*rings],md.OpType.Add)

def run(names,apply=False,touch=False):
    state=json.loads((OUT/'placement.json').read_text());j=state['joints'];ps=items_for(j)
    checker=Checker(j,ps)
    targets=dict(zip(names,range(len(names))))
    ids={i for i,p in enumerate(ps) if p['name'] in targets}
    checker.indices=np.asarray([(a,b) for a,b in checker.indices if a in ids or b in ids])
    lookup={p['name']:p for p in ps}
    system=json.loads((C.parent/'compact/outputs/frame/motion-check.json').read_text())
    poses=[({},'neutral')]
    for key,v in system['isolated'].items():
        lower,upper=[v[i]['last_clear_test_deg'] for i in ('-1','1')]
        poses.extend([({key:d},key+' '+str(d)) for d in range(lower,upper+1) if d])
    rng=np.random.default_rng(3287)
    for amp in [2,4,8,12]:
        for i in range(100):
            q={k:float(rng.uniform(max(v['original_range_deg'][0],-amp),min(v['original_range_deg'][1],amp))) for k,v in j.items()}
            poses.append((q,'mixed '+str(amp)+' #'+str(i)))
    solids={}
    seen=set()
    hitlog=[]
    for q,tag in poses:
        hits=checker.collisions(q)
        if not hits:continue
        maps=motion_maps(j,q)
        for a,b in hits:
            target=a if a in targets and (b not in targets or targets[a]<=targets[b]) else b
            oid=b if a==target else a
            t=np.linalg.inv(maps[lookup[target]['motion']])@maps[lookup[oid]['motion']]
            key=(target,oid,t[:3].round(6).tobytes())
            if key in seen:continue
            seen.add(key)
            for n in (target,oid):
                if n not in solids:solids[n]=mesh_solids(lookup[n]['raw'])
            obj=solids[oid].transform(t[:3])
            geom=solids[target]
            v=(obj^geom).volume()
            if v<.004 and (not touch or (apply and geom.min_gap(obj,.31)>.30)):continue
            hitlog.append([tag,target,oid,round(v,4)])
            if apply:
                r=.58
                cache_key=('expanded',oid)
                if cache_key not in solids:
                    solids[cache_key]=md.Manifold.batch_boolean([solids[oid].translate(d) for d in [(0,0,0),(r,0,0),(-r,0,0),(0,r,0),(0,-r,0),(0,0,r),(0,0,-r)]],md.OpType.Add)
                clip=solids[cache_key].transform(t[:3])
                solids[target]=geom-clip
    print(names,'tested',len(poses),'hits',len(hitlog),'pairs',set((x[1],x[2]) for x in hitlog),flush=True)
    neutral=true_neutral(checker)
    print('initial true neutral',neutral,flush=True)
    if apply:
        for k in {x[1] for x in hitlog}:
            row=state['links'][k];ports=[pp(j,q['joint'],q['local_port']) for q in row['ports']]
            target=max(solids[k].decompose(),key=lambda v:v.volume())
            from keel_windows import close_mesh
            out=close_mesh(restore_lands(target,ports),ports);out.export(OUT/row['mesh'])
            print('revised',k,out.volume,'mm3',flush=True)
    return dict(tested_poses=len(poses),reported_contacts=hitlog,counts_triangle_touches=touch,neutral=neutral)
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--apply',action='store_true');p.add_argument('--touch',action='store_true');p.add_argument('names',nargs='+')
    args=p.parse_args();result=run(args.names,args.apply,args.touch)
    tag=('_'.join(args.names)+'_working_fit.json')
    (OUT/tag).write_text(json.dumps(result,indent=2)+'\n')
