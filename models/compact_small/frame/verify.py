"""Detailed fitted assembly collision verification, including actual recessed mount heads."""
import argparse,itertools,sys
from pathlib import Path
import json
import fcl
import numpy as np
import trimesh
import manifold3d as md
from scipy.spatial.transform import Rotation
from layout import ROOT, OUT, read, dump
from bridges import link_specs
sys.path.insert(0,str(ROOT/'work/frame'))
from validate import Checker,motion_maps
BASE=ROOT/'compact_small/outputs'
ID=np.eye(4)
def items_for(j):
    pieces=[];shared={}
    def add(name,motion,path,matrix=ID,module=None):
        raw=trimesh.load_mesh(path)
        raw.apply_transform(matrix)
        v=raw.vertices.mean(0)+(raw.vertices-raw.vertices.mean(0))*.9999999
        model=fcl.BVHModel()
        model.beginModel(len(v),len(raw.faces));model.addSubModel(np.ascontiguousarray(v),np.ascontiguousarray(raw.faces));model.endModel()
        pieces.append(dict(name=name,motion=motion,module=module,obj=fcl.CollisionObject(model),corners=trimesh.bounds.corners(raw.bounds),raw=raw))
    active={k:set() for k in j}
    st=read(OUT/'placement.json')
    for f in st['links'].values():
        for p in f['ports']:active[p['joint']].add(p['local_port'])
    for p in st['skin_ports'].values():active[p['joint']].add(p['local_port'])
    for thigh in read(BASE/'thigh/parts.json'):
        for p in thigh['ports']:active[p['joint']].add(p['port'])
    spec=read(BASE/'joint/joint_parts.json')['parts']
    for n,p in j.items():
        for k,d in spec.items():
            add(n+'/'+k,p[d['group']+'_motion'],BASE/'joint'/d['mesh'],np.array(p['matrix']),n)
        for k,gr in [('fixed_hardware','fixed'),('moving_hardware','moving'),('rear_plugs','fixed')]:
            add(n+'/'+k,p[gr+'_motion'],BASE/'joint'/(k+'.stl'),np.array(p['matrix']),n)
        for po in active[n]:
            stem={'moving':'moving_port_heads','fixed-':'fixed_negative_port_heads','fixed+':'fixed_positive_port_heads'}[po]
            add(n+'/'+stem,p['moving_motion' if po=='moving' else 'fixed_motion'],BASE/'joint'/(stem+'.stl'),np.array(p['matrix']),n)
    for n,p in st['links'].items():add(n,p['motion'],OUT/p['mesh'])
    for p in read(BASE/'thigh/parts.json'):add(p['name'],p['motion'],ROOT/p['mesh'])
    if '--no-skin' not in sys.argv:
        for p in read(BASE/'skin/parts.json'):add('skin/'+p['part'],p['motion'],BASE/'skin'/p['mesh'])
    tray=BASE/'tray/rear_tray.stl'
    if tray.exists():add('rear_tray',None,tray)
    return pieces
def manifold(m):
    s=md.Manifold(md.Mesh(m.vertices.astype('float32'),m.faces.astype('uint32')))
    return s
def mesh_solids(mesh):
    parts=mesh.split(only_watertight=False)
    solids=[]
    for part in parts:
        s=manifold(part)
        if s.status()!=md.Error.NoError:raise ValueError((s.status(),part.is_watertight))
        solids.append(s)
    return md.Manifold.batch_boolean(solids,md.OpType.Add)
def true_neutral(check):
    lo,hi=check.corners.min(1),check.corners.max(1)
    sols={};out={}
    for a,b in check.indices:
        if np.min(np.minimum(hi[a],hi[b])-np.maximum(lo[a],lo[b]))<=.0002:continue
        for i in [a,b]:
            if not i in sols:sols[i]=mesh_solids(check.items[i]['raw'])
        vol=(sols[a]^sols[b]).volume()
        if vol>.008:out[check.items[a]['name']+' | '+check.items[b]['name']]=round(vol,3)
    return out
def run(quick=False,nostatic=False):
    state=read(OUT/'placement.json');j=state['joints'];ps=items_for(j)
    c=Checker(j,ps)
    neutral=true_neutral(c) if not nostatic else {}
    print('NEUTRAL',neutral,flush=True)
    dump(OUT/('neutral-mechanics.json' if '--no-skin' in sys.argv else 'neutral.json'),neutral)
    if quick:return
    # Scan positive & negative rays, other joints held at zero; stop at first geometric contact.
    sweeps={}
    internal=read(BASE/'joint/joint_checks.json')
    sidechecks=internal['sample_3_5mm_link_plates_and_button_heads']
    active={k:set() for k in j}
    ports=[p for d in state['links'].values() for p in d['ports']]+list(state['skin_ports'].values())
    for part in read(BASE/'thigh/parts.json'):
        ports += [dict(joint=p['joint'],local_port=p['port']) for p in part['ports']]
    for p in ports:
        if p['local_port']!='moving':active[p['joint']].add('1' if p['local_port']=='fixed+' else '-1')
    for name,row in j.items():
        ans={}
        for sign,limit in zip((-1,1),row['original_range_deg']):
            first=None
            ix=int(sign*row['drive_sign']>0)
            cap=min([abs(internal['module_sweep'][ix]['last_clear_deg'])]+
                    [abs(sidechecks[side][ix]['last_clear_deg']) for side in active[name]])
            tested_max=min(cap,int(round(abs(limit))))
            for d in range(1,tested_max+1):
                pairs=c.collisions({name:sign*d})
                bad=pairs
                if bad:first=dict(deg=sign*d,pairs=bad);break
            ans[str(sign)]={'last_clear_test_deg':sign*(d-1 if first else d),'first_overlap':first,'module_and_active_pads_cap_deg':cap,'target_range_deg':tested_max}
        sweeps[name]=ans;print(name,ans,flush=True)
    rng=np.random.default_rng(3287)
    mixed={}
    for amp in (2,4,8,12):
        seen=[]
        for i in range(100):
            pose={k:float(rng.uniform(max(0 if k=='mouth' else v['original_range_deg'][0],-amp),min(v['original_range_deg'][1],amp))) for k,v in j.items()}
            pairs=c.collisions(pose)
            if pairs:seen.append(dict(id=i,pairs=pairs))
        mixed[str(amp)]=dict(tested=100,count=len(seen),first_hits=seen[:5]);print('mixed',amp,len(seen),flush=True)
    dump(OUT/('motion-mechanics.json' if '--no-skin' in sys.argv else 'motion-check.json'),dict(parts=len(ps),neutral_positive_volumes_mm3=neutral,isolated=sweeps,
           combined=mixed,combined_sampling='Uniform independent signed coordinates +/- amplitude, clipped to upstream limits; lower bill allowed 0..amplitude because donor bill closes at 0 degrees. Seed 3287.',step_degrees=1,poses=c.counter,max_scanned_degrees=90,
           method='FCL triangles, neutral positive-volume (>0.008 mm3) boolean. Cross-module and free accessory checks only; each internal joint separately swept. No dynamic load, floor or cable loops in this check.'))
if __name__=='__main__':
    run('--quick' in sys.argv,'--nostatic' in sys.argv)
