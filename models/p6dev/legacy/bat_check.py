"""Check nominal P6 tray fit at neutral posture. All distances in mm."""
from pathlib import Path
import sys, itertools, numpy as np, trimesh as tm, manifold3d as md
D=Path(__file__).resolve().parent
K=D.parent
sys.path.insert(0,str(K/'geom'))
from cadcheck import Guard,fcl,make,dump,sha
g=Guard(K/'simulation/balance.xml',exact=True)
paths={p.stem:p for p in sorted((D/'reference').glob('*.stl'))}
mats={k:tm.load(p) for k,p in paths.items()}
main=list(mats)
fixed=['body_L','body_R','trunk','tray_bolts','tray_nuts']
for n in fixed:
    _,i,v,f=g.raw[g.names.index(n)]
    mats[n]=tm.Trimesh(v.copy(),f.copy())
result={'sources':{'reference':{n:sha(p) for n,p in paths.items()},'model':g.hashes,'tray_print':sha(K/'print/rear_tray.stl')}}
result['reference_vs_simulation_max_bound_error_mm']={}
for ref,label in (('rear_tray','rear_tray'),('battery','battery'),('controller','electronics')):
    v=g.raw[g.names.index(label)][2]
    err=float(abs(mats[ref].bounds-[v.min(0),v.max(0)]).max())
    result['reference_vs_simulation_max_bound_error_mm'][ref]=err
    assert err<0.01,(ref,err)
shapes={k:make(np.asarray(t.vertices,float),np.asarray(t.faces,np.int32)) for k,t in mats.items()}
solids={k:md.Manifold(md.Mesh64(np.array(m.vertices,dtype='f8'),np.array(m.faces,dtype='u8'))) for k,m in mats.items()}
for k,m in solids.items():
    assert m.status()==md.Error.NoError,k
def sep(a,b):
    return fcl.distance(shapes[a],shapes[b],fcl.DistanceRequest(),fcl.DistanceResult())
pairs={}
for a,b in itertools.combinations(mats,2):
    if a not in main:continue
    both=solids[a]^solids[b]
    assert both.status()==md.Error.NoError
    pairs[a+'--'+b]={'overlap_mm3':abs(both.volume()),'surface_gap_mm':max(0.,sep(a,b))}
result['assembled_pairs']=pairs
result['slide_out']={}
for n in ('battery','controller','exit'):
    o=shapes[n]
    targets=fixed+['rear_tray']+(['battery'] if n=='controller' else [])
    hits={}
    gap=np.inf
    for i in range(1501):
        o.setTransform(fcl.Transform(np.array([-i/10.,0.,0.])))
        for m in targets:
            if fcl.collide(o,shapes[m],fcl.CollisionRequest(),fcl.CollisionResult()):
                hits.setdefault(m,[]).append(i/10.)
        gap=min(gap,sep(n,'rear_tray'))
    result['slide_out'][n]={'targets':targets,'dx_mm':[0.,-150.],'step_mm':.1,'samples':1501,'hits_at_travel_mm':hits,'tray_gap_mm':max(0.,gap)}
    o.setTransform(fcl.Transform())
result['notes']='Rigid bodies only. Bands and pads absent during insertion. Exit is a wire envelope, not the connector. No joint motion or tolerance stack.'
dump(D/'checks/solid_audit.json',result)
print('Largest overlap',max(pairs.items(),key=lambda p:p[1]['overlap_mm3']))
print('Gaps to trunk',sep('bands','trunk'),sep('rear_tray','trunk'))
print([(n,len(v['hits_at_travel_mm']),v['tray_gap_mm'])for n,v in result['slide_out'].items()])
