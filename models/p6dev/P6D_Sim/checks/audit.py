"""Audit P6B qpos trajectories with the shipped P6 seat.xml and production triangle Guard.

Raw hits and ground_near.frame always index sampled rows. At 1 ms source spacing,
the original frame and timestamp are that index multiplied by stride.
"""
from __future__ import annotations
import os
# Limit BLAS pools before importing SciPy. Up to eight audit processes are supported.
for key in ("OMP_NUM_THREADS","OPENBLAS_NUM_THREADS","MKL_NUM_THREADS","VECLIB_MAXIMUM_THREADS","BLIS_NUM_THREADS","NUMEXPR_NUM_THREADS"):
    os.environ[key]="1"
from pathlib import Path
import argparse, json, sys, time, hashlib, tempfile, io
import numpy as np
HERE=Path(__file__).resolve().parent
DEFAULT=next((p for p in HERE.parents if (p/'geom/cadcheck.py').is_file() and (p/'simulation/seat.xml').is_file()),HERE.parent/'P6')
# P6/probe/summary.py. Values refer to signed physical deflection, not XML target angles.
RULES={
    'neck_pitch/F02_moving_fork <> neck_front':(5,-1,55.0249,56.948),
    'left_hip_pitch/F02_moving_fork <> left_thigh':(2,-1,54.0249,54.578),
    'right_hip_pitch/F02_moving_fork <> right_thigh':(12,1,54.0249,54.578),
}
TOL=.002
ARM=21.65
SCHEMA='p6b-seat-v2'
def classify(qpos,hits):
    """Classify every hit separately. Also reproduce old pair-level summary for comparison."""
    n=len(qpos)
    near=[];part_hits={};early={};secondary={};valid={}
    old_bad=np.zeros(n,dtype=bool)
    for pair,ids in hits.items():
        if not ids:continue
        indices=np.asarray(ids,dtype=int)
        if pair not in RULES:
            old_bad[indices]=True
            part_hits[pair]=ids
            continue
        j,sign,start,off=RULES[pair]
        degrees=sign*qpos[indices,7+j]/(np.pi/180.)
        too_soon=degrees<start-TOL
        second=degrees>=off
        accepted=~(too_soon|second)
        if not accepted.all():old_bad[indices]=True
        if too_soon.any():early[pair]=indices[too_soon].tolist()
        if second.any():secondary[pair]=indices[second].tolist()
        if accepted.any():
            valid[pair]=indices[accepted].tolist()
            a=degrees[accepted]
            near.append(dict(pair=pair,count=len(a),angle_min=float(a.min()),angle_max=float(a.max()),
                             max_mm=float((a.max()-start)*(np.pi/180.)*ARM)))
    other={**part_hits}
    for subset in (early,secondary):
        for pair,indices in subset.items():
            other[pair]=sorted(other.get(pair,[])+indices)
    def union(groups):
        return sorted({i for ids in groups.values() for i in ids})
    bad=union(other)
    return dict(contacts=near,seat_hits=valid,nonseat_hits=part_hits,early_hits=early,
                secondary_hits=secondary,other_hits=other,other=len(bad),other_frames=bad,
                nonseat_count=len(union(part_hits)),early_count=len(union(early)),
                secondary_count=len(union(secondary)),seat_count=len(union(valid)),
                summary_py_other=int(old_bad.sum()))
def angle_screen(qpos):
    """All source rows, including frames skipped by a strided mesh check."""
    out={}
    for pair,(j,sign,start,off) in RULES.items():
        a=sign*qpos[:,7+j]/(np.pi/180.)
        out[pair]=dict(axis=j,sign=sign,on_deg=start,threshold_deg=off,
                       max_angle_deg=float(a.max()),max_ms=int(a.argmax()),
                       remaining_deg=float(off-a.max()),at_or_beyond_ms=np.flatnonzero(a>=off).tolist())
    return out
def old_surface_check(qpos,hits):
    """Test the non-pad parent mesh against the same F02, including mixed contacts.

    Original P6 CAD and the probe CAD are stored in the same zero-pose assembly
    frame. Compare the pair in its parent frame, so all upstream poses cancel.
    """
    import fcl
    from scipy.spatial.transform import Rotation
    found={};checked=0
    for pair,ids in hits.items():
        if pair not in RULES or not ids:continue
        j=RULES[pair][0]
        fork,plate=old_parts[pair]
        c=guard.anchors[j]
        rot=Rotation.from_rotvec(qpos[ids,7+j,None]*guard.axes[j]).as_matrix()
        req=fcl.CollisionRequest(num_max_contacts=1,enable_contact=False)
        for i,M in zip(ids,rot):
            plate.setTransform(fcl.Transform(M,c-M@c))
            if fcl.collide(fork,plate,req,fcl.CollisionResult()):
                found.setdefault(pair,[]).append(i)
        checked+=len(ids)
    return dict(confirmed_secondary_hits=found,confirmed_secondary_count=len({i for rows in found.values() for i in rows}),
                crosschecked_seat_pairs=checked,stock_sha256=stock_sha)

def init(p6,exact):
    global guard,old_parts,stock_sha
    sys.path.insert(0,str(p6/'geom'))
    from cadcheck import Guard,make,stl,sha
    guard=Guard(p6/'simulation/seat.xml',exact=exact)
    from accelerate import attach
    attach(guard)
    assert [guard.joints[rule[0]] for rule in RULES.values()]==['neck_pitch','left_hip_pitch','right_hip_pitch']
    old_parts={};stock_sha={}
    for pair,(j,sign,start,off) in RULES.items():
        parent,child=pair.split(' <> ')
        name,pnode,v,f=guard.raw[guard.names.index(parent)]
        assert pnode==guard.parents[j] and guard.node[guard.names.index(child)]==j+1
        stock=p6/'simulation/assets'/f'{child}.stl'
        stock_sha[child]=sha(stock)
        expected=p6/'probe'/f'{child}.json'
        if expected.exists():
            spec=json.loads(expected.read_text())
            if stock_sha[child]!=spec['stock_sha256'] or sha(p6/'probe/cad'/f'{child}.stl')!=spec['cad_sha256']:
                raise ValueError(f'{child}: P6 stock / stop geometry differs from calibration')
        old_parts[pair]=(make(v,f),make(*stl(stock)))
    print(f'Guard {guard.n} meshes  cache={guard.cache}  signature={guard.sig[:16]}',flush=True)
def metadata(src,wait):
    if wait is not None:return round(1000*wait),'cli'
    sidecar=src.with_suffix('.json')
    if sidecar.is_file():
        data=json.loads(sidecar.read_text(encoding='utf-8-sig'))
        if isinstance(data,dict) and 'wait' in data:return round(1000*float(data['wait'])),'json.wait'
    return 2000,'P6 default'
def write_json(dst,data):
    # Keep existing files intact if an audit or serialization fails.
    buf=json.dumps(data,indent=2,ensure_ascii=False,allow_nan=False,default=lambda obj:obj.tolist())+'\n'
    dst.parent.mkdir(exist_ok=True,parents=True)
    with tempfile.NamedTemporaryFile('w',encoding='utf-8',dir=dst.parent,delete=False) as f:
        f.write(buf);temp=Path(f.name)
    temp.replace(dst)
def one(job):
    src,dst,stride,ground,wait=job
    tic=time.monotonic()
    blob=src.read_bytes()
    digest=hashlib.sha256(blob).hexdigest()
    with np.load(io.BytesIO(blob),allow_pickle=False) as z:
        q=np.asarray(z['qpos'],dtype=float)
    if q.ndim!=2 or q.shape[1]!=22 or len(q)==0 or not np.isfinite(q).all():
        raise ValueError(f'{src}: expected a nonempty, finite N x 22 qpos array in metres and radians')
    if ground and np.any(np.linalg.norm(q[:,3:7],axis=1)<1e-8):
        raise ValueError(f'{src}: invalid root quaternion')
    cut,origin=metadata(src,wait)
    if cut<0:raise ValueError(f'{src}: wait must be nonnegative')
    indexes=np.arange(0,len(q),stride)
    rows=q[::stride]
    result=guard.audit(rows,ground=ground)
    result.update(classify(rows,result['hits']))
    result.update(old_surface_check(rows,result['hits']))
    # A physical crossing outside the threshold window must still be exposed.
    result['confirmed_secondary_ms']=sorted({i*stride for ids in result['confirmed_secondary_hits'].values() for i in ids})
    hit=np.zeros(len(rows),bool)
    for ids in result['hits'].values():hit[ids]=True
    assert int(hit.sum())==result['clashes']
    flags=angle_screen(q)
    result.update(schema=SCHEMA,sha256=digest,source_sha256=digest,step_ms=float(stride),
                  stride=stride,source_step_ms=1.,source_count=len(q),ground_checked=ground,
                  index_convention='hits and ground_near.frame use sampled indices. source_ms = index * stride',
                  start_recovery_ms=cut,start_recovery_source=origin,
                  fall_overlap=int(hit[indexes<cut].sum()),recovery_overlap=int(hit[indexes>=cut].sum()),
                  all_overlaps=result['clashes'],ground=result.get('min_ground_mm'),
                  other_ms=indexes[result['other_frames']].tolist(),
                  angle_screen_all_frames=flags,seat_tolerance_deg=TOL,nominal_arm_mm=ARM,
                  secondary_risk_ms=sorted({i for v in flags.values() for i in v['at_or_beyond_ms']}))
    write_json(dst,result)
    print(f"{src.name}  n={len(rows)}/{len(q)}  hits={result['clashes']}  other={result['other']}  "
          f"secondary={result['secondary_count']}  angle_risk={len(result['secondary_risk_ms'])}  "
          f"ground_mm={result['ground']}  {time.monotonic()-tic:.2f}s  -> {dst}",flush=True)
def main():
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument('paths',type=Path,nargs='+',help='one or more trajectory .npz files, or nonrecursive directories')
    a.add_argument('--p6',type=Path,default=DEFAULT,help='P6 directory containing geom/ and simulation/seat.xml')
    a.add_argument('-o','--out-dir',type=Path,help='default: next to each input. duplicate output names are rejected')
    a.add_argument('--stride',type=int,default=1)
    a.add_argument('--no-ground',action='store_true')
    a.add_argument('--exact',action='store_true',help='disable production interval cache')
    a.add_argument('--jobs',type=int,choices=range(1,9),default=1)
    a.add_argument('--wait',type=float,help='seconds to recovery, overrides .json wait or default 2 s')
    args=a.parse_args()
    if args.stride<1:a.error('--stride must be positive')
    if args.wait is not None and (not np.isfinite(args.wait) or args.wait<0):a.error('--wait must be finite and nonnegative')
    p6=args.p6.resolve()
    if not (p6/'simulation/seat.xml').is_file() or not (p6/'geom/cadcheck.py').is_file():
        a.error('P6 geometry not found, pass --p6 /path/to/P6')
    jobs=[];outputs=set()
    for path in args.paths:
        for src in sorted(path.glob('*.npz')) if path.is_dir() else [path]:
            if src.suffix.lower()!='.npz' or not src.is_file():a.error(f'not an npz file: {src}')
            dst=(args.out_dir or src.parent)/(src.stem+'_cad.json')
            if dst.resolve() in outputs:a.error(f'duplicate output {dst}')
            outputs.add(dst.resolve())
            jobs.append((src,dst,args.stride,not args.no_ground,args.wait))
    if not jobs:a.error('no .npz trajectories found')
    if args.jobs==1 or len(jobs)==1:
        init(p6,args.exact)
        for job in jobs:one(job)
    else:
        from concurrent.futures import ProcessPoolExecutor
        from multiprocessing import get_context
        with ProcessPoolExecutor(args.jobs,mp_context=get_context('spawn'),initializer=init,initargs=(p6,args.exact)) as pool:
            list(pool.map(one,jobs))
if __name__=='__main__':main()
