from domain import *
from scipy.linalg import eigvalsh
import gc
def comparison(k,i):
    dx=([1.68,1.43,1.55] if k=='trunk' else [1.30,1.08,1.18] if k=='rear_tray' else [1.43,1.18,1.29] if k.endswith('yaw_roll')else[1.28,1.09,1.16])[i]
    paths=sorted((D/'trials').glob(k+'_*'))
    if len(sys.argv)>1 and sys.argv[-1].startswith("--only="):paths=[p for p in paths if p.name.split('_')[-1] in sys.argv[-1][7:].split(",")]
    if not paths:return
    for p in [None,*paths]:
        if p is not None and not(p/'cad.stl').exists():continue
        path=(p if p else D)/(f'{k}_{dx}.json')
        m=orig(k) if not p else tm.load(p/'cad.stl')
        sig=hashlib.sha256(np.array(m.triangles,np.float32).tobytes()).hexdigest()
        if path.exists() and json.loads(path.read_text())['mesh_sha256']==sig:
            if not p:ref=json.loads(path.read_text());c0=np.array(ref['compliance'])
            continue
        t=time.time();r=prepare(m,dx,k)
        n=len(r['cells'])
        c,_=FE(r).response(np.ones(n))
        if p is None:c0=c
        out=dict(dx=dx,cases=r['cases'],land_nodes=r['load_counts'],omitted=r['omitted'],cells=n,compliance=c.tolist(),relative=(c0/c).tolist(),min_ratio=float(min(c0/c)),mesh_sha256=sig)
        if p is None:ref=out
        out['same_patch_sizes']=out['land_nodes']==ref['land_nodes']
        print(k,p.name.split('_')[-1] if p else 'BS',dx,n,r['omitted'],np.round(c0/c,3),out['same_patch_sizes'],round(time.time()-t,1),flush=True)
        path.write_text(json.dumps(out,indent=1))
        del r
        gc.collect()
if __name__=='__main__':
    for k in sys.argv[2:]:
        if not k.startswith("--"):comparison(k,int(sys.argv[1]))
