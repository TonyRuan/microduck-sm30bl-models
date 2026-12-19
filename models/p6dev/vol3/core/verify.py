from optimize import *
import traceback
def dxs(k):
 return [1.68,1.43,1.55] if k=='trunk' else [1.30,1.08,1.18] if k=='rear_tray' else [1.43,1.18,1.29] if k.endswith('yaw_roll')else[1.28,1.09,1.16]
def run(k,dest,i):
 dx=dxs(k)[i]
 fn=(dest/f'check{i}.json') if dest else (here/f'data/{k}_ref{i}.json')
 src=(dest/'cad.stl')if dest else refpath(k); sig=sha(src)
 if fn.exists()and read(fn)['cad_sha256']==sig:return read(fn)
 if dest:r=run(k,None,i)
 m=tm.load(src)
 p=prepare(m,dx,k);n=len(p['cells'])
 c,ee=FE(p).response(np.ones(n))
 out=dict(dx=dx,cases=p['cases'],land_nodes=p['load_counts'],omitted=p['omitted'],cells=n,compliance=c.tolist(),cad_sha256=sig)
 if dest:
  ratio=np.array(r['compliance'])/c
  out.update(relative=ratio,min_ratio=ratio.min(),same_patch_sizes=out['land_nodes']==r['land_nodes'])
  print(dest.name,i,np.round(ratio,4),int(out['same_patch_sizes']),out['omitted'],flush=True)
 put(fn,out);return out
def batch(q,i):
 if not q.is_dir():return
 try:
  spec=read(q/'spec.json')
  if spec['max_interface_err']<.03:run(spec['k'],q,i)
 except Exception as e:traceback.print_exc()
if __name__=='__main__':
 for tag in sys.argv[2:]:
  for q in sorted((here/'trial').glob(tag+'_*'if tag in keys else tag)):
   batch(q,int(sys.argv[1]));gc.collect()
