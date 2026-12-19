from links import *
from validate import grids
def trial(k,t,dx):
 f=U/f't{t}/cad/{k}.stl'if t else FDM/f'print/{k}.stl'
 cache=U/f't{t}/bench{k}_{dx}.json';cache.parent.mkdir(exist_ok=True)
 if cache.exists() and read(cache)['sha']==sha(f):return read(cache)
 m=tm.load(f) if t else prior(k)
 sysm=solver.System(k,m,dx)
 rec=dict(sha=sha(f),C=sysm.C,**sysm.spec)
 save(cache,rec);return rec
def check(k,ts):
 a={}
 for q in list(map(int,ts)):
  if not (U/f't{q}/{k}.json').exists():continue
  V=read(U/f't{q}/{k}.json')
  a[q]=dict(v=V['volume'],vr=V['ratio'],test=[],k=k,t=q)
 for dx in grids[k]:
  b=trial(k,0,dx);C=np.array(b['C'])
  for t,row in a.items():
   try:
    j=trial(k,t,dx);assert [b[v]for v in ('load_nodes','clamp_nodes')]==[j[v]for v in ('load_nodes','clamp_nodes')]
    r=eigvalsh(C,np.array(j['C']));row['test'].append(r.tolist());print('ratio',k,t,dx,round(row['vr'],4),r.round(4),flush=True)
   except Exception as e: print('skip',k,t,dx,repr(e),flush=True)
 for t,row in a.items():
  if len(row['test'])==2:row['min_ratio']=np.min(row['test']);save(U/f't{t}/stiff{k}.json',row)
if __name__=='__main__':check(sys.argv[1],sys.argv[2:])
