from inspectmesh import *
from scipy.spatial import cKDTree
import hashlib
def read(p):return json.loads(p.read_text())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
tag=D/'trial296'
def summary():
 stats={}
 for s,z in [('L','C'),('R','B')]:
  full=tr.load(tag/'cad'/f'head_{s}.stl')
  orientation=layout(s)[1];pr=tr.load(tag/f'head_{s}.stl').apply_transform(orientation)
  t=read(tag/f'slice{s}.json')
  assert sha(tag/f'head_{s}.stl')==t['sha256'] and not t['skips']
  t0=read(G/f'checks/slicing/head_{s}.json');assert sha(G/f'print/head_{s}.stl')==t0['sha256']
  assert t['settings']==t0['settings']
  err=cKDTree(full.vertices).query(pr.vertices)[0].max()
  b=solid(full);o=solid(src(s));u=solid(tr.load(D/f'undo_{s}.stl'));a=solid(tr.load(D/f'crown_{s}.stl'));f=solid(tr.load(D/f'stock_{s}.stl'));c=solid(tr.load(D/'fixed_L.stl'))if s=='L' else f
  vol=[]
  for old,new in [(o,u),(u,a),(a,f),(f,c)]:
   q=new-old
   vol.append([round(q.volume(),3),round((q^b).volume(),3)])
  runs={}
  for index,loc in [('old',H/'v59'),('A',D/'A'),('U',D/'U'),('B',D/'B'),('model',D/z)]:
   q=np.load(loc/f'field{s}.npz');r=read(loc/f'trace{s}.json')
   assert len(q['rho'])==51 and q['rho'][-1].shape==q['fixed'].shape
   runs[index]=dict(total=len(q['fixed']),free=int((~q['fixed']).sum()),design_percent=round(100*(~q['fixed']).mean(),4),objective=r['trace'][-1][2],target=float(q['rho'][-1].sum()),fd=r['fd_rel_error'])
  prior=np.load(D/f'{s}.npz')
  runs['old']['work']=int((prior['work']&~prior['fixed']).sum())
  h=np.load(tag/f'cut{s}.npz')['cut']
  assert (q['fixed']&h).sum()==0
  ratio=np.stack([np.array(read(D/f'baseline/test{s}_{dx}.json')['q'])/read(tag/f'test{s}_{dx}.json')['q'] for dx in ['1.0','0.8']])
  info=read(tag/f'info{s}.json')
  stats[s]=dict(solved=runs,restored_retained=vol,new_sha=sha(tag/f'head_{s}.stl'),old_g=t0['mass'],new_g=t['mass'],n_windows=len(info['choices']),min_gap=info['min_pair_mm'],max_error=err,min_ratio=ratio.min(),max_ratio=ratio.max(),cases=ratio.tolist(),cuts=int(h.sum()))
 print(json.dumps(stats,indent=1))
 (D/'numbers.json').write_text(json.dumps(stats,indent=1))
if __name__=='__main__':summary()
