from base import *
import shutil, hashlib
from scipy.linalg import eigvalsh
def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def combine():
 out=D/'final';out.mkdir(exist_ok=True)
 for sub in 'cad print checks'.split():(out/sub).mkdir(exist_ok=True)
 rows=[]
 for k,t in zip(keys,('D','C','D','C','D')):
  info=read(D/t/f'{k}.json');info['source']=t
  for sub in ['cad','print']:
   file=f'{sub}/{k}.stl'
   assert digest(D/t/file)==info[f'{sub}_sha256']
   shutil.copy2(D/t/file,out/file)
  p=tm.load(out/f'print/{k}.stl')
  m=tm.load(out/f'cad/{k}.stl')
  assert p.is_volume and m.is_volume and p.body_count==m.body_count==1
  assert (p.bounds[0]**2).sum()<1.e-6
  assert np.max(abs(np.asarray(m.center_mass)-info['com_cad_mm']))<1.e-4
  v=read(D/t/f'{k}_slice.json')
  assert v['sha256']==digest(out/f'print/{k}.stl') and not v['skips']
  save(out/f'checks/{k}_slice.json',v)
  euler=[stock(k).euler_number,m.euler_number]
  info['genus_before_after']=[(2-int(v))//2 for v in euler]
  fe={}
  for pitch in (1.6,1.8):
   a,b=[read(D/q/f'{k}_{pitch}.json') for q in ('stock',t)]
   assert a['sha256']==digest(source(k))and b['sha256']==info['cad_sha256']
   ev=eigvalsh(b['stiffness'],a['stiffness'])
   assert np.max(np.abs(ev-b['eigen']))<1.e-8
   fe[pitch]=dict(source=a,modified=b)
  save(out/f'checks/{k}_fea.json',fe)
  info['mode_min']=min(min(l['modified']['modes'])for l in fe.values())
  info['any_min']=min(min(l['modified']['eigen'])for l in fe.values())
  info['new_print_extents']=p.extents
  info['total_g']=v['total_g']
  save(out/f'{k}.json',info)
  print(k,info['mass_g'],info['saved_g'],info['mode_min'],info['any_min'],info['genus_before_after'])
  rows.append(info)
 sums={k:sum(x[k]for x in rows)for k in ['mass_g','saved_g','total_g','old_mass_g']}
 print(sums)
 save(out/'summary.json',dict(**sums,parts={x['key']:x for x in rows}))
if __name__=='__main__':combine()
