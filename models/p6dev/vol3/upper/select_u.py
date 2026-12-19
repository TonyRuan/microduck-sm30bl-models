from benchlinks import *
import shutil
tags=dict(zip(parts,[56,72,63,233,241]))
tags.update(L=153,R=53)
finer=dict(zip(parts,[1.04,.8,1.04,.48,.48]))
def fin():
 for k in parts:
  dx=finer[k];t=tags[k]
  b=trial(k,0,dx); j=trial(k,t,dx)
  assert [b[v]for v in ('load_nodes','clamp_nodes')]==[j[v]for v in ('load_nodes','clamp_nodes')]
  r=eigvalsh(np.array(b['C']),np.array(j['C']))
  save(U/f't{t}/fine{k}.json',dict(dx=dx,ratios=r))
  print('fine',k,r.round(4),flush=True)
def use():
 for k,t in tags.items():
  key=k if len(k)>1 else 'head_'+k
  for b,c in [('cad','cad'),('','print')]:
   f=U/f't{t}'/b/(key+'.stl')
   if f.is_file():shutil.copyfile(f,U/c/f.name)
if __name__=='__main__':
 if len(sys.argv)>1:fin()
 else:use()
