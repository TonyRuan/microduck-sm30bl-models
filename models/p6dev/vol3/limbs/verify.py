"""Repeat binary FE solves on independent grids after CAD extraction."""
from contour import *
import shutil,traceback
def memo(a,m,h):
 key=hashlib.sha256(m.export(file_type='stl')+str(h).encode()).hexdigest()
 file=D/'fea'/a.name/(key[:20]+'.json')
 if file.exists():raw=read(file);return np.array(raw['C']),raw['bc'],raw['omitted']
 C,bc,omit=calc(a,m,h)
 write(file,dict(C=C,bc=bc,omitted=omit,key=key,h=h))
 return C,bc,omit
def check(a,cad,h):
 raw=cad.copy().apply_transform(a.mat)
 v,bc,om=memo(a,a.old,h)
 c,b,w=memo(a,raw,h)
 assert bc==b,(a.name,h,bc,b)
 ratio=np.diag(v)/np.diag(c)
 extra=None
 if a.joint:extra=1/eigvalsh(c,v)
 if a.k=='foot':
  t=np.zeros((12,5))
  t[[4,5],0]=.5;t[[0,1],1]=.5;t[[2,3],2]=[.5,-.5];t[[8,11],3]=[.5,-.5];t[[7,10],4]=[.5,-.5]
  extra=np.diag(t.T@v@t)/np.diag(t.T@c@t)
 minimum=min(ratio.min(),min(extra) if extra is not None else 1e6)
 print('  GRID',a.name,h,round(minimum,5),'omitted',om,w,flush=True)
 return dict(min_ratio=minimum,individual=ratio,extra=extra,dx=h,old_omitted=om,new_omitted=w,bc_hash=b)
def evaluate(c,t,levels):
 mm,pr,info=c.trial(t)
 a=c.a;name=a.name
 print('TRY',name,t,round(info['relative_mm3'],4),round(info['new_mm3'],2),len(info['cuts_mm3']),flush=True)
 out=D/'tests'/str(round(t*1000))
 for label,m in [('cad',mm),('print',pr)]:
  (out/label).mkdir(exist_ok=True,parents=True)
  m.export(out/label/f'{name}.stl')
 tests=[]
 for h in dxs[a.k][:levels]:
  tests.append(check(a,mm,h))
  if tests[-1]['min_ratio']<.951:break
 info.update(tests=tests,min_ratio=min(j['min_ratio']for j in tests) if tests else 0)
 write(out/(name+'.json'),info)
 return info
def select(n,t):
 out=D/'tests'/str(round(t*1000))
 info=read(out/f'{n}.json')
 for label in ['cad','print']:
  (D/label).mkdir(exist_ok=True)
  shutil.copyfile(out/label/(n+'.stl'),D/label/(n+'.stl'))
 write(D/'selected'/f'{n}.json',info)
 print('selected',n,t,round(info['relative_mm3'],4),round(info['min_ratio'],5),flush=True)
def iterate(n,ts=None):
 c=Candidate(n);a=c.a
 if not ts:ts={1:[.28,.205,.145,.1,.07],2:[.28,.2,.12,.085,.05],3:[.24,.16,.09,.05],4:[.235,.18,.115,.075],'shin':[.23,.155,.092,.063,.042],'thigh':[.25,.175,.12,.078,.04],'foot':[.21,.15,.095,.057]}[a.k]
 rows=[]
 for t in ts:
  try:
   info=evaluate(c,t,2)
   rows.append(info)
   if info['min_ratio']>=.951 and not any(v['new_omitted'] for v in info['tests']):break
  except Exception as e:traceback.print_exc()
 if rows:
  candidate=max(rows,key=lambda z:z['min_ratio'])
  select(n,candidate['threshold'])
if __name__=='__main__':
 for n in sys.argv[1:]:
  try:iterate(n)
  except Exception:traceback.print_exc()
