from tune import *
def run(n,t):
 c=Candidate(n)
 try:
  r=evaluate(c,t,2)
  if r['min_ratio']<.951:return
  out=D/'tests'/str(round(t*1000))
  mm=tm.load(out/'cad'/f'{n}.stl')
  t3=check(c.a,mm,1.39 if c.a.k=='shin' else 1.41)
  r['tests'].append(t3);r['min_ratio']=min(r['min_ratio'],t3['min_ratio'])
  write(out/f'{n}.json',r)
  print('FINAL',n,t,round(r['min_ratio'],4),flush=True)
 except Exception:traceback.print_exc()
for n,t in [('left_shin',.39),('right_shin',.39),('left_foot',.62)]:run(n,t)
