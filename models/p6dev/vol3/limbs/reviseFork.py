from tune import *
def fork():
 n=keys[2];c=Candidate(n)
 for t in [.036,.023,.016,.011,.007,.005]:
  try:
   r=evaluate(c,t,2)
   if r['min_ratio']<.952:continue
   out=D/'tests'/str(round(t*1000));mm=tm.load(out/'cad'/f'{n}.stl')
   t3=check(c.a,mm,.54)
   r['tests'].append(t3);r['min_ratio']=min(r['min_ratio'],t3['min_ratio'])
   write(out/f'{n}.json',r)
   print('FINAL',n,t,round(r['min_ratio'],4),flush=True)
   if r['relative_mm3']<1 and r['min_ratio']>=.952 and max(x['new_omitted']for x in r['tests'])==0:
    select(n,t);return
  except Exception:traceback.print_exc()
 raise ValueError('unable to choose')
if __name__=='__main__':fork()
