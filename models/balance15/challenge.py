from refine import *
from select_best import params
import ast
def test(job):
 i,v,scenario=job
 shape=ast.literal_eval(v.get('shape','None'))
 s.init(file=path(shape))
 ratio,lag=scenario
 s.m.actuator_forcerange[:]*=ratio
 u=params(v)
 # reserve old constraints on hip yaw (narrower), roll and mouth. New leg and neck windows for new stance only.
 r=s.quick(u+(lag,));r.update(shape=str(shape),id=i,ratio=ratio,lag=lag)
 return r
def jobqueue(a,b):
 f=top.load(a)
 def loss(p):
  i,v=p
  return objective(v)+.01*v['yaw']+.32*max(0,1.605-v['dx'])+.35*abs(v['dy'])+max(0,20-v['sec'])
 q=sorted(enumerate(f),key=loss)[:int(b)]
 return [(i,v,sc)for sc in [(1,0),(.85,0),(1,10),(.9,5),(.75,0)]for i,v in q]
def launch(a,b):
 q=jobqueue(a,b)
 with mp.Pool(8) as w: rows=list(w.imap(test,q))
 s.write('stress_'+a,rows)
 for i in sorted(set(v['id']for v in rows)):
  tests=[v for v in rows if v['id']==i];print(i,tests[0]['shape'],[(round(v['sec'],1),round(v['dx'],2),round(v['dy'],2),round(v['rms'],3),round(v['sat'],2))for v in tests])
if __name__=='__main__':launch(*sys.argv[1:])
