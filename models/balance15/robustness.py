import extras as x
from scan import *
def run():
 x.begin();jobs=[];p=x.r.p
 for dt,f,g,h in itertools.product([.32,.33,.34,.35],[.04,.026,.055],[.22,.38,.48],[.025,.036,.044,.056]):
  v=p.copy();v[0]=dt;v[5]=f;v[4]=g;v[19]=h
  jobs.append((len(jobs),1,5,2,v))
 with mp.Pool(9,initializer=x.begin)as w:
  data=list(w.imap(x.forward,jobs))
  best=[v['id']for v in data if v['sec']==20 and v['dx']>1.33 and v['sat']<8 and abs(v['dy'])<.25]
  print(len(best),flush=True)
  new=[(i,r,t,2,jobs[i][4])for i in best for r,t in [(1,10),(1,0),(.85,0),(.9,5)]]
  data+=list(w.imap(x.forward,new));write('recovery',data)
  for i in best:
   a=[v for v in data if v['id']==i];print(i,' '.join('%.1f %.2f %+.2f %.3f %.2f'%(v['sec'],v['dx'],v['dy'],v['rms'],v['sat'])for v in a))
if __name__=='__main__':run()
