from trial import *
def worker(a):
 src,j,p=a
 m=load(src);r=run(m,p,27,1,0,13,None,1,True);r.update(cfg=j,model=src,battery=235)
 return r
if __name__=='__main__':
 rng=np.random.default_rng(985)
 jobs=[]
 for src,prefix in [('trainer','coach'),('balance','free')]:
  cs=[]
  y=read(prefix+'.rank.json')
  for j in range(49):
   v=y[([0,3,0,3,0,2,5] if src=='trainer'else [0,1,2])[j%(7 if src=='trainer'else 3)]]
   p=np.array(v['parameters'])
   p[[21,28,30,31,32]]+=rng.normal(0,[.012,.08,.057,.021,.13])
   p[31]=np.clip(p[31],.02,.10)
   p[[2,3,6,7,12,13,17,19,23,24,27,29]]+=rng.normal(0,[.10,.10,.08,.03,.10,.11,.08,.004,.09,.11,.05,.05])
   cs.append(dict(stand=v['stand'],parameters=p))
   jobs.append((src,prefix+'s:'+str(j),cs[-1]))
  save(prefix+'s.rank.json',cs)
 with Pool(5)as pool:
  out=[]
  for y in pool.imap(worker,jobs,chunksize=1):
   out.append(y);show(y)
   save('try.json',out)
