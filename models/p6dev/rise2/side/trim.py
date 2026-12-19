from land import *
seq=np.load('new.npz')['fr']
pool=[26]+[i for i,a in enumerate(jobs)if a['case']=='fr'and i!=26]
states={}
for j in pool:
 a=jobs[j];key=a.get('g',235)
 if key not in models:models[key]=apparatus(a)
 m=models[key];m.geom_friction[m.geom_contype>0,0]=a.get('mu',.75)
 d=setup(m,'fr',a.get('pitch',0),a.get('roll',0));step(m,d,seq[:24],a);states[j]=(m,d,a)
for dx in [-.5,-1,-2,-3,-4,-5,1.,2.,3.,4.,5.]:
 u=seq.copy();u[:,11]+=dx*RAD*np.interp(np.arange(len(u)),[23,28,34,42],[0,1,1,0])
 bad=[]
 for i in pool:
  m,d,a=states[i];m.geom_friction[m.geom_contype>0,0]=a.get('mu',.75)
  w=copy.copy(d);x=step(m,w,u[24:52],a)
  if x[1]>.01:bad.append((i,x[1]));break
 print(dx,bad,flush=True)
 if not bad:
  np.savez('trim.npz',fr=u,right=np.load('new.npz')['right']);break
