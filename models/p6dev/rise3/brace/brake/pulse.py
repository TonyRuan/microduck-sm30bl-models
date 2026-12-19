from initbrake import *
from itertools import product
cache={}
def setup(tag):
 if tag not in cache:
  m,p,d,b=load(tag)
  for i in range(90,141):
   if fwd(d.qpos[3:7])[0]>.274:break
   step(m,p,d,b.step(d,i,U['rise'][i]))
  print('start',tag,i,round(fwd(d.qpos[3:7])[0],2),round(d.qvel[4],2))
  cache[tag]=d,b,i
 d,b,i=cache[tag]
 m,p=plant(read(H/'out/wide_new'/(tag+'.json')))
 return m,p,d,b,i
def shift(u,v):
 y=u.copy();y[2:7]+=v*RAD;y[12:15]-=v[:3]*RAD
 return y
def pulse_test(tag):
 m,p,d,b,i=setup(tag)
 results=[]
 for axis,mag in product(range(5),[-10.,-5.,5.,10.]):
  e=copy.copy(d);c=copy.copy(b);g=[]
  for j in range(40):
   u=c.step(e,j+i,U['rise'][j+i] if j+i<140 else m.key_ctrl[0])
   v=np.eye(5)[axis]*mag*np.interp(j,[0,4,15,24],[.2,1.,1.,0.])
   step(m,p,e,shift(u,v));g.append(fwd(e.qpos[3:7])[0])
  results.append(np.array(g)[[5,12,25,39]])
 return results
if __name__=='__main__':
 with Pool(3)as p:y=np.array(p.map(pulse_test,['back0','prone0','fr1']))
 for i,(axis,mag) in enumerate(product(range(5),[-10.,-5.,5.,10.])):
  print(axis,mag,*[r.round(2) for r in y[:,i]])
