from retune import *
def tryit(j):
 k='back';U=commands[k];V=np.load(D/'initial/back_land.npz')['pick2'][:100] if j%2 else U[:100]
 d=setup(m,k);a,x=step(d,V);assert a[8]<1.e-7
 rng=np.random.default_rng(23451+j)
 branches=[commands[k][routes[k]['turn_start']:routes[k]['rise_start']]for k in ['back','left','fl','right','fb','fr']]
 good=[]
 for i in range(57):
  n=(i*6+j)//2
  b=[0,1,2,3,4,5,6,7,8,9,10,12,14,15,18,20,22,24,25,27,29,30,32,33,35,36,37,39][(n//6)%28]
  v=branches[n%6].copy()
  if i>=28:v[:32]+=np.interp(np.arange(32),[0,10,21,31],[0,1,.6,0])[:,None]*rng.normal(size=(1,15))*np.array([.2,.2,1,1,.35,.5,.6,.1,.1,0,.2,.2,.8,.5,.4])*RAD*.48
  v=np.vstack([np.tile(m.key_ctrl[0],(b,1)),v])
  w=copy.copy(d);z,t=step(w,v);err=np.linalg.norm(fwd(w.qpos[3:7])-[-.936,0,.354])
  if err>.06 or np.linalg.norm(w.qvel)>.14 or z[8]>1.e-7 or t[:,3:].max()>0 or z[2]>9.1:continue
  z2,t=step(w,U[-140:]);e,h,vel,om=metrics(m,w)
  if e>.08 or abs(h-.20333)>.01 or vel>.058 or om>.4 or z2[8]>1.e-6:continue
  good.append((j*100+i,np.vstack([V,v,U[-140:]]),max(t[:,3:].max(0)),z[2]))
  if len(good)>=2:break
 print(j,[(a,len(b),round(float(c),3),round(float(t),3))for a,b,c,t in good],flush=True)
 return good
if __name__=='__main__':
 with Pool(6)as pool:results=pool.map(tryit,range(12))
 np.savez_compressed(here/'back_picks.npz',**{str(a):b for data in results for a,b,c,t in data})
