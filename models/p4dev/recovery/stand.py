from arc import *
def qlegs(k):
 p=ref[0]+.396*(k-ref[1]);a=12.7-p+k
 return np.r_[p,k,a,-6.6,-.3]
def planned(m,z0,k=21,pre=.42,transfer=.55,lift=1.6,hold=1.2):
 # lower feet until contact
 lo,hi=-36,34
 for _ in range(12):
  kk=(lo+hi)/2;d,_,_=pose(m,qlegs(kk))
  if d.qpos[2]>z0:lo=kk
  else:hi=kk
 k0=(lo+hi)/2
 q=qlegs(k0);d,h,c=pose(m,q)
 out=[]
 for e in np.linspace(0.,1.,round(pre*50)):
  out.append(hang(m,qlegs((1-e)*k+e*k0)))
 a=out[-1].copy()
 for e in np.linspace(0.,1.,round(transfer*50)):
  out.append((1-e)*a+e*c)
 for e in np.linspace(0.,1.,round(lift*50)):
  s=e*e*(3-2*e)
  out.append(pose(m,qlegs((1-s)*k0+s*ref[1]))[2])
 return out+[m.key_ctrl[0].copy()]*round(hold*50)
def standup(m,case,r=.228,gap=.016,w=.005,skip=20,k=21,t1=2,t2=3.5,rate=90,show=False,rec=False,**kwargs):
 d=init(m,case)
 old=d.ctrl.copy();seq=[old]*round(t1*50)+[hang(m,qlegs(k))]*round(t2*50)
 z0=.203334-gap-(r-w)*(1-np.cos(skip*DEG))
 seq+=planned(m,z0,k)
 out=[]
 for j,g in enumerate(seq):
  old+=np.clip(g-old,-rate*.02*DEG,rate*.02*DEG)
  z=rollout(m,d,old,keep=rec)
  if rec:out.append(z)
  if show and j%10==9:
   print(j+1,round(angle(d),1),round(d.qpos[2]*1000),round(d.qvel[4],2),np.round(d.qpos[9:14]/DEG,1),contacts(m,d)[:3])
 if rec:return d,np.vstack(out)
 return d
if __name__=='__main__':
 for r in [.216,.228,.238,.248]:
  m=loadP(r=r)
  for case in ('prone','back','ff','fb','stand'):
   d=standup(m,case,r=r)
   print(r,case,describe(m,d),flush=True)
