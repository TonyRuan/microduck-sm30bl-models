from screen import *
def alter(q,c):
 a=q.copy();t=np.arange(len(a))
 k,j,l,w=c
 a[:,3]+=k*RAD*np.interp(t,[26,31,34,39],[0,1,1,0])
 a[:,2]+=j*RAD*np.interp(t,[26,31,34,39],[0,1,1,0])
 a[:,0]+=l*RAD*np.interp(t,[26,31,34,39],[0,1,1,0])
 a[:,8]+=w*RAD*np.interp(t,[43,56,67,76],[0,1,1,0])
 return a
def fit(ids,tag,n=42):
 rng=np.random.default_rng(761);best=1e6;xs=[];init()
 q=np.load(tag+'.npy');start=[]
 for i in ids:
  m,d,p=candidates(i);run(m,d,p,q[:26]);start.append((m,d,p))
 for k in range(n):
  if k<6:x=np.array([[3,0,0,0],[5,0,0,0],[0,-3,0,0],[0,0,2,0],[2,-1.5,1.,0],[1,0,0,0]][k])
  elif k<24:x=rng.normal(size=4)*[1.7,1.4,.8,1.5]+[2.5,-.4,.8,0]
  else:x=xs[rng.integers(4)][1]+rng.normal(size=4)*[.6,.5,.3,.4]
  u=alter(q,x);v=0;A=[]
  for m,d,p in start:
   h=copy.copy(d);o,t,z=run(m,h,p,u[26:97])
   r=score(h,o,t,z);at=z[190,7:11]/RAD;gx=fwd(h.qpos[3:7])[0]
   de=at[2]-at[3]
   v+=max(0,de-84)*2+max(0,gx+.86)*150+max(0,o[2]-7.61)*3+o[8]*2+r['cad']*4+ r['head5']*.013
   A.append([gx,de,o[2],o[8],r['cad']])
   if v>100:break
  xs.append((v,x));xs.sort(key=lambda j:j[0])
  if v<best:
   best=v;print(tag,k,np.round(x,2),np.round(A,2),flush=True)
   np.save('k'+tag,u)
if __name__=='__main__':
 for t in sys.argv[1:]:fit(groups[int(t[-1])],t)
