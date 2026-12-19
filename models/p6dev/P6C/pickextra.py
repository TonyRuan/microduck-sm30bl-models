from extra import *
def task(inp):
 tag,xs=inp
 dd=build(tag);m,p=plant(A[tag]);scores=[]
 for x in xs:
  d=copy.copy(dd);v=U['swing']+ADJ['normal']+patch(x)
  v=np.clip(v,*m.actuator_ctrlrange.T)
  step(m,p,d,v[36:46])
  if fwd(d.qpos[3:7])[2]>-.07:v[:,8]+=np.interp(np.arange(len(v)),[45,48,52,55],[0,-3.5,-3.5,0])*RAD
  d=copy.copy(dd);z,s,q=step(m,p,d,v[36:110],True);e=q[:,7:]/RAD;g=gravity(s)
  hip=e[:,1].max();risk=(e[:,1]+.34*e[:,0]).max()
  ph=peak(z[:,6]);st=z[:,:4].max();speed=z[:,8].max()
  fail=1 if g[-1,0]>-.8 or abs(g[-1,1])>.25 else 0
  scores.append([fail,hip,risk,ph,st,speed,g[-1,0],g[-1,1],-e[:,7].min(),e[:,8].max(),abs(np.diff(v,axis=0)).max()/RAD])
 return scores
if __name__=='__main__':
 a=np.load('extra.npz');Y=a['ys'];i=np.argsort(Y[:,:,0].mean(1)+.3*Y[:,:,0].max(1))[:16]
 X=a['xs'][i]
 keys='fb2 fb3 fb4 back2 fr0 fr3 left1 left4 right5 fl2'.split()
 with Pool(5)as p:y=np.array(p.map(task,[(k,X)for k in keys])).transpose(1,0,2)
 for idx,b in zip(i,y):
  print(idx,int(b[:,0].sum()),"max",b.max(0)[[1,2,3,4,5,8,9,10]].round(2))
 np.savez('extra_ranks',ys=y,indices=i,keys=keys)
