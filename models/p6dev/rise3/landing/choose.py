from trainlanding import *
def shortlist(k,n=11,file=None):
 z=np.load(file or k+'_train.npz');X=z['x'];C=z['c'];Y=z['y'];rank=np.argsort(C);kept=[]
 for ix in rank:
  if ix//24 not in [v//24 for v in kept]:kept.append(ix)
  if len(kept)>=n:break
 return [(int(ix),actions(k,X[ix]))for ix in kept]
def screen(job):
 k,ix,u=job
 vals=np.array([run(k,i,u)for i in [23,15,16,18,19,20,21,22,0,6,13,14]])
 h=vals[:,1];b=vals[:,2];s=vals[:,3];ov=vals[:,6];t=vals[:,5];mx=vals[:,0]
 cost=mx.mean()+.5*mx.max()+15*s.max()+120*max(0.,ov.max())
 print(k,ix,'cost',round(cost,1),'h',h.round().astype(int),'b',round(b.max()),'s',round(s.max(),2),'over',round(ov.max(),2),'tok',round(t.max(),3),flush=True)
 return cost,ix,u,vals
def screen_all(k,can):
 rows=[screen((k,ix,u))for ix,u in can]
 C,IX,A,Y=map(np.array,zip(*sorted(rows,key=lambda r:r[0])));np.savez(k+'_rank',c=C,ix=IX,a=A,y=Y)
def ver(job):
 k,i,idx,u=job;a=data(k)[i]
 m,p,d=setupjob(a);z,t,q=step(m,p,d,u,True)
 y=gravity(t)[-1];head=max(np.convolve(z[:,6],np.ones(5)*.2,'valid'));roll=q[:,15]/RAD;yaw=q[:,14]/RAD
 hr=max(roll.max()-11.5,-7.9-roll.min(),yaw.max()-7.9,-9.9-yaw.min())
 st=z[:,:4].max()
 sl=abs(np.diff(u,axis=0)).max()/RAD;speed=z[:,8].max()
 z,t,_=step(m,p,d,U[k][100:])
 check=gravity(t)[-1]
 stage='turn'
 if check[0]>.54:
  z2,t,_=step(m,p,d,U['swing']);ok=gravity(t)[-1];z=np.vstack([z,z2])
  if ok[0]<=-.8 and abs(ok[1])<=.26:
   stage='rise';z2,t,_=step(m,p,d,np.vstack([U['rise'],np.tile(m.key_ctrl[0],(40,1))]));z=np.vstack([z,z2])
   err,h,v,w=metrics(m,d)
   if err<.0872 and abs(h-m.key_qpos[0,2])<.012 and v<.06 and w<.45:stage='stood'
  else:stage='rolled'
 peak=max(np.convolve(z[:,6],np.ones(5)*.2,'valid'))
 res=[k,idx,i,stage,round(head,1),round(peak,1),round(st,2),round(hr,3),round(speed,1),round(sl,2),*np.round(y,3),*np.round(check,3)]
 print(*res,flush=True);return res
def allver(k):
 z=np.load(k+'_rank.npz');cans=list(zip(z['ix'],z['a']))
 with open(k+'_trace.csv','w')as f:
  wr=csv.writer(f)
  for ix,u in cans[:4]+[(-1,U[k][:100])]:
   for i in [23]+list(range(15,23)):
    r=ver((k,i,ix,u));wr.writerow(r);f.flush()
if __name__=='__main__':
 k=sys.argv[1];screen_all(k,shortlist(k,13));allver(k)
