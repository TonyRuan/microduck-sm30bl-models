from evol import *
import evol
def rankone(job):
 i,x=job;row=evol.items[i];m,p,d=restore(row)
 v=U['swing']+correction(x)
 z,s,q=step(m,p,d,v[38:109],True)
 g=gravity(s);e=q[:,7:]/RAD;roll=e[:,1];yaw=e[:,0];pitch=e[:,2];peakroll=roll[pitch>32].max(initial=0)
 prox=np.max(np.minimum(roll-(13.4-.27*yaw.clip(0,7)),(pitch-30)*.4))
 return [int(g[-1,0]>-.85),peak(z[:,6]),peakroll,prox,z[:,:4].max(),z[:,8].max(),e[:,7].min(),e[:,8].max(),g[-1,0],g[42,0],g[42,1],max(np.abs(np.diff(v,axis=0)).ravel())/RAD]
if __name__=='__main__':
 data=np.load('evol.npz');a=data['ys'];r=a[:,:,0].mean(1)+.25*a[:,:,0].max(1)+np.linalg.norm(data['xs'],axis=1)*.55
 indices=[0]+list(np.argsort(r)[:10]);n=0
 ID=[1,3,6,16,17,18,38,41,57,75,95,100,106,140,0,20,48,52,54,80,135,50]
 with Pool(4,initializer=init)as p:
  for idx in indices:
   arr=np.array(p.map(rankone,[(i,data['xs'][idx])for i in ID]))
   print(idx,'fail',int(arr[:,0].sum()),arr.mean(0)[1:4].round(1),'max',arr.max(0)[1:6].round(2),'hy',round(min(arr[:,6]),1),'hr',round(max(arr[:,7]),1),'slew',arr[0,-1].round(2),flush=True)
   np.save('rank'+str(idx),arr)
