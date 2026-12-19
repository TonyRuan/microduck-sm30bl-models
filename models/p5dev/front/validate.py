from basic import *
from deliver.front_policy import Controller
for c in ['prone','ff']:
 d,_=start(c);policy=Controller(m);policy.reset(d)
 T=policy.U
 a=np.vstack((T,np.tile(st,(125,1))))
 z,t=step(d,a,True);q=t[:,:22];j=np.maximum(m.jnt_range[1:,0]-q[:,7:],q[:,7:]-m.jnt_range[1:,1])/RAD
 print(c,len(T),z.round(3),row(d),contacts(d),'err',np.max(abs(ang(q[-1000:])+12.7)),[(i,int(np.argmax(j[:,i])),round(float(j[:,i].max()),3))for i in range(15)if j[:,i].max()>.009],flush=True)
 np.save(c+'.npy',q)
