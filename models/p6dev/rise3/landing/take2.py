from alt import *
u=alter(1)
np.savez('landing_plus',fr=u,fl=candidate('fl',555),fb=candidate('fb',404))
rows=[]
for i in range(24):
 m,p,d=setupjob(data('fr')[i]);z,t,q=step(m,p,d,u,True);Q=q[:,7:]/RAD
 h=max(np.convolve(z[:,6],np.ones(5)/5,'valid'));b=max(np.convolve(z[:,4:8].sum(1),np.ones(5)/5,'valid'))
 rows.append([h,b,z[:,:4].max(),Q[:,10].max(),-Q[:,0].min(),-Q[:,7].min(),Q[:,8].max(),-Q[:,8].min(),z[:,8].max(),*gravity(t)[-1]])
 np.savez('aud/al1_'+str(i)+'.npz',qpos=q)
print(np.max(rows,axis=0).round(3),np.mean(rows,0).round(3),flush=True)
