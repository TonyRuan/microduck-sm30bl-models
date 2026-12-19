from screen import *
from knees import alter
from policy import profile,choose
if __name__=='__main__':
 init()
 a=np.load('a0.npy');c=np.load('a3.npy')
 bank=np.stack([alter(a,[2,-1.5,1.,0]),np.load('f1.npy'),np.load('f2.npy'),np.load('a2.npy'),alter(c,[0,-3,0,0])])
 np.save('profiles.npy',bank)
 rows=[]
 for j in range(len(J)):
  m,d,p=candidates(j)
  u=choose(d);z,q=sim((m,d,p),u)
  z.update(tag=J[j]['name'],index=j,profile=profile(d),source_z=fwd(d.qpos[3:7])[2])
  rows.append(z);np.save('v_q'+str(j),q[:,:22])
  print(j,z['profile'],int(z['ready']),np.round([z[k]for k in ('stop','speed','drive','head5','cad')],3),flush=True)
 save(B/'trained.json',rows)
