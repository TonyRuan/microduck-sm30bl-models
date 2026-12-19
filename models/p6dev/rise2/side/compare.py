from land import *
def mirror(u):
 x=u[:,[10,11,12,13,14,5,6,7,8,9,0,1,2,3,4]]*[-1,-1,-1,-1,-1,1,1,-1,-1,1,-1,-1,-1,-1,-1]
 return x
def compare(UU,idxs,tag='temp'):
 rows=[]
 for i in idxs:
  a=jobs[i];k=a['case'];u=UU[k]
  m,d,a=begin(i);x=step(m,d,u[:100],a);st=fwd(d.qpos[3:7])
  y=step(m,d,u[100:],a);up=fwd(d.qpos[3:7])
  rows.append(np.r_[up,d.qpos[2],np.linalg.norm(d.qvel),y,x,st])
 x=np.array(rows);np.save(tag+'_data.npy',x)
 print(tag,len(x),np.round(x[:,:14].max(0),3),np.round(x[:,:14].min(0),3),'fail',np.sum(x[:,0]<.96),np.sum(x[:,6]>.001),np.sum(x[:,15]>.001),np.round(x[:,14:23].max(0),3),flush=True)
 return x
def assemble(tag,mid,lands):
 us={k:np.vstack([lands[k][:100],mid]) for k in U}
 np.savez(tag+'.npz',**us)
 return us
if __name__=='__main__':
 mid=np.load('v1.npy')
 us=assemble('v1',mid,U);x=compare(us,range(32),'v1')
 for k in ['fr','fl']:
  d=np.load(K/'initial'/(k+'_land.npz'))
  for j,u in enumerate([v[:100] for v in d.values()]+[z[k][:100],np.load('fr_land.npy')]):
   if k=='fl':u=mirror(u)
   ys=np.array([eval1(i,u[:65])for i in (0,4,13)])
   print(k,j,np.round(ys[:,[0,5,6,10,11,12]].T,2),flush=True)
