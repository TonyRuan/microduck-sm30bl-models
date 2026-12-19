from compare import *
for i in [0,4,13,29,20,24,31]:
 m,d,a=begin(i);k=a['case']
 for file in ['baseline_landing','adaptive']:
  m,d,a=begin(i);u=np.load(file+'.npz')[k]
  for j in range(170):
   z=step(m,d,u[j:j+1],a)
   if z[0]>.2 or z[1]>.2:
    q=d.qpos[7:]/RAD
    d0=m.jnt_range[1:,0]/RAD;d1=m.jnt_range[1:,1]/RAD
    v=np.minimum(q-d0,d1-q)
    print(i,file,j,np.round(z[:2],2),'min',v.argmin(),round(v.min(),3),np.round(q[[1,5,6,7,8,9,11]],1),flush=True)
