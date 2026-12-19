from combined import *
if __name__=='__main__':
 r.init();g=r.g
 a=deps(g);d=np.logical_xor(*a[g.pairs].transpose(1,0,2))
 g.pairs=g.pairs[d[:,[5,6]].all(1)&~d[:,[0,10]].any(1)]
 print(len(g.pairs),flush=True)
 data=[]
 for j in np.arange(-55,17.01,1):
  angles=np.arange(-55.,55.1)
  rows=np.tile(stand,(len(angles),1));rows[:,5]=j;rows[:,6]=angles
  v=r.scan(np.deg2rad(rows),g)
  blocked=np.isin(np.arange(len(rows)),[k for z in v['hits'].values()for k in z])
  ok=ranges(angles,~blocked);data.append([j,ok])
  if j%3==0:print(j,ok,flush=True)
 write(D/'neck.json',data)
