from combined import *
if __name__=='__main__':
 r.init();g=r.g
 a=deps(g);d=np.logical_xor(*a[g.pairs].transpose(1,0,2))
 g.pairs=g.pairs[d[:,[2,3]].all(1)&~d[:,[4,5,10]].any(1)]
 print(len(g.pairs),flush=True);data=[]
 for j in range(46,87):
  h=np.arange(-86,42)
  rows=np.tile(stand,(len(h),1));rows[:,2]=j;rows[:,3]=h
  v=r.scan(np.deg2rad(rows),g);blocked=np.isin(np.arange(len(h)),[k for z in v['hits'].values()for k in z])
  ok=ranges(h,~blocked);data.append([j,ok]);print(j,ok,list(v['hits'])[:2],flush=True)
 write(D/'leg.json',data)
