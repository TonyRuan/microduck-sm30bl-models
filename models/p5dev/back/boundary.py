exec(open('cad5.py').read().split('if len(sys.argv)')[0])
q=np.load('new12ix0.npz')['qpos'][1240,7:]
for j,lo,hi in [(2,84,86.8),(3,85.8,86.8),(5,16.8,18.0)]:
 a=q.copy();a[2]=np.deg2rad(78);a[12]=-a[2];a[5]=0
 for i in range(11):
  mid=(lo+hi)/2
  a[j]=np.deg2rad(mid if j!=3 else -mid)
  z=g.contacts(a)
  if z:hi=mid;hit=z[0]
  else:lo=mid
 print(j,lo,hi,hit)
