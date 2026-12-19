from review import *
def cutout():
 B=get(G/'simulation/seat.xml');h=.20
 lo=np.array([61.,7.,349.]);hi=np.array([78.,25.,384.])
 ed=[np.arange(a,b,h)for a,b in zip(lo,hi)]
 data=np.zeros([len(a)-1 for a in ed],bool)
 f=B['mouth/F03_drive_cheek'][1]
 for angle in [-8,-6,-3,0,3,6,9,11]:
  for opening in [0,3,6,9,12,15,18,21,24,27,30]:
   t=R('head_roll',angle)@R('mouth',opening)
   data|=grid(f.copy().apply_transform(t),ed)
 data[[0,-1]]=False;data[:,[0,-1]]=False;data[:,:,[0,-1]]=False
 val=.81-gaussian_filter((edt(~data)-edt(data))*h,.82)
 val[[0,-1]]=-1;val[:,[0,-1]]=-1;val[:,:,[0,-1]]=-1
 np.savez_compressed(E/'small.npz',val=val,lo=lo,h=h)
def tool():
 if not (E/'small.npz').exists():cutout()
 q=np.load(E/'small.npz')
 return isosurface(q['val'],q['lo']+q['h']*.5,q['h'],.031)
def create(tag,r=.99,src='0.57'):
 arr=np.load(D/'arc.npz');h=float(arr['h']);lo=arr['lo']
 val=r-arr['delta'];val[[0,-1]]=-.6;val[:,[0,-1]]=-.6;val[:,:,[0,-1]]=-.6
 env=isosurface(val,lo+h*.5,h,.045)
 s=solid(tm.load(E/f'{src}.stl').apply_transform(pose(k)))
 t=tool();cut=t+env
 print('loss',(s^cut).volume(),'land',((s^cut)^guards(k)).volume(),flush=True)
 ext.export(k,s-cut,E/f'{tag}.stl')
if __name__=='__main__':
 tag=sys.argv[1];create(tag,float(sys.argv[2]))
 out,t,m,stat=final(tag)
 save(out/'report.json',stat);dist=stroke(m);np.savez_compressed(out/'gap.npz',d=dist)
 stat.update(hits=int((dist.min(-1)<=0).sum()),gap=dist.min((0,1)))
 save(out/'report.json',stat)
