from rob import *
import subprocess
def final(tag):
 p=E/f'{tag}.stl';out=E/f'v{tag}';out.mkdir(exist_ok=True)
 t=out/(k+'.stl')
 m=tm.load(p);T=pose(k);T[:3,3]+=T[:3,2]*m.bounds[0,2]
 m.vertices[:,2]-=float(m.bounds[0,2]);m.export(t)
 m=tm.load(t).apply_transform(T);f=solid(m)
 stat=dict(sha256=sha(t),T=T,ratio=np.array([check(m,h)for h in grids[k]]))
 print('validation',tag,stat['ratio'].round(4),flush=True)
 return out,t,m,stat
def slice0(t):
 ref=read(PR.parent/'checks/slicing'/f'{k}.json')
 wasm=Path('/tmp/microduck-slicer-cj4j/wasm')
 r=subprocess.run(['node',str(D.parent/'work/slice.mjs'),str(wasm/'package/dist'),str(wasm/'defs'),'frame',k,ref['profile'],str(t.parent)],capture_output=True,text=True,cwd=E,check=True)
 j=json.loads(r.stdout);assert j['settings']==ref['settings'];print('mass',t.parent.name,j['mass'],'vs',ref['mass'],'skips',j['skips'],flush=True)
 return j
def stroke(m):
 nms=['mouth/F02_moving_fork','mouth/F03_drive_cheek']
 B=get(G/'simulation/seat.xml');a=frame(m)
 shapes=[frame(B[nm][1])for nm in nms]
 deg=np.arange(-8,11.001,.5);q=np.arange(0,30.001,.5);dist=np.zeros((len(deg),len(q),2))
 req=fcl.DistanceRequest()
 for i,ang in enumerate(deg):
  A=R('head_roll',ang)
  for j,b in enumerate(q):
   T=A@R('mouth',b);tr=fcl.Transform(np.array(T[:3,:3]),np.array(T[:3,3]))
   for n,h in enumerate(shapes):
    h.setTransform(tr);dist[i,j,n]=fcl.distance(a,h,req,fcl.DistanceResult())
 count=int((dist.min(-1)<=0).sum())
 print('sweep',count,dist.min((0,1)),np.unravel_index(dist.argmin(),dist.shape),flush=True)
 return dist
if __name__=='__main__':
 for tag in sys.argv[1:]:
  out,t,m,stat=final(tag);save(out/'report.json',stat)
  stat['sliced']=slice0(t);save(out/'report.json',stat)
  dist=stroke(m);np.savez_compressed(out/'gap.npz',d=dist)
  stat.update(hits=int((dist.min(-1)<=0).sum()),gap=dist.min((0,1)))
  save(out/'report.json',stat)
