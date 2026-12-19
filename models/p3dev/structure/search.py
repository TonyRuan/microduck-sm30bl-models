from support import *
from functools import lru_cache
from concurrent.futures import ProcessPoolExecutor
import contextlib,io
@lru_cache(None)
def base(side):
 p=baseline/f'{side}_shin.stl';m=solid(tm.load(p))
 if side=='right':m=m.mirror([0,1,0])
 cuts=[];lands=[]
 row=load(p.with_suffix('.json'))
 for c,n,hs in row['ports']:
  for h in hs:
   h=np.array(h);n=np.array(n)
   if side=='right':h[1]*=-1;n[1]*=-1
   cuts.extend([pin(h,n,-.1,4.,1.705),pin(h,n,3.487,100,3.11)])
   lands.append(pin(h,n,.025,3.48,3.24)-pin(h,n,0,4.,1.72))
 return m,md.Manifold.batch_boolean(cuts,md.OpType.Add),lands
def bb(x0,x1,y0,y1,z0,z1):
 return box([(x0+x1)/2,(y0+y1)/2,(z0+z1)/2],[x1-x0,y1-y0,z1-z0])
def make(side='left',front=54,end=66,width=60,cap=86.62,bottom=79.2,top=58,outer=0,thick=1,relief=0,extra=0,stretch=-18.5,fwd=0):
 pri,cuts,lands=base(side);m=pri
 if top:
  # Top wing, away from the rear wire exits. Coordinate Y points outboard.
  a=bb(-65,-42,end,90,bottom,cap)
  b=bb(-49,-27,width,78,bottom,cap)
  add=md.Manifold.batch_hull([a,b])
  m+=add
 if front:
  # Front web. Keep material out of all insertion paths.
  e=bb(-28.89,stretch,front,81.,top or 56.,cap)
  p=bb(-28.89,-22.,front+1.,82.,43.,cap)
  z=bb(-28.89,-20.,front,78.,47.,cap)
  v=md.Manifold.batch_hull([p,e,z])
  v-=md.Manifold.batch_hull([bb(-24.31,10,35,105,-10,44.75),bb(-13.96,10,35,105,-10,60.05)])
  m+=v
 if extra:
  # Inside diagonal bypass between rear and forward sections.
  v=md.Manifold.batch_hull([bb(-56,-42,front,end+5,69.,cap),bb(-43,-25,front,65,69.,cap)])
  v-=bb(-60,-29.31,57.7,85,30,79.1)
  m+=v
 if outer:
  m-=bb(-45,-10,outer,120,15,95)
 if relief:
  # remove lower outboard cheek away from screw seats
  m-=md.Manifold.batch_hull([bb(-65,-25,93,120,20,relief),bb(-65,-25,85,120,20,relief-10)])
 m=(m-cuts).simplify(.003)
 m=max(m.decompose(),key=lambda m:m.volume())
 if side=='right':m=m.mirror([0,1,0])
 return m
def evaluate(arg):
 i,v,dx=arg
 try:
  p=D/'scan'/str(i);p.mkdir(parents=True,exist_ok=True);file=p/'left_shin.stl'
  m=make(**v)
  assert m.status()==md.Error.NoError
  for tol in [0,.004,.012]:
   inst=tri(m.simplify(tol)if tol else m);inst.export(file);z=tm.load(file)
   if z.is_volume and z.body_count==1:break
  else:raise ValueError('mesh')
  with contextlib.redirect_stdout(io.StringIO()):
   res=fea(file,dx)
  out=dict(index=i,params=v,tol=tol,volume=z.volume,fea=res,sha256=sha(file))
  dump(p/'meta.json',out)
  print(i,round(z.volume),np.round(res['retained_stiffness_all'],3),np.round(res['patches'][:2],3),flush=True)
  return out
 except Exception as ex:
  print('failed',i,repr(ex),flush=True)
def batch(opts,dx=1.8):
 with ProcessPoolExecutor(max_workers=3)as worker:
  list(worker.map(evaluate,[(i,v,dx)for i,v in opts.items()]))
if __name__=='__main__':
 opts={1:dict(front=0),2:dict(front=54,end=65,width=56),3:dict(front=51,end=60,width=53,stretch=-16.),4:dict(front=54,end=66,extra=1),5:dict(front=48,end=59,width=50,extra=1),6:dict(front=52,end=63,width=56,extra=1,stretch=-14,relief=73),7:dict(front=0,end=60,width=54),8:dict(front=52,end=64,width=56,stretch=-16.,relief=72),9:dict(front=47,end=56,width=50,stretch=-16,relief=74)}
 batch(opts)
