from rank import *
import explore as ex
def start():
 ex.setup()
 ex.m0=mj.MjModel.from_xml_path(str(BASE/'models/linear.xml'))
 ex.d=mj.MjData(ex.m0)
 ex.sole=[np.array([i for i in range(ex.m0.ngeom) if ex.m0.geom(i).name.startswith(s+'_sole_')])for s in ('left','right')]
def trial(z):
 x,n,lag=z
 p=dict(secs=n,lag=lag,ctrl={j:v for j,v in zip(ids,x[4:])},low=True,edge=x[0],raised=x[1],shift=x[2],advance=x[3])
 return ex.quick(p)
ids=[2,3,6,7,8,9,10,11,12,13,14,15,16,17,18,24,25,28]
def score(q):
 g=q.get;pos=max
 return (g('rms')+.085*g('sum2')+.052*g('p99')+.038*g('ak99')+.033*g('sat')+.03*pos(0,g('peak')-.995)+.007*pos(0,g('av')-4.5)
 +.006*pos(0,g('slip')-10)+.015*pos(0,3.9-g('lift'))+.04*pos(0,3.35-g('lift'))+1.3*pos(0,abs(g('dy'))-.010)+.009*pos(0,g('yaw')-4)
 +4.5*pos(0,.081*(g('sec')-1.30)-g('dx'))+.12*pos(0,(g('sec')-.02-1.60)/.34-.35-g('swings'))+1*pos(0,g('err'))+.018*g('watts'))
def go(total):
 random=np.random.default_rng(14123)
 x0=np.r_[20.,1.65,5.,0.,np.array(read(S/'tuned.json')['parameters'])[ids]]
 scale=np.r_[2,.5,1.8,1.8,.47,.42,.24,.35,.56,.45,1.05,.42,.43,.45,1.4,.45,.72,.55,.18,.20,2.2,.07]
 pool=mp.Pool(7,initializer=start)
 parents=[x0];log=[]
 for gen in range(total):
  n=3.6 if gen<4 else 4.4 if gen<10 else 5.6
  xs=[];stage=[]
  if gen==0:
   for h,z,w in itertools.product([15.,18.,21.,24.,26.],[.8,2.2],[0,3,6,9,12]):
    v=x0.copy();v[:3]=[h,z,w];xs.append(v)
  else:
   xs.extend(parents[:5])
   while len(xs)<48:
    u=parents[random.integers(len(parents))]
    if random.random()<.55:u=(u+parents[random.integers(len(parents))])*.5
    delta=random.normal(size=len(u))*scale*random.uniform(.25,1.05)*(1 if gen<6 else .73 if gen<10 else .45)
    delta[random.random(len(u))<.5]=0
    if gen<3 and random.random()<.45:delta[4:]=0
    v=u+delta
    v[:4]=np.round(np.clip(v[:4],[10,.4,0,-6],[26.,3.1,11,7]),1)
    xs.append(v)
  results=list(pool.imap(trial,[(v,n,0)for v in xs]))
  for i,r0 in enumerate(results):
   val=score(r0)+4*max(0,n-r0['sec'])
   row=dict(r0,param=json.loads(r0['param']),loss=val,gen=gen,x=list(xs[i]))
   stage.append(row);log.append(row)
  stage=sorted(stage,key=lambda a:a['loss'])
  print(gen, len(log),stage[0]['x'][:4],stage[0]['loss']);show(stage[:2])
  parents=[np.array(r0['x'])for r0 in stage[:9]]
  (BASE/'breed.json').write_text(json.dumps(log,default=lambda x:x.tolist()))
 pool.close()
if __name__=='__main__':go(int(sys.argv[1]))
