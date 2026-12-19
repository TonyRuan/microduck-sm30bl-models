from refine import *
import explore as ex
def worker(w):
 n,lag,x=w
 prepare('b10')
 z=ex.quick(dict(lag=lag,ctrl={i:v for i,v in enumerate(x)},secs=n))
 z.pop('param');return z
def grade(z,n):
 t=z['sec'];x=z['dx']
 return z['rms']+.15*z['sum2']+.045*z['p99']+.03*z['sat']+.012*max(0,z['peak']-1)+.002*max(0,z['slip']-13)+.01*max(0,4.2-z['lift'])+.06*max(0,3.6-z['lift'])+.9*abs(z['dy'])+.006*max(0,z['yaw']-4)+2.4*max(0,.083*(t-1.31)-x)+.09*max(0,(t-1.59)/.34-.95-z['swings'])+.65*max(0,z['err'])+.01*z['watts']+1.6*max(0,n-t)
def search():
 gen=np.random.default_rng(3311)
 par=[np.array(read(BASE/('m10v'+str(j)+'.json'))['parameters']) for j in [1,2,3]]
 scale=np.array([0,.08,.26,.3,.04,.003,.12,.22,.3,.25,.5,.25,.35,.29,.59,.21,.28,.28,.08,.003,.17,.05,.09,.1,.10,1.7,.025,.02,.045,.025,.07,.014,.2])
 out=[]
 with mp.Pool(8,initializer=start2)as pool:
  for it in range(13):
   n=4.8 if it<4 else 6 if it<9 else 8.2
   xs=par[:3]
   while len(xs)<23:
    v=par[gen.integers(0,len(par))]
    if gen.random()<.36:v=(v+par[gen.integers(0,len(par))])*.5
    delta=gen.normal(size=len(v))*scale*gen.uniform(.32,1.)*(.65 if it>6 else 1)
    delta[gen.random(len(v))<.58]=0
    xs.append(v+delta)
   lags=[0,10,5] if it>=3 else [0,10]
   args=[(n,j,v)for v in xs for j in lags]
   vals=list(pool.imap(worker,args))
   rows=[]
   for i,x in enumerate(xs):
    rr=vals[i*len(lags):(i+1)*len(lags)];scores=[grade(z,n)for z in rr]
    rows.append(dict(gen=it,params=x,res=rr,score=np.mean(scores)+max(scores)*.45+.4*scores[0]))
   rows.sort(key=lambda z:z['score']);out+=rows
   par=[v['params']for v in rows[:6]]
   (BASE/'steady.json').write_text(json.dumps(out,default=lambda x:x.tolist()))
   for idx in [0,1]:
    w=rows[idx];name='g'+str(it)+str(idx)
    v=read(S/'tuned.json');v['parameters']=w['params'].tolist();v['source']='P2 fixed-delay optimization';v['runup_s']=v['parameters'][1]
    (BASE/(name+'.json')).write_text(json.dumps(v,indent=2))
    print(name,round(w['score'],3),np.round([[j['dx'],j['dy'],j['rms'],j['sat'],j['p99'],j['err']]for j in w['res']],3).tolist(),flush=True)
if __name__=='__main__':search()
