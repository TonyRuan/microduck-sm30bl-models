from breed import *
import math
models={}
def start2():
 ex.setup()
def prepare(k):
 path=BASE/'models'/(k+'.xml')
 if k=='balance':path=S/'balance.xml'
 if k not in models:
  m=mj.MjModel.from_xml_path(str(path))
  models[k]=m,mj.MjData(m),[np.array([i for i in range(m.ngeom)if m.geom(i).name.startswith(s+'_sole_')])for s in ['left','right']]
 ex.m0,ex.d,ex.sole=models[k]
def run1(args):
 k,v,n,lag=args;prepare(k)
 p=dict(ctrl=dict(zip(ids,v)),secs=n,lag=lag)
 z=ex.quick(p);z.pop('param')
 return z
def eval2(v,n):
 x=v['dx'];mx=max;t=v['sec']
 return (v['rms']+.10*v['sum2']+.08*v['p99']+.035*v['ak99']+.046*v['sat']+.05*mx(0,v['peak']-.98)+.0028*mx(0,v['slip']-10)+.017*mx(0,4.35-v['lift'])+.06*mx(0,3.7-v['lift'])+1.15*mx(0,abs(v['dy'])-.014)+.006*mx(0,v['yaw']-4)+4.4*mx(0,.083*(t-1.36)-x)+.10*mx(0,(t-1.6)/.34-.46-v['swings'])+.8*mx(0,v['err'])+.02*v['watts']+2*mx(0,n-t))
def fin(names,total,file):
 rand=np.random.default_rng(311)
 x0=np.asarray(read(S/'tuned.json')['parameters'])[ids]
 seed=sorted([i for i in read(BASE/'breed.json') if i['gen']>=8],key=lambda i:i['loss'])
 scale=np.array([.41,.4,.25,.45,.65,.48,.97,.44,.56,.41,1.35,.4,.41,.35,.13,.19,2.4,.072])
 out=[]
 parents={name:[x0]+[np.array(r0['x'][4:]) for r0 in seed[:22:4]] for name in names}
 with mp.Pool(7,initializer=start2)as pool:
  for gen in range(total):
   xs=[];st=[]
   n=4.18 if gen<5 else 5.24 if gen<9 else 6.94
   per= max(12,round(70/len(names)))
   for name in names:
    par=parents[name];q=list(par[:3 if gen else 7])
    while len(q)<per:
     v=par[rand.integers(len(par))]
     if rand.random()<.55:v=(v+par[rand.integers(len(par))])*.5
     delta=scale*rand.normal(size=len(x0))*rand.uniform(.2,1)*(1 if gen<5 else .66 if gen<10 else .45)
     delta[rand.random(len(x0))<.55]=0
     q.append(v+delta)
    xs+=[(name,v,n,0)for v in q]
   for a,r0 in zip(xs,pool.imap(run1,xs)):
    row=dict(**r0,loss=eval2(r0,n),gen=gen,name=a[0],u=a[1])
    st.append(row);out.append(row)
   st.sort(key=lambda a:a['loss'])
   for k in names:
    p=[v for v in st if v['name']==k]
    parents[k]=[v['u']for v in p[:max(4,per//5)]]
    z=p[0];print(gen,k,*[round(z[l],3)for l in 'loss dx dy rms sat p99 peak lift slip err'.split()],flush=True)
   (BASE/(file+'.json')).write_text(json.dumps(out,default=lambda v:v.tolist()))
   if gen in [3,7]and len(names)>3:
    names=sorted(names,key=lambda k:min(t['loss']for t in st if t['name']==k))[:max(3,len(names)-2)]
if __name__=='__main__':fin(sys.argv[3:],int(sys.argv[2]),sys.argv[1])
