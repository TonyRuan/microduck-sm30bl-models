from verify import run,save,O,mp,sys
def trial(x):
 case,p,tc,t,ratio,lag,mu,g,speed,seed,_=x
 return run((case,p,ratio,lag,mu,g,speed,tc),False,t,seed)
def call(t):
 name,x=t;return name,trial(x)
if __name__=='__main__':
 name=sys.argv[1] if len(sys.argv)>1 else 'tuned'
 arr=[]
 def add(tag,case='balance',p=name,ratio=1.,lag=0,t=20,seed=None,mu=.75,g=0.,speed=0.,tc=2):
  arr.append((tag,(case,p,tc,t,ratio,lag,mu,g,speed,8765+abs(lag)if seed is None else seed,False)))
 for r,l in [(1.,0),(1.,5),(1.,10),(.85,0),(.9,5),(.75,0),(.8,0),(.82,0),(1.,-5),(1.,-10),(.9,-5)]:add('nominal'if (r,l)==(1.,0)else 'stress',ratio=r,lag=l)
 for val in [.5,1.]:add('surface',mu=val)
 for i in [-1.,1.]:add('payload',g=i*30);add('perturb',speed=i*.03)
 for tc in [2.5,3.,4.,6.]:add('contact',tc=tc)
 for r,l in [(1.,0),(1.,5),(1.,10),(.85,0),(.9,5),(.8,0)]:add('long',t=60,ratio=r,lag=l)
 for seed in range(8775,8795):
  for l in [-5,-10]:add('random',lag=l,t=60,seed=seed)
 res=[]
 with mp.Pool(7)as pool:
  for tag,x in pool.imap(call,arr):
   x['tag']=tag;res.append(x)
   print(tag,x['seed'],end=' ');save(O/('sweep_'+name+'.json'),res)
