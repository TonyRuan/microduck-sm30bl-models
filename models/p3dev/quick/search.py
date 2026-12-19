from fast import *
def score(y,n,l):
 mx=lambda x:max(0,x)
 w=.99 if l==0 else .8
 return 30*mx(n-y['sec'])+10*mx(y['err'])+1.5*y['rms']+1.1*mx(y['sat']-.08)+.08*y['sat']+1.5*mx(y['rip']-1.)+.3*y['rip']+.04*mx(y['yaw']-6)+.14*abs(y['end'])+.24*mx(abs(y['end'])-2.)+22*mx(abs(y['dy'])-.020)+.4*mx(3.4-y['lift'])+.015*y['slip']+125*mx(.090*w-y['speed'])+15*mx(.089*w*(n-1.28)-y['dx'])-10*y['dx']/n
def metrics(y):
 return ' '.join('%.3f'%y[t] for t in 'dx dy end sat speed rms rip lift'.split())
scale=np.array([0,.1,.23,.42,.036,.002,.14,.285,.18,.26,.42,.26,.24,.25,.44,.20,.22,.21,.075,.002,.16,.023,.19,.18,.08,2.9,.06,.14,.36,.16,.11,.014,.28])
def experiment(name,base,count=20,total=10,seed=767):
 rng=np.random.default_rng(seed)
 b=base
 rows=[]
 with mp.Pool(3,initializer=start)as pool:
  for gen in range(total):
   n=[6.4,8.32,10.24,14.08][min(gen//4,3)]
   scenarios=[(0,1.),(10,1.)]+([(5,.9)] if gen>=4 else [])
   if gen%3==2:scenarios[-1]=(5,.9)
   opts=b[:min(5,len(b))]
   while len(opts)<count:
    x=b[rng.integers(len(b))].copy()
    if rng.random()<.6:x=(x+b[rng.integers(len(b))])*.5
    dx=scale*rng.normal(size=len(x))*rng.uniform(.3,1.2)*(1. if gen<6 else .7)
    mask=rng.random(len(x))<rng.uniform(.14,.55);mask[0]=False
    opts.append(x+dx*mask)
   jobs=[(x,n,l,w)for x in opts for l,w in scenarios]
   data=list(pool.imap(fast,jobs));res=[]
   for j,x in enumerate(opts):
    yy=data[j*len(scenarios):(j+1)*len(scenarios)]
    ss=[score(y,n,l) for y,(l,w)in zip(yy,scenarios)]
    res.append(dict(gen=gen,x=x,cases=scenarios,yy=yy,loss=np.mean(ss)+.55*max(ss)))
   res.sort(key=lambda z:z['loss']);rows.extend(res)
   b=[z['x']for z in res[:6]]
   save(D/(name+'.json'),rows);pack(b[0],name+str(gen));z=res[0]
   print(name,gen,round(z['loss'],3),' | '.join(metrics(y)for y in z['yy']),flush=True)
if __name__=='__main__':
 F=[x0.copy()]
 for subs in [{3:.65,5:.021,28:-.55,29:.4},{3:.65,19:.022,28:-.6,29:.4,7:5.1},{5:.021,19:.022,28:-.6,29:.4,7:5.1},{7:5.1,4:.29,5:.023,28:-.55,29:.35,19:.021},{3:.65,4:.28,5:.021,19:.02,28:-.55,29:.3,7:4.9}]:
  x=x0.copy()
  for k,t in subs.items():x[k]=t
  F.append(x)
 experiment('A',F,count=19,total=12)
