from search import *
def pool_unique(m):
 arr=[]
 for name in m:
  z=read(D/(name+'.json'))
  if isinstance(z,list):
   for a in sorted(z,key=lambda q:q['loss']):
    if a['gen']>=4 and a['loss']<4.:
     x=np.array(a['x'])
     if not any(np.allclose(x,x1)for x1 in arr):arr.append(x)
  else:
   x=np.array(z['parameters'])
   if not any(np.allclose(x,x1)for x1 in arr):arr.append(x)
 return arr
def judge(y,n,l,r):
 mx=lambda x:max(0,x)
 return 8*mx(n-y['sec'])+10*mx(y['err'])+1.3*y['rms']+1.7*mx(y['sat']-(.12 if r==1 else 2.))+.12*y['sat']+.75*mx(y['rip']-1.)+.18*y['rip']+.04*mx(y['yaw']-6)+.11*abs(y['end'])+.2*mx(abs(y['end'])-3.)+9*mx(abs(y['dy'])-.028)+.5*mx(3.28-y['lift'])+.01*y['slip']+15*mx(.0875*(n-1.25)-y['dx'])-2*y['dx']/n
def rank(params,pool,name,n,scenarios):
 rows=[]
 jobs=[(x,n,l,r)for x in params for l,r in scenarios]
 result=pool.imap(fast,jobs)
 for j,x in enumerate(params):
  yy=[next(result) for w in scenarios]
  ss=[judge(y,n,l,w)for y,(l,w)in zip(yy,scenarios)]
  loss=np.mean(ss)+.5*max(ss)+.5*ss[0]
  pname=name+str(j);pack(x,pname)
  item=dict(name=pname,x=x,cases=scenarios,yy=yy,loss=loss)
  rows.append(item)
  print(pname,round(loss,3),' | '.join(metrics(y)for y in yy),flush=True)
  save(D/(name+'.json'),sorted(rows,key=lambda q:q['loss']))
 return sorted(rows,key=lambda q:q['loss'])
if __name__=='__main__':
 b=pool_unique(['A11','A4','A2','A'])
 print('n candidates',len(b))
 with mp.Pool(3,initializer=start)as pool:
  r=rank(b[:20],pool,'B',20.48,[(0,1.),(10,1.),(5,.9)])
  q=rank([z['x']for z in r[:5]],pool,'C',45.12,[(0,1.),(10,1.),(5,.9),(0,.85),(5,1.)])
