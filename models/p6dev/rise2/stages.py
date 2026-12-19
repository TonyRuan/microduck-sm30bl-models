from engine import *
def begin(a):
 k=a['case'];m,p,d=setupjob(a);u=bank[k];l=routes[k]['turn_start']
 z,s,q=step(m,p,d,u[:l]);return m,p,d
def getroll(k):
 return part(k,'roll')[dict(back=1,left=0,fr=8,right=9,fb=29,fl=12)[k]:]
def test(a):
 k=a['case'];m,p,d=begin(a);result=[]
 for key in ('left','fb','back','fr','right','fl'):
  w=copy.copy(d);u=getroll(key);z,x,_=step(m,p,w,u[:97]);g=gravity(x)
  result.append(dict(key=key,ok=bool(g[-1,0]<-.8 and abs(g[-1,1])<.4),end=g[-1],peak=max(z[:,3]),seat=z[:,:3].max(),head=max(np.convolve(z[:,6],np.full(5,.2),'valid')),g=g[::5],speed=max(z[:,8]),hip=np.max(abs(x[:,[9,19]]))/RAD))
 print(k,a['tag'],[x['key']for x in result if x['ok']],flush=True)
 return dict(case=k,source=a['tag'],split=a.get('split','nom'),res=result)
if __name__=='__main__':
 jobs=[dict(case=c,tag=c)for c in ('fr','back','fl','left','right','fb')]+[x for x in dev(['holdout']) if x['case']not in ('prone','ff')]
 with Pool(4)as pool:A=pool.map(test,jobs,chunksize=1)
 save(root/'rolls.json',A)
