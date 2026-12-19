from settle import *
def choices():
 f=np.load('braceup.npz');s=f['ys'][:,:,0];ix=np.argsort(s.mean(1)+.35*s.max(1))
 return {'old':U,'old2':V,'mean':rise(f['mean']),**{'j'+str(i):rise(f['xs'][i])for i in ix[:7]}}
def rank(i):
 a=J[i];d=move(a,i);m,p=plant(a);out=[]
 base=copy.copy(d);step(m,p,base,U[:45])
 for u in choices().values():
  w=copy.copy(base);z,s,_=step(m,p,w,u[45:]);e,h,l,b=metrics(m,w);g=gravity(s)
  out.append([int(e<.085 and l<.06 and b<.45 and abs(h-.203)<.01),e,h,z[:,:3].max(),z[:,3].max(),z[:,8].max(),max(np.convolve(z[:,6],np.ones(5)*.2,'valid')),float(np.linalg.norm(g[-20:,0]-.214)),abs(np.diff(u,axis=0)).max()/RAD])
 return out
if __name__=='__main__':
 with Pool(4,initializer=init)as p:y=np.array(p.map(rank,range(len(J)),chunksize=1))
 for i,k in enumerate(choices()):
  a=y[:,i];print(k,int(sum(a[:,0])),int(sum(a[:,4]>.01)),np.round(np.percentile(a[:,3:],90,axis=0),2),a[-2:,0])
 np.savez('fronttest',stats=y,names=list(choices()),u=list(choices().values()))
