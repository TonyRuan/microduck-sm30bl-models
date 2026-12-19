from combined import *
def dataset(seed,extent=0,n=3000):
 rng=np.random.default_rng(seed)
 bounds=np.array([[-4,4],[-6,6],[-50,59],[-82,34],[-50,69],[-51,13],[-50,50],[-3,3],[-3,3],[0,22]],float)
 if extent==1:bounds[[0,1,2,5,7,8,9]]=[[-2,2],[-3,4],[-50,52],[-52,12],[-2,2],[-2,2],[0,10]]
 if extent==2:bounds[[0,1,2,3,5,7,8,9]]=[[0,0],[0,0],[-51,59],[-82,35],[-51,14],[0,0],[0,0],[0,0]]
 if extent==3:bounds[[0,1,2,3,5,7,8,9]]=[[-6,6],[-4,8],[-51,35],[-82,35],[-51,14],[-4,4],[-4,4],[0,26]]
 if extent==4:bounds[[0,1,2,3,5,7,8,9]]=[[-4,4],[-3,5],[-51,35],[-82,35],[-51,14],[-3,3],[-3,3],[0,26]]
 b=np.vstack([bounds,-bounds[:5,::-1]])
 rows=rng.uniform(*b.T,(n,15));rows[:n//2]=np.where(rng.integers(2,size=(n//2,15)),*b.T)
 rows[:,6]=np.maximum(rows[:,6],1.25*rows[:,5]-(56 if extent==2 else 47))
 return b,rows
if __name__=='__main__':
 r.init();g=r.g;restrict(g,None)
 for ext in range(5):
  b,rows=dataset(735+ext,ext,2500)
  s=r.scan(np.deg2rad(rows),g);print(ext,s['clashes'],list(s['hits'])[:14],flush=True);write(D/f'ext_{ext}.json',dict(bounds=b,rows=rows,**s))
