from cadcheck import *
boxes={
 'sagittal':[[0,0],[0,0],[-51,59],[-82,35],[-51,69],[-51,14],[-50,50],[0,0],[0,0],[0,0],56],
 'open':[[0,7],[0,5],[-51,55],[-82,35],[-51,69],[-51,12],[-50,50],[-2,2],[-2,2],[0,10],50],
 'lateral':[[-1,4],[-.5,5],[-51,46],[-82,35],[-51,69],[-51,12],[-50,50],[-2,2],[-2,2],[0,10],50],
 'forward':[[-6,6],[-7,8],[-51,10],[-82,35],[-51,69],[-51,12],[-50,50],[-2,2],[-2,2],[0,10],50],
 'wideneck':[[0,0],[0,0],[-51,59],[-82,35],[-51,69],[-51,14],[-50,50],[-7,5],[-5,6],[0,4],45],
 'loose':[[-2,3],[-2,4],[-51,52],[-82,35],[-51,69],[-51,12],[-50,50],[-2,2],[-2,2],[0,10],50],
}
def poses(box,n=8192,seed=619):
 b=np.array(box[:10],float);b=np.vstack([b,-b[:5,::-1]])
 rng=np.random.default_rng(seed);x=rng.uniform(*b.T,(n,15));x[:n//2]=np.where(rng.integers(2,size=(n//2,15)),*b.T)
 x[:,6]=np.maximum(x[:,6],1.25*x[:,5]-box[10])
 return np.deg2rad(x)
def check():
 g=Guard();rng=np.random.default_rng(912)
 assert g.cache
 cases=[]
 for k,box in boxes.items():
  q=poses(box)
  st=time.time();d=g.audit(q)
  print(k,d['clashes'],list(d['hits'])[:8],round(time.time()-st,1),flush=True)
  cases.append(dict(label=k,definition=box,count=len(q),clashes=d['clashes'],pairs={n:len(z)for n,z in d['hits'].items()}))
  dump(D/'envelopes.json',cases)
def exact():
 g=Guard();rng=np.random.default_rng(4421)
 q=np.vstack((rng.uniform(*g.lim.T,size=(128,15)),np.where(rng.integers(2,size=(72,15)),*g.lim.T)))
 qt=np.tile(np.zeros(15),(18,1));qt[:6,0]=np.deg2rad([-18.55,-17.5,-15.2,-14.5,-13.,-12.])
 qt[6:12,2]=np.deg2rad([64.7,64.8,65.,65.5,65.99,66.03]);qt[12:,9]=np.deg2rad([-.3,-.43,-.47,-.5,-.66,-.9]);q=np.vstack((q,qt))
 d=g.audit(q);g.cache=False;f=g.audit(q)
 print(d['clashes'],f['clashes'],len(d['hits']),len(f['hits']),flush=True)
 print('missing',[(k,v)for k,v in f['hits'].items()if v!=d['hits'].get(k)],flush=True)
 assert d['hits']==f['hits']
 dump(D/'equivalence.json',dict(count=len(q),seed=4421,clashes=d['clashes'],pairs=len(d['hits']),exact_match=True,geometry_sha256=d['geometry_sha256']))
if __name__=='__main__':
 import sys
 if 'exact'in sys.argv:exact()
 else:check()
