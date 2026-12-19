from alltest import *
def test(fx,fy,fz,rad,hip=False):
 vals=list(itertools.product(range(-55,18,2),range(-22,21,2)))if hip else list(itertools.product(range(-55,18,6),[-55,-30,0,30,55],[-10,0,8],[-8,0,11],[0,30]))
 q=np.array(vals);a=np.zeros((len(q),15))
 if hip:
  a[:,5]=np.deg2rad(q[:,0]);a[:,10]=np.deg2rad(q[:,1]);a[:,0]=-a[:,10]
 else:a[:,5:10]=np.deg2rad(q)
 R,t=g.fk(a);out=[]
 for y in [-9,3]:
  P=[18,y,285];F=np.array([fx,np.sign(y)*fy,fz])
  hit=[scan(rot,pos,point(v[0],P),F,rad)for v,rot,pos in zip(q,R,t)]
  bad=[(v.tolist(),h)for v,h in zip(q,hit)if h]
  m=dict(P=P,F=F,radius=rad,hip=hip,samples=len(hit),n_bad=len(bad),first=bad[:1],names=sorted(set(h for group in hit for h in group)))
  print(m,flush=True);out.append(m)
 return out
if __name__=='__main__':
 out=[]
 for rad in [1.5,2]:
  for hip in [True,False]:
   out+=test(-24,2,223,rad,hip)
   dump(D/'chord.json',out)
