from support import *
from functional import *
def runs(dx):
 fe.layout[k]['ports']=copy.deepcopy(orig);candidates=[P,baseline,D/'m27_x0'];a=[]
 for i,p in enumerate(candidates):
  if i:
   for f,(c,n,h) in zip(fe.layout[k]['ports'],load(baseline/'left_shin.json')['ports']):f.update(center=c,normal=n,holes=h)
  f=p/'right_shin.stl';target=D/'scan'/f'right_reflected_{i}_{dx}.stl'
  tm.load(f).apply_transform(np.diag([1.,-1.,1.,1.])).export(target)
  w=fe.test(k,dx,target);w['right_sha256']=sha(f);a.append(w)
 p1,p2,p3=a
 out=dict(P1=p1,P2=p2,P3=p3,relative_p2=compare(p1,p2),relative_p3=compare(p1,p3),all_p2=eigh(p2['stiffness'],p1['stiffness'])[0],all_p3=eigh(p3['stiffness'],p1['stiffness'])[0])
 dump(D/'accepted'/f'right_reflected_{dx}.json',out)
 print(dx,min(out['relative_p2'].values()),min(out['relative_p3'].values()),out['all_p3'][0])
if __name__=='__main__':runs(float(sys.argv[1]))
