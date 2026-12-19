from geom import *
sys.path.insert(0,str(L))
import engine as E
def run(folder,k,hs):
 a=E.Part(k)
 old=tr.load(basefiles[k]).apply_transform(a.mat);new=tr.load(folder/f'cad/{k}.stl').apply_transform(a.mat)
 data={}
 for dx in hs:
  out=[]
  for m in (a.old,old,new):
   C,bc,skip=E.calc(a,m,dx)
   out.append(dict(C=C,bc=bc,skip=skip))
  assert len(set(x['bc']for x in out))==1
  C0,C1,C2=[x['C']for x in out]
  p,q=np.diag(C0)/np.diag(C2),np.diag(C1)/np.diag(C2)
  print(k,dx,'vs P6G',p.round(5),'vs vol3',q.round(5),flush=True)
  data[dx]=dict(P6G=p,V3=q,raw=out)
  save(folder/(k+'_stiff.json'),data)
if __name__=='__main__':
 run(D/sys.argv[1],sys.argv[2],list(map(float,sys.argv[3:])))
