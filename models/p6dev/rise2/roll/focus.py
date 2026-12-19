from screen import *
def tune(k,x0,ids,n,sigma):
 rng=np.random.default_rng(740+k);xs=[];best=1e6
 for j in range(n):
  if j:
   x=xs[rng.integers(min(6,len(xs)))][1]+rng.standard_normal(24)*rng.uniform(.08,sigma)
   if k==0 and j<12:
    x=x0.copy();x[4]+=j*.23
  else:x=x0.copy()
  A=[];v=0
  for i in ids:
   z=worker((i,x))
   a,e,st,w,h,c,r=z
   v+=(max(0,e+.86)*95+max(0,r+.38)*15+min(st,3)*7+max(0,w-7.61)*5+c*5+.016*h)
   A.append(z)
   if v>max(80,best*3):break
  xs.append((v,x))
  xs.sort(key=lambda a:a[0])
  if v<best:
   best=v;print(k,j,np.round([best],2),np.round(np.array(A)[:,1:6],2),flush=True)
   np.save('f'+str(k)+'x',x);np.save('f'+str(k),motion(x))
if __name__=='__main__':
 init();a=np.load('zneg.npz')['x'];b=np.load('zpos.npz')['x']
 for k in map(int,sys.argv[1:]):
  tune(k,[a[40],a[1],b[46],b[46]][k],[[6,2,3,9],[4,14],[8,7,10,0,13],[5,11,12]][k],[120,80,48,20][k],[.9,.5,.35,.5][k])
