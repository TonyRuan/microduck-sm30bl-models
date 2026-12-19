from adjust import *
def rank(f='sens',n=500,cnt=3):
 a=collect(read(f+'.json'),cnt)
 for i,y in sorted(enumerate(a),key=lambda w:sum(score(v,n) for v in w[1]))[:15]:
  delta=np.array(y[0]['ctrl'])-R; dv=[(k,round(u,3).item())for k,u in enumerate(delta)if abs(u)>1e-6]
  print(i,dv,*np.round([sum(score(v,n)for v in y),y[0]['sat'],y[0]['rms'],y[0]['vmax'],y[0]['hgt']],3))
if __name__=='__main__':rank(*sys.argv[1:])
