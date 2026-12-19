from fast import *
if __name__=='__main__':
 opts=[]
 for k,choices in {21:[0,.04,.08,.12,.16,.20,.24,.28,-.08],30:[0,.08,.15,.22,.3,.4,.6],31:[.015,.03,.08,.15],32:[.4,1.3,1.8],28:[-.25,-.6,-1.4],29:[.25,.5,.9]}.items():
  for val in choices:
   y=x0.copy();y[k]=val;opts.append((k,val,y))
 cases=[(0,1.),(10,1.)]
 with mp.Pool(3,initializer=start) as pool:
  rows=[]
  jobs=[(x,16,l,w)for k,val,x in [(0,.32,x0)]+opts for l,w in cases]
  for j,z in enumerate(pool.imap(fast,jobs)):
   k,val,x=([(0,.32,x0)]+opts)[j//2]
   rows.append(dict(k=k,value=val,lag=jobs[j][2],**z))
   print(k,val,jobs[j][2],info(z),flush=True)
   save(D/'yaw.json',rows)
