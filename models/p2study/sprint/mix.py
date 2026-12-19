from sprint import *
if __name__=='__main__':
 x=np.array(p['parameters']);x[0]=.32
 rows=[]
 with mp.Pool(4,initializer=init) as pool:
  opts=[]
  for k in [-.65,-1.,-1.35]:
   for h in [.25,.45,.65]:
    for t in [.0185,.021]:
     y=x.copy();y[28]=k;y[29]=h;y[5]=t;opts.append(y)
  for i,z in enumerate(pool.imap(run,[(a,8.,0) for a in opts]),70):
   save(i,z);rows.append(z);v.save(D/'mix.json',rows);print(i,*[round(z[t],4) for t in 'sec dx dy err sat rms yaw lift slip'.split()],flush=True)
