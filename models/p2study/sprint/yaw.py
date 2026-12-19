from sprint import *
if __name__=='__main__':
 x=np.array(p['parameters']);x[0]=.32
 rows=[]
 with mp.Pool(4,initializer=init) as pool:
  opts=[]
  for k,choices in {28:[-.6,-.8,-1.,-1.2,-1.4,-1.6],30:[.30,.52],32:[1.5,1.9],26:[-.22,-.1,.12,.22],27:[-.35,.35],29:[-.4,.4],21:[.08,.25],6:[.1,.5]}.items():
   for val in choices:
    y=x.copy();y[k]=val;opts.append(y)
  for i,z in enumerate(pool.imap(run,[(a,6.,0) for a in opts]),40):
   save(i,z);rows.append(z);v.save(D/'yaw.json',rows);print(i,*[round(z[t],4) for t in 'sec dx dy err sat rms yaw lift slip'.split()],flush=True)
