from side import *
def make(x):
 a,b,c,e,f,g,h,j,l,r,w=x
 v=U['right'][100:212].copy()
 t=np.arange(112)
 v[:,11]+=RAD*a*np.interp(t,[-1,4,13,23],[0,1,1,0])
 v[:,7]+=RAD*b*np.interp(t,[-1,4,14,24],[0,1,1,0])
 v[:,5]+=RAD*np.interp(t,[-1,9,20,31,42,76,99,111],[0,c,e,f,g,h,h,0])
 v[:,6]+=RAD*j*np.interp(t,[-1,10,30,65],[0,1,1,0])
 v[:,2]+=RAD*l*np.interp(t,[-1,15,28,47],[0,1,1,0])
 v[:,12]+=RAD*r*np.interp(t,[-1,15,28,47],[0,1,1,0])
 v[:,13]+=RAD*w*np.interp(t,[-1,15,28,47],[0,1,1,0])
 return v
def score(y):
 err=np.linalg.norm(y[:3]-[.983,0,-.184])
 return err*130+max(0,err-.037)*340+min(y[4],10)*3+150*(y[5]+y[6]>0)+25*(y[5]+y[6])+max(y[13]-15.,0)*9+y[8]+y[9]*.004+y[10]*.045+y[11]*.02
if __name__=='__main__':
 rng=np.random.default_rng(123);db=[]
 for m in range(480):
  if m<6:x=np.array([-2.-m*.7,2.,0.,-2.,0.,9.,13.,0.,0.,0.,0.])
  else:x=db[rng.integers(0,min(len(db),1+(m%7)))][1]+rng.normal(size=11)*[1.,1.,1.5,2.,2.,2.,2.,1.,1.7,1.7,1.7]*rng.uniform(.2,1.5)
  v=make(x);ys=[]
  if np.max(np.abs(np.diff(v,axis=0)))>5.*RAD:continue
  for i in [4,2,1,29,31]:
   y=test(i,v[:75]);ys.append(y)
   if len(db)>=6 and score(y)>db[0][0]+6:break
  if len(ys)<5:continue
  ys=np.array(ys);sc=np.array([score(y)for y in ys]);val=.55*sc.max()+.45*sc.mean()
  if not db or val<db[0][0]:
   print(m,round(val,3),np.round(x,2),np.round(ys[:,[2,4,6,10,11,13]].T,3),flush=True)
   np.save('middle.npy',v);np.save('params.npy',x)
  db.append((val,x));db.sort(key=lambda a:a[0]);db=db[:10]
  if (H/'exit2').exists():break
