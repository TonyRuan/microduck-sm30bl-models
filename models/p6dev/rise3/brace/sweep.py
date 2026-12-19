from assess import *
def test(idx):
 m,p,d=loadinit(idx)
 delta=adjustment
 u=R0.copy();u[:,2:7]+=delta;u[:,12:15]-=delta[:,:3]
 step(m,p,d,u[:61]);rows=[]
 for gains in grid:
  e=copy.copy(d);b=Brace(adjustment,gains);gs=[]
  for i in range(61,110):
   v=b.step(e,i,R0[i]);z,t,q=step(m,p,e,v)
   gs.append([gravity(t)[0,0],t[0,26],b.bias/RAD])
  gs=np.array(gs);rows.append(np.r_[gs[-1,:2],gs[20:35,0].max(),gs[20:35,0].min(),gs[13,0],gs[20,0],gs[25,0],gs[29,0]])
 return rows
grid=[[0,0,0,0,0],tuned]+[[a,.02,b,.01,.45]for a in [.08,.175,.27,.39]for b in [.16,.42]]+[[a,.045,b,.07,.45]for a in [.175,.27]for b in [.15,.37]]
if __name__=='__main__':
 y=np.load('assess.npy')
 jj=list(map(int,y[np.argsort(y[:,6])[:7],0]))+list(map(int,y[np.argsort(-y[:,6])[:4],0]))+[0,8,26,49]
 print(jj,flush=True)
 with Pool(3)as pool:
  y=np.array(pool.map(test,jj)).transpose(1,0,2);np.savez('sweep',y=y,jj=jj)
 for i,a in enumerate(y):
  print(i,np.round(grid[i],3),np.percentile(a[:,0],[0,50,100]).round(2),a[:,0].round(2),round(abs(a[:,1]).max(),2))
