from scan import *
if __name__=='__main__':
 cases=np.loadtxt('left.log');q={}
 for i in map(int,sys.argv[1:]):
  for s in [-1,1]:
   m,d=start(s);z=cases[i,-10:];goal=target(m,z,s);ref=m.key_ctrl[0]
   steps=int(cases[i,1])
   uu=np.r_[seq(ref,goal,steps),[goal]*15,seq(goal,ref,31),[ref]*55]
   o=trial(m,d,uu);t=up(o[:,3:7]);q[f'{i}_{s}']=o[::40,:22]
   print(i,s,'end',np.round(score(m,o,s),3),'peak',t[:,0].max(),'y',np.round(t[::200,1],2),flush=True)
 staticcheck(q)
