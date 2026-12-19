from validate import *
def init():
 global m,heads,initial,C,lim,x,tar,p0
 m=model(head_guard=True);C=m.key_ctrl[0];lim=340*DEG*.02
 x=np.array(read('recover_back.json')['x'])
 initial={}
 for k in ['fb','back']:
  d=setup(m,k);run(m,d,d.ctrl,2)
  initial[k]=d
 def seq(ic):
  d=copy.copy(initial[ic]);u=d.ctrl.copy();traj=[]
  for row in x:
   for j in range(round(row[15]*50)):
    u=u+np.clip(row[:15]-u,-lim,lim)
    run(m,d,u,.02)
   traj.append((d.qpos.copy(),d.qvel.copy(),d.subtree_com[1].copy(),d.xipos[10].copy()))
  return traj
 tar=seq('back')
 if __name__=='__main__' and sys.argv[1]=='cmp':
  for i,(b,f)in enumerate(zip(tar,seq('fb'))):
   print(i,np.r_[b[0][2],b[2][2],b[3][2],f[0][2],f[2][2],f[3][2]].round(3),round(abs(b[0][7:]-f[0][7:]).max()/DEG,2),round(abs(b[1]-f[1]).max(),2))
import copy
if __name__=='__main__':init()
