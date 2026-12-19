from verify_delivery import *
def check():
 m,d=initial();step(m,d,2000)
 ctl=Controller(m);ctl.reset(d)
 log=np.zeros((4320,m.njnt-1))
 for i in range(216):
  d.ctrl[:]=ctl.act(d)
  for k in range(20):
   step(m,d,1)
   for row in np.flatnonzero(d.efc_type==int(mj.mjtConstraint.mjCNSTR_LIMIT_JOINT)):
    idx=int(d.efc_id[row]);log[20*i+k,idx-1]=abs(d.efc_force[row])
 for j in (2,12,5,9):
  p=log[:,j];print(m.joint(j+1).name,round(p.max(),4),round(np.convolve(p,np.ones(5)/5,mode='valid').max(),4),np.sum(p>1e-8),round(p.sum()*.001,5),np.argmax(p))
if __name__=='__main__':check()
