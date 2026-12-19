from rollstudy import *
def preload():
 for k in CASES:
  d=initial(k,4)
  np.savez(P/f'{k}init.npz',qpos=d.qpos,qvel=d.qvel,time=d.time,ctrl=d.ctrl,qacc_warmstart=d.qacc_warmstart,qfrc_applied=d.qfrc_applied)
def sweep(offset):
 gs=[loadstate(k+'init')for k in CASES]
 for n,seq in enumerate([U['swing'],*U['profiles']]):
  if n%2!=offset:continue
  outcomes=np.array([run(d,seq,i0=4,n=98)for d in gs]);print('profile',n,(outcomes[:,-1,0]).round(2),flush=True)
 for j in [13,12,11,3,2,5,1,6,4,14,10,0][offset::2]:
  for a in [-10.,10.]:
   seq=U['swing']+ADJ['normal']*np.array(np.arange(140)>=36)[:,None]
   seq[:,j]+=a*RAD*np.interp(np.arange(140),[14,24,30,38],[0,1,1,0])
   arr=[run(gs[i],seq,i0=4,n=76)for i in (0,1,2)]
   print('p',j,a,np.array(arr)[:,-1,0].round(2),flush=True)
if __name__=='__main__':
 if len(sys.argv)==1:preload()
 else:sweep(int(sys.argv[1]))
