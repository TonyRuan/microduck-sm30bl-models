from validate import *
def sample(a):
 mats=[]
 for k in CASES:
  q=loadstate(k+'init');seq=U['swing'].copy();seq[:,2]+=a*RAD*np.interp(np.arange(140),[14,24,30,38],[0,1,1,0])
  mat=[]
  for i in range(4,36):
   q.ctrl[:]=seq[i]
   for j in range(20):
    limit(m,q);support({},q);mj.mj_step(m,q);mat.append(q.qpos[7:].copy())
  mats.append(mat)
 np.save(P/f'probe{a}.npy',mats)
if __name__=='__main__':
 for a in [10,7,5,4,6,8,9,11,12,3,13,14,15][int(sys.argv[1])::2]:sample(a)
