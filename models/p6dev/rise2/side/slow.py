from compare import *
v=np.load('v2.npy')
def make(rise,mid,hold,bias=0):
 knots=[-1,rise,mid,hold,98,111]
 idx=np.interp(np.arange(112),knots,[-1,15,28,46,98,111])
 t=np.array([np.interp(idx,np.arange(-1,112),a)for a in np.vstack([U['right'][99],v]).T]).T
 t[:,11]+=bias*RAD*np.interp(np.arange(112),[-1,6,14,22],[0,1,1,0])
 return t
if __name__=='__main__':
 imgs=[13,4,1,29,6,8]
 states=[]
 for j in imgs:
  m,d,a=begin(j);step(m,d,np.load(a['case']+'_land.npy'),a);states.append((m,d,a))
 for rise in [19,21,23,25,27,29,31,33,35,38,40,44]:
  for bias in [0,3,-3]:
   u=make(rise,rise+12,rise+34,bias)
   score=[]
   for m,w,a in states:
    m.geom_friction[m.geom_contype>0,0]=a.get('mu',.75)
    d=copy.copy(w);y=step(m,d,u[:24],a)
    score.append(max(y[0],y[1]))
   print(rise,bias,np.round(score,2),flush=True)
