from basic import *
import copy
mask=np.where((m.geom_bodyid==6) & (m.geom_contype==2))[0]
def details(d):
 x=d.geom_xpos[mask,:];toe=x[:,0].max()
 p=ang(d.qpos);w=d.qvel[4]
 return np.r_[p,w,d.qpos[2]*1000,(toe-d.subtree_com[1,0])*1000,-d.subtree_linvel[1,0],(x[:,2].min()-.002)*1000, d.qpos[9:14]/RAD]
def new(seed=80,c='prone'):
 rng=np.random.default_rng(seed)
 d0,z0=start(c)
 print('start',details(d0).round(1),flush=True)
 ns=9
 init=[[-40,4,-28,-12,30],[-44,-2,13,-22,44],[-31,4,21,-46,17],[-31,3,13,-50,16],[-24,-37,-15,-48,35],[8,-64,-30,-44,34],[14,-71,-46,-36,7],[24,-66,-40,-33,5],[8,-50,-30,-24,2]]
 beam=[[0,d0,[],0,0]]
 rows=[];best=999
 trials=0
 for i in range(20):
  cand=[]
  for a,d,p0,pen0,minor in beam:
   for t in range(74 if i==0 else 11):
    frames=rng.integers(5,12)
    sr=rng.uniform(125,340)
    data=copy.copy(d);s=details(data)
    template=init[min(i,len(init)-1)]
    if i>1 and rng.random()<.38:
     if s[0]>58:template=[-33,4,27,-48,42]
     elif s[0]>28:template=[-30,-9,13,-44,29]
     else:template=[0,-51,-25,-37,5]
    elif rng.random()<.49:template=s[6:]
    target=np.clip(template+rng.normal(0,[22,30,32,30,30]),[-50,-80,-51,-51,-49],[52,44,67,11,51])
    goal=make(target);U=slew(data,np.tile(goal,(frames,1)),sr)
    z=step(data,U)
    trials+=1
    rej=max(z[0]-.004,0)*98 +max(z[6]-.15,0)*22+max(z[3]-7.6445,0)*58
    if rej>55:continue
    e=details(data)
    ang0,w,h,dx,_,fh=e[:6]
    # Maximise body extension before the final hip drive.
    pen=pen0+max(z[4]-140,0)*.04+rej+.025*z[7]
    if pen>60:continue
    score=max(ang0,-7)+min(0,max(-7,w*4))-.17*min(188,h)+.18*max(-dx,0)+max(fh-18,0)*.055+pen
    row=[score,data,p0+[[int(frames),float(sr),target.tolist(),z.tolist(),e.tolist()]],pen,minor]
    cand.append(row)
    if score<best:
     best=score
     save('b'+str(seed)+'.json',row[2])
  if not cand:break
  cand.sort(key=lambda x:x[0]);beam=[]
  for x in cand:
   if not beam or min(np.linalg.norm(np.subtract(x[2][-1][4][6:],y[2][-1][4][6:]))for y in beam)>12:
    beam.append(x)
   if len(beam)>=ns:break
  for x in beam[:1]:print(seed,i,'trial',trials,len(cand),np.round([x[0],x[3]],2),'q',details(x[1]).round(1),'z',np.round(x[2][-1][3],2),flush=True)
  save('beam'+str(seed)+'.json',[q[2] for q in beam])
if __name__=='__main__':new(int(sys.argv[1]),sys.argv[2])
